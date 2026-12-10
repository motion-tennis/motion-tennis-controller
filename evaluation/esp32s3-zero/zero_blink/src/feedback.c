// SPDX-License-Identifier: MIT
//
// Return path: receives feedback_result, matches it to the pending transaction
// and turns eligible cues into output. For this evaluation the output is the
// LED colour; later the same place drives the vibration motor.
//
// Receiver thread: recvfrom -> decode -> association checks (sender endpoint and
//                  session, game session, writer epoch, event identity, node
//                  state) -> pending match (transaction and binding) -> cue queue.
// Output thread:   cue queue -> expiry and binding check -> LED and, if
//                  configured, the buzzer standing in for the motor (t1).

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>

#include "app_time.h"
#include "app_config.h"
#include "buzzer.h"
#include "control.h"
#include "feedback.h"
#include "led.h"
#include "motion_codec.h"
#include "pending.h"
#include "tp.h"
#include "trace.h"
#include "udp_link.h"

LOG_MODULE_REGISTER(feedback, LOG_LEVEL_INF);

// Cue queue with two entries (docs/controller.md); hit cues take priority.
#define CUE_QUEUE_LENGTH 2
// Recently applied cue IDs, so a repeated cue never actuates twice.
#define CUE_ID_HISTORY 8
// Recently applied durable event keys (game, epoch, batch, event_index); the game
// session and writer epoch are fixed per accepted peer (its generation).
#define EVENT_HISTORY 16
// Decision event indices (spec/reference-profile.json, decision_event_index_max).
#define DECISION_EVENT_INDEX_MAX 7
// LED brightness for intensity 1.0 (the WS2812 is very bright).
#define LED_MAX_LEVEL 0x40

#define RX_THREAD_STACK_SIZE     4096
#define RX_THREAD_PRIORITY       4
#define OUTPUT_THREAD_STACK_SIZE 2048
#define OUTPUT_THREAD_PRIORITY   3

struct cue {
	uint64_t request_seq;
	uint64_t t0_us;
	uint64_t tr_us;
	uint64_t cue_id;
	uint32_t kind;
	float intensity;
	uint32_t duration_ms;
	// Association and peer the transaction was matched under; checked again
	// immediately before the output.
	struct control_binding binding;
	uint32_t peer_generation;
};

struct event_key {
	uint32_t peer_generation; // 0 = unused
	uint64_t batch_id;
	uint32_t event_index;
};

static struct cue queue[CUE_QUEUE_LENGTH];
static size_t queue_count;
static K_MUTEX_DEFINE(queue_lock);
static K_SEM_DEFINE(queue_sem, 0, CUE_QUEUE_LENGTH);

static uint64_t applied_cue_ids[CUE_ID_HISTORY];
static size_t applied_next;

static struct event_key applied_events[EVENT_HISTORY];
static size_t events_next;

static struct feedback_stats stats;
static K_MUTEX_DEFINE(stats_lock);

static uint8_t rx_buf[MOTION_MAX_UDP_BYTES];
// Set by handle_datagram() when the datagram decoded; the canonical check then
// runs after the response was handled and its cue handed to the output thread.
static bool last_decoded;

static void trace_discard(uint64_t request_seq, enum trace_reason reason, uint64_t mono_us)
{
	struct trace_record rec = {
		.type = TRACE_RESPONSE_DISCARDED,
		.request_seq = request_seq,
		.reason = reason,
		.mono_us = mono_us, // receipt time; raised if needed to keep order
	};

	trace_record(&rec);
}

static void trace_suppressed(const struct cue *c, enum trace_reason reason)
{
	struct trace_record rec = {
		.type = TRACE_FEEDBACK_SUPPRESSED,
		.request_seq = c->request_seq,
		.value = c->cue_id,
		.output = TRACE_OUTPUT_LED,
		.reason = reason,
	};

	trace_record(&rec);
}

#define STAT_INC(field)                                                                    \
	do {                                                                               \
		k_mutex_lock(&stats_lock, K_FOREVER);                                      \
		stats.field++;                                                             \
		k_mutex_unlock(&stats_lock);                                               \
	} while (0)

void feedback_get_stats(struct feedback_stats *out)
{
	k_mutex_lock(&stats_lock, K_FOREVER);
	*out = stats;
	k_mutex_unlock(&stats_lock);
}

static const char *cue_name(uint32_t kind)
{
	switch (kind) {
	case MOTION_CUE_HIT:
		return "HIT";
	case MOTION_CUE_MISS:
		return "MISS";
	case MOTION_CUE_FAULT:
		return "FAULT";
	default:
		return "NONE";
	}
}

// Adds a cue to the queue. When full, a hit replaces a queued miss; otherwise the
// new cue is suppressed. Every suppression is counted and logged.
static void enqueue_cue(const struct cue *c)
{
	bool added = false;
	bool replaced = false;
	struct cue dropped;

	k_mutex_lock(&queue_lock, K_FOREVER);
	if (queue_count < CUE_QUEUE_LENGTH) {
		queue[queue_count++] = *c;
		added = true;
	} else if (c->kind == MOTION_CUE_HIT) {
		for (size_t i = 0; i < queue_count; i++) {
			if (queue[i].kind == MOTION_CUE_MISS) {
				dropped = queue[i];
				queue[i] = *c;
				replaced = true;
				break;
			}
		}
	}
	k_mutex_unlock(&queue_lock);

	if (added) {
		k_sem_give(&queue_sem);
	} else if (replaced) {
		STAT_INC(cues_suppressed);
		trace_suppressed(&dropped, TRACE_CUE_REPLACED);
		LOG_WRN("Cue %llu (MISS) replaced by hit cue %llu", dropped.cue_id, c->cue_id);
	} else {
		STAT_INC(cues_suppressed);
		trace_suppressed(c, TRACE_CUE_QUEUE_FULL);
		LOG_WRN("Cue %llu (%s) suppressed: queue full", c->cue_id, cue_name(c->kind));
	}
}

static bool cue_id_seen(uint64_t cue_id)
{
	for (size_t i = 0; i < CUE_ID_HISTORY; i++) {
		if (applied_cue_ids[i] == cue_id) {
			return true;
		}
	}
	applied_cue_ids[applied_next] = cue_id;
	applied_next = (applied_next + 1) % CUE_ID_HISTORY;
	return false;
}

void feedback_cancel_cues(enum trace_reason reason)
{
	struct cue cancelled[CUE_QUEUE_LENGTH];
	size_t n;

	k_mutex_lock(&queue_lock, K_FOREVER);
	n = queue_count;
	memcpy(cancelled, queue, n * sizeof(queue[0]));
	queue_count = 0;
	// Consume the semaphore counts of the removed entries.
	while (k_sem_take(&queue_sem, K_NO_WAIT) == 0) {
	}
	k_mutex_unlock(&queue_lock);

	for (size_t i = 0; i < n; i++) {
		STAT_INC(cues_suppressed);
		if (cancelled[i].kind != MOTION_CUE_FAULT) {
			trace_suppressed(&cancelled[i], reason);
		}
		LOG_WRN("Cue %llu (%s) cancelled", cancelled[i].cue_id, cue_name(cancelled[i].kind));
	}
}

static bool event_seen(uint32_t generation, uint64_t batch_id, uint32_t event_index)
{
	for (size_t i = 0; i < EVENT_HISTORY; i++) {
		const struct event_key *e = &applied_events[i];

		if (e->peer_generation == generation && e->batch_id == batch_id &&
		    e->event_index == event_index) {
			return true;
		}
	}
	return false;
}

static void event_remember(uint32_t generation, uint64_t batch_id, uint32_t event_index)
{
	applied_events[events_next] = (struct event_key){
		.peer_generation = generation, .batch_id = batch_id, .event_index = event_index,
	};
	events_next = (events_next + 1) % EVENT_HISTORY;
}

// Rejects a decoded response for this controller session that does not belong
// to the accepted physics association (E17). Returns NULL if it may proceed to
// the pending match, else the reason; *trace_reason is set for the trace.
static const char *check_association(const struct motion_feedback *fb,
				     const struct sockaddr_in *src,
				     const struct control_peer *peer, bool have_peer,
				     enum trace_reason *trace_reason)
{
	*trace_reason = TRACE_WRONG_SESSION;
	if (!have_peer) {
		return "no accepted physics peer";
	}
	if (src->sin_family != AF_INET || src->sin_addr.s_addr != peer->ipv4_addr ||
	    ntohs(src->sin_port) != APP_RECEIVER_PORT) {
		return "sender endpoint";
	}
	if (fb->sender_id != peer->sender_id || fb->sender_session_size != MOTION_UUID_SIZE ||
	    memcmp(fb->sender_session_id, peer->sender_session_id, MOTION_UUID_SIZE) != 0) {
		return "sender session";
	}
	if (fb->game_session_size != MOTION_UUID_SIZE ||
	    memcmp(fb->game_session_id, peer->game_session_id, MOTION_UUID_SIZE) != 0) {
		return "game session";
	}
	if (fb->writer_epoch != peer->writer_epoch) {
		return "writer epoch";
	}
	if (fb->committed) {
		if (fb->event_index > DECISION_EVENT_INDEX_MAX) {
			*trace_reason = TRACE_INCONSISTENT;
			return "event index outside the decision range";
		}
		if (event_seen(peer->generation, fb->batch_id, fb->event_index)) {
			*trace_reason = TRACE_DUPLICATE;
			return "event identity already applied";
		}
	} else if (fb->batch_id != 0 || fb->event_index != 0 || fb->state_version != 0 ||
		   fb->simulation_tick != 0) {
		// Failed outcomes have no commit identity (docs/protocol.md).
		*trace_reason = TRACE_INCONSISTENT;
		return "commit identity on an uncommitted outcome";
	}
	if (control_state() != NODE_STATE_READY) {
		return "node not ready";
	}
	return NULL;
}

static void handle_datagram(size_t len, uint64_t tr_candidate_us, const struct sockaddr_in *src)
{
	struct motion_feedback fb;
	uint64_t t0_us = 0;

	STAT_INC(received);
	fb.request_seq = 0;
	int rc = motion_decode_feedback(rx_buf, len, &fb);

	if (rc != 0) {
		STAT_INC(invalid);
		// Diagnostic only; a known transaction keeps its own terminal outcome.
		if (rc == -ESRCH) {
			trace_discard(0, TRACE_WRONG_SESSION, tr_candidate_us);
		} else if (rc == -EINVAL) {
			trace_discard(fb.request_seq, TRACE_INCONSISTENT, tr_candidate_us);
		} else {
			trace_discard(0, TRACE_MALFORMED, tr_candidate_us);
		}
		return;
	}
	last_decoded = true; // canonical check follows after the output hand-over

	struct control_peer peer;
	bool have_peer = control_peer_get(&peer);
	enum trace_reason why;
	const char *reject = check_association(&fb, src, &peer, have_peer, &why);

	if (reject != NULL) {
		STAT_INC(rejected);
		trace_discard(fb.request_seq, why, tr_candidate_us);
		LOG_WRN("Request %llu: response rejected (%s), no output", fb.request_seq, reject);
		return;
	}

	struct control_binding binding;

	control_binding_get(&binding);

	// Decide the expiry on the time that will be recorded as tr. The trace keeps
	// times non-decreasing and may raise an earlier receipt time; deciding on
	// the raw candidate let a response recorded at t0 + 50.005 ms complete
	// (auditor error, M4 run 1). At or after t0 + 50 ms the response is late.
	tr_candidate_us = trace_order_time(tr_candidate_us);

	switch (pending_take(fb.request_seq, tr_candidate_us, &binding, &t0_us)) {
	case PENDING_MATCHED:
		break;
	case PENDING_RETIRED:
		STAT_INC(retired);
		trace_discard(fb.request_seq, TRACE_WRONG_SESSION, tr_candidate_us);
		LOG_WRN("Request %llu: sent under a retired association, no output",
			fb.request_seq);
		return;
	case PENDING_LATE:
		STAT_INC(late);
		trace_discard(fb.request_seq, TRACE_LATE, tr_candidate_us);
		LOG_WRN("Request %llu: late response after %llu us, no output", fb.request_seq,
			tr_candidate_us - t0_us);
		return;
	case PENDING_DUPLICATE:
		STAT_INC(duplicate);
		trace_discard(fb.request_seq, TRACE_DUPLICATE, tr_candidate_us);
		LOG_WRN("Request %llu: duplicate response, no output", fb.request_seq);
		return;
	default:
		STAT_INC(unknown);
		trace_discard(fb.request_seq, TRACE_UNKNOWN_TRANSACTION, tr_candidate_us);
		LOG_WRN("Request %llu: no matching transaction", fb.request_seq);
		return;
	}


	// Eligible hit/miss cues are timed electrical outputs. Fault cues only change
	// the LED to the fault colour; they are not eligible (motor stays off).
	bool eligible = (fb.cue_kind == MOTION_CUE_HIT || fb.cue_kind == MOTION_CUE_MISS) &&
			fb.electrical_eligible;
	struct trace_record resp = {
		.type = TRACE_APPLICATION_RESPONSE,
		.request_seq = fb.request_seq,
		.outcome = (uint8_t)fb.outcome,
		.output = eligible ? TRACE_OUTPUT_LED : TRACE_OUTPUT_NONE,
		.value = eligible ? fb.cue_id : 0,
		.mono_us = tr_candidate_us, // receipt time; raised if needed to keep order
	};
	// The response is valid: the recorded receipt time becomes tr. Time stamp
	// and expiry check happen together under the trace lock (M4 run 5: two
	// responses were raised to t0 + 50.010 ms after a separate check).
	uint64_t tr_us = 0;

	if (!trace_record_response(&resp, t0_us, APP_TRANSACTION_EXPIRY_US, &tr_us)) {
		pending_retire_late(fb.request_seq);
		STAT_INC(late);
		trace_discard(fb.request_seq, TRACE_LATE, tr_us);
		LOG_WRN("Request %llu: response at expiry (%llu us), no output", fb.request_seq,
			tr_us - t0_us);
		return;
	}

	if (fb.committed) {
		event_remember(peer.generation, fb.batch_id, fb.event_index);
	}

	k_mutex_lock(&stats_lock, K_FOREVER);
	stats.matched++;
	stats.last_rtt_us = (uint32_t)(tr_us - t0_us);
	k_mutex_unlock(&stats_lock);

	if (!eligible && fb.cue_kind != MOTION_CUE_FAULT) {
		return;
	}
	if (cue_id_seen(fb.cue_id)) {
		STAT_INC(cues_suppressed);
		LOG_WRN("Cue %llu already applied", fb.cue_id);
		if (eligible) {
			struct cue dup = { .request_seq = fb.request_seq, .cue_id = fb.cue_id };

			trace_suppressed(&dup, TRACE_CUE_DUPLICATE);
		}
		return;
	}

	struct cue c = {
		.request_seq = fb.request_seq,
		.t0_us = t0_us,
		.tr_us = tr_us,
		.cue_id = fb.cue_id,
		.kind = fb.cue_kind,
		.intensity = CLAMP(fb.intensity, 0.0f, 1.0f),
		.duration_ms = MIN(fb.duration_ms, 50U), // maximum pulse 50 ms
		.binding = binding,
		.peer_generation = peer.generation,
	};

	tp_pulse(TP_MATCH); // P5b: decoded, matched, recorded; cue handed to the output thread
	enqueue_cue(&c);
}

static void rx_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int sock = udp_link_socket(K_FOREVER);

	if (sock < 0) {
		LOG_ERR("No socket (%d), feedback disabled", sock);
		return;
	}
	LOG_INF("Receiving feedback_result on UDP %u", udp_link_local_port());

	while (true) {
		struct sockaddr_in src = { 0 };
		socklen_t src_len = sizeof(src);
		ssize_t len = zsock_recvfrom(sock, rx_buf, sizeof(rx_buf), 0,
					     (struct sockaddr *)&src, &src_len);
		// Candidate receipt time as soon as the complete datagram is available.
		uint64_t tr_candidate_us = app_now_us();

		tp_pulse(TP_TR);

		if (len < 0) {
			LOG_ERR("recvfrom failed (%d)", errno);
			k_sleep(K_MSEC(100));
			continue;
		}
		last_decoded = false;
		handle_datagram((size_t)len, tr_candidate_us, &src);
		if (last_decoded && !motion_feedback_is_canonical(rx_buf, (size_t)len)) {
			STAT_INC(not_canonical);
		}
	}
}

static void output_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		// Wake up periodically to retire expired transactions without traffic.
		if (k_sem_take(&queue_sem, K_MSEC(10)) != 0) {
			pending_expire(app_now_us());
			continue;
		}

		struct cue c;

		k_mutex_lock(&queue_lock, K_FOREVER);
		if (queue_count == 0) {
			// Cancelled between the semaphore and the lock.
			k_mutex_unlock(&queue_lock);
			continue;
		}
		c = queue[0];
		for (size_t i = 1; i < queue_count; i++) {
			queue[i - 1] = queue[i];
		}
		queue_count--;
		k_mutex_unlock(&queue_lock);

		uint64_t start_us = app_now_us();

		// The association may have changed after the match: a cue of a retired
		// binding or peer never actuates (re-pairing barrier, docs/controller.md).
		struct control_binding now_binding;
		struct control_peer now_peer;

		control_binding_get(&now_binding);
		if (control_state() != NODE_STATE_READY || !control_peer_get(&now_peer) ||
		    now_peer.generation != c.peer_generation ||
		    now_binding.association_version != c.binding.association_version ||
		    now_binding.calibration_id != c.binding.calibration_id) {
			STAT_INC(cues_suppressed);
			if (c.kind != MOTION_CUE_FAULT) {
				trace_suppressed(&c, TRACE_WRONG_SESSION);
			}
			LOG_WRN("Cue %llu (%s): association changed before output", c.cue_id,
				cue_name(c.kind));
			continue;
		}

		// A cue that cannot start before its transaction expires is suppressed.
		if (start_us - c.t0_us >= APP_TRANSACTION_EXPIRY_US) {
			STAT_INC(cues_suppressed);
			if (c.kind != MOTION_CUE_FAULT) {
				trace_suppressed(&c, TRACE_CUE_EXPIRED);
			}
			LOG_WRN("Cue %llu (%s) expired before output", c.cue_id, cue_name(c.kind));
			continue;
		}

		tp_pulse(TP_OUT); // P6b: output thread starts the output
		uint8_t level = (uint8_t)(c.intensity * LED_MAX_LEVEL);

		// Evaluation output: the colour stays until the next cue.
		// HIT green, MISS blue, FAULT red (fixed level, motor would stay off).
		// The optional buzzer stands in for the motor: a tone for the (clamped)
		// cue duration, a higher tone for HIT, none for FAULT (motor stays off).
		switch (c.kind) {
		case MOTION_CUE_HIT:
			led_set(0, MAX(level, 1), 0);
			(void)buzzer_start(BUZZER_HIT_HZ, c.duration_ms);
			break;
		case MOTION_CUE_MISS:
			led_set(0, 0, MAX(level, 1));
			(void)buzzer_start(BUZZER_MISS_HZ, c.duration_ms);
			break;
		default:
			led_set(LED_MAX_LEVEL / 2, 0, 0);
			break;
		}
		// t1: the LED update and the buzzer start have been written. For the
		// motor, t1 must be the measured drive onset, not the command
		// (docs/controller.md); the trace still reports the LED as output.
		uint64_t t1_us = app_now_us();

		tp_pulse(TP_T1);

		if (c.kind != MOTION_CUE_FAULT) {
			struct trace_record act = {
				.type = TRACE_ELECTRICAL_FEEDBACK,
				.request_seq = c.request_seq,
				.value = c.cue_id,
				.output = TRACE_OUTPUT_LED,
				.mono_us = t1_us,
			};

			t1_us = trace_record(&act);
		}
		STAT_INC(cues_applied);
		printk("CUE %s id=%llu req=%llu intensity=%.2f duration=%u ms | "
		       "tr-t0=%.1f ms t1-t0=%.1f ms\n",
		       cue_name(c.kind), c.cue_id, c.request_seq, (double)c.intensity,
		       c.duration_ms, (double)(c.tr_us - c.t0_us) / 1000.0,
		       (double)(t1_us - c.t0_us) / 1000.0);
	}
}

K_THREAD_DEFINE(feedback_rx_tid, RX_THREAD_STACK_SIZE, rx_thread, NULL, NULL, NULL,
		RX_THREAD_PRIORITY, 0, 0);
K_THREAD_DEFINE(feedback_out_tid, OUTPUT_THREAD_STACK_SIZE, output_thread, NULL, NULL, NULL,
		OUTPUT_THREAD_PRIORITY, 0, 0);
