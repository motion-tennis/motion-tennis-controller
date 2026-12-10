// SPDX-License-Identifier: MIT
//
// Trace ring and exporter. Records enter a fixed ring in order; event_seq is
// assigned on entry (0, 1, 2, ... per boot session). A low-priority thread
// encodes the oldest records into one TraceBatch per UDP datagram (<= 1200 B)
// and removes them only after a successful send.

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>

#include <pb_encode.h>
#include "proto/trace.pb.h"

#include "app_config.h"
#include "app_time.h"
#include "motion_codec.h"
#include "trace.h"
#include "wifi.h"

LOG_MODULE_REGISTER(trace, LOG_LEVEL_INF);

// Reference capacity for an ESP32 producer (documentation docs/debugging.md).
#define TRACE_RING_CAPACITY 1024
// Export when the batch is full or after this delay (reference value 10 ms).
#define TRACE_EXPORT_DELAY_MS 10
// Central datagram limit.
#define TRACE_MAX_DATAGRAM 1200
// Records looked at per datagram; more than fit into 1200 B in practice.
#define TRACE_BATCH_SCAN 80

#define TRACE_WIRE_MAJOR 1

#define EXPORT_THREAD_STACK_SIZE 4096
#define EXPORT_THREAD_PRIORITY   10 // below IMU, sender and feedback threads

// Header field numbers of motion.trace.v1.TraceBatch.
enum {
	F_MAJOR = 1,
	F_SOURCE_ID = 3,
	F_SOURCE_SESSION_ID = 4,
	F_CLOCK_ID = 5,
	F_BATCH_SEQ = 7,
	F_FIRST_EVENT_SEQ = 8,
	F_BASE_MONO_US = 9,
	F_DROPPED_EVENTS_TOTAL = 10,
	F_OLDEST_RETAINED_EVENT_SEQ = 11,
	F_EVENTS = 13,
};

static struct trace_record ring[TRACE_RING_CAPACITY];
static size_t ring_head;   // index of the oldest record
static size_t ring_count;
static uint64_t next_event_seq;
static uint64_t dropped_total;
static uint64_t dropped_unreported;
static uint64_t last_mono_us;
static struct k_spinlock lock;

static uint64_t started;
static uint64_t responses;
static uint64_t timeouts;
static uint64_t dropped_inputs;

static uint64_t exported;
static uint64_t batch_seq;
static uint32_t send_errors;

static struct trace_record scan[TRACE_BATCH_SCAN];
static uint8_t datagram[TRACE_MAX_DATAGRAM];

static void ring_push_locked(const struct trace_record *rec)
{
	ring[(ring_head + ring_count) % TRACE_RING_CAPACITY] = *rec;
	ring_count++;
	next_event_seq++;
}

// Fixes the record time under the lock (see trace.h).
static uint64_t stamp_locked(uint64_t mono_us)
{
	uint64_t now = app_now_us();

	if (mono_us == 0 || mono_us > now) {
		mono_us = now;
	}
	if (mono_us < last_mono_us) {
		mono_us = last_mono_us;
	}
	last_mono_us = mono_us;
	return mono_us;
}

static void report_drops_locked(size_t reserve);

bool trace_record_response(struct trace_record *rec, uint64_t t0_us, uint64_t expiry_us,
			   uint64_t *tr_us)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	uint64_t now = app_now_us();
	uint64_t t = rec->mono_us;

	// Same rule as stamp_locked(), but without committing the time yet.
	if (t == 0 || t > now) {
		t = now;
	}
	if (t < last_mono_us) {
		t = last_mono_us;
	}
	*tr_us = t;
	if (t - t0_us >= expiry_us) {
		k_spin_unlock(&lock, key);
		return false;
	}

	responses++;
	report_drops_locked(1);
	rec->mono_us = stamp_locked(t);
	*tr_us = rec->mono_us;
	if (ring_count < TRACE_RING_CAPACITY) {
		ring_push_locked(rec);
	} else {
		dropped_total++;
		dropped_unreported++;
	}
	k_spin_unlock(&lock, key);
	return true;
}

uint64_t trace_order_time(uint64_t mono_us)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	uint64_t t = (mono_us < last_mono_us) ? last_mono_us : mono_us;

	k_spin_unlock(&lock, key);
	return t;
}

// Reports ring loss in the producer's own sequence once there is room again.
// Keeps one slot free so the triggering record is not lost as well.
static void report_drops_locked(size_t reserve)
{
	if (dropped_unreported > 0 && ring_count + 1 + reserve <= TRACE_RING_CAPACITY) {
		struct trace_record drop = {
			.type = TRACE_LOG_DROP,
			.mono_us = stamp_locked(0),
			.value = dropped_unreported,
		};

		ring_push_locked(&drop);
		dropped_unreported = 0;
	}
}

uint64_t trace_record(struct trace_record *rec)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	switch (rec->type) {
	case TRACE_TRANSACTION_START:
		started++;
		break;
	case TRACE_APPLICATION_RESPONSE:
		responses++;
		break;
	case TRACE_TRANSACTION_TIMEOUT:
		timeouts++;
		break;
	case TRACE_INPUT_DROPPED:
		dropped_inputs++;
		break;
	default:
		break;
	}

	report_drops_locked(1);
	rec->mono_us = stamp_locked(rec->mono_us);
	if (ring_count < TRACE_RING_CAPACITY) {
		ring_push_locked(rec);
	} else {
		// Never block: the record is lost, counted and reported later.
		dropped_total++;
		dropped_unreported++;
	}
	k_spin_unlock(&lock, key);
	return rec->mono_us;
}

void trace_transaction(enum trace_type type, uint64_t request_seq)
{
	struct trace_record rec = { .type = type, .request_seq = request_seq };

	trace_record(&rec);
}

uint64_t trace_start(uint64_t request_seq, uint64_t sample_id)
{
	return trace_start_at(request_seq, sample_id, 0);
}

uint64_t trace_start_at(uint64_t request_seq, uint64_t sample_id, uint64_t mono_us)
{
	struct trace_record rec = {
		.type = TRACE_TRANSACTION_START,
		.request_seq = request_seq,
		.value = sample_id,
		.mono_us = mono_us,
	};

	return trace_record(&rec);
}

void trace_drop(uint64_t request_seq, enum trace_reason reason)
{
	struct trace_record rec = {
		.type = TRACE_INPUT_DROPPED,
		.request_seq = request_seq,
		.reason = reason,
	};

	trace_record(&rec);
}

void trace_get_stats(struct trace_stats *out)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	out->started = started;
	out->responses = responses;
	out->timeouts = timeouts;
	out->dropped_inputs = dropped_inputs;
	out->recorded = next_event_seq;
	out->dropped = dropped_total;
	out->used = ring_count;
	k_spin_unlock(&lock, key);
	out->exported = exported;
	out->batches = batch_seq;
	out->send_errors = send_errors;
}

// Proto3 canonical encoding: fields with default values are omitted.
static bool put_varint(pb_ostream_t *s, uint32_t field, uint64_t value)
{
	return value == 0 || (pb_encode_tag(s, PB_WT_VARINT, field) && pb_encode_varint(s, value));
}

static bool put_bytes(pb_ostream_t *s, uint32_t field, const uint8_t *data, size_t len)
{
	return len == 0 || (pb_encode_tag(s, PB_WT_STRING, field) && pb_encode_string(s, data, len));
}

static void to_event(const struct trace_record *rec, uint64_t base_us, motion_trace_v1_TraceEvent *ev)
{
	*ev = (motion_trace_v1_TraceEvent)motion_trace_v1_TraceEvent_init_zero;
	ev->type = (motion_trace_v1_EventType)rec->type;
	ev->mono_us_delta = (int64_t)(rec->mono_us - base_us);
	if (rec->request_seq != 0) {
		// session_ref 0: the batch's own source session.
		ev->has_transaction = true;
		ev->transaction.controller_id = APP_CONTROLLER_ID;
		ev->transaction.request_seq = rec->request_seq;
	}
	ev->reason = (motion_trace_v1_Reason)rec->reason;

	switch (rec->type) {
	case TRACE_TRANSACTION_START:
		ev->sample_id = rec->value;
		break;
	case TRACE_APPLICATION_RESPONSE:
		ev->outcome = rec->outcome;
		ev->output = (motion_trace_v1_Output)rec->output;
		ev->cue_id = rec->value;
		break;
	case TRACE_ELECTRICAL_FEEDBACK:
	case TRACE_FEEDBACK_SUPPRESSED:
		ev->output = (motion_trace_v1_Output)rec->output;
		ev->cue_id = rec->value;
		break;
	case TRACE_PACKET_SEND:
		ev->message_type = TRACE_MESSAGE_TYPE_CONTROLLER_INPUT;
		ev->message_seq = rec->value;
		break;
	case TRACE_LOG_DROP:
		ev->count = rec->value;
		break;
	default:
		break;
	}
}

static size_t varint_size(uint64_t v)
{
	size_t n = 1;

	while (v >= 0x80) {
		v >>= 7;
		n++;
	}
	return n;
}

// Encodes up to n records into one datagram. Returns the number of records
// encoded (0 on error) and the datagram length.
static size_t encode_batch(size_t n, uint64_t first_seq, uint64_t dropped, size_t *len)
{
	pb_ostream_t s = pb_ostream_from_buffer(datagram, sizeof(datagram));
	uint64_t base_us = scan[0].mono_us;
	motion_trace_v1_TraceEvent ev;
	size_t used = 0;

	// run_id stays empty: trace-v1 numbers event_seq from 0 per (run, source,
	// session), but this ring numbers per boot session, so a run_id that appears
	// mid-session would break the sequence and the collector rejects batches of a
	// run it did not start. The collector assigns the run until the run manifest
	// (TODO E20) defines run-scoped trace export.
	bool ok = put_varint(&s, F_MAJOR, TRACE_WIRE_MAJOR) &&
		  put_varint(&s, F_SOURCE_ID, APP_CONTROLLER_ID) &&
		  put_bytes(&s, F_SOURCE_SESSION_ID, motion_codec_session_id(), MOTION_UUID_SIZE) &&
		  put_varint(&s, F_CLOCK_ID, APP_CLOCK_ID) &&
		  put_varint(&s, F_BATCH_SEQ, batch_seq + 1) &&
		  put_varint(&s, F_FIRST_EVENT_SEQ, first_seq) &&
		  put_varint(&s, F_BASE_MONO_US, base_us) &&
		  put_varint(&s, F_DROPPED_EVENTS_TOTAL, dropped) &&
		  // The batch starts with the oldest retained record.
		  put_varint(&s, F_OLDEST_RETAINED_EVENT_SEQ, first_seq);

	if (!ok) {
		return 0;
	}
	for (; used < n; used++) {
		size_t ev_size;

		to_event(&scan[used], base_us, &ev);
		if (!pb_get_encoded_size(&ev_size, motion_trace_v1_TraceEvent_fields, &ev)) {
			return 0;
		}
		// tag (1 byte) + length + payload must still fit.
		if (s.bytes_written + 1 + varint_size(ev_size) + ev_size > sizeof(datagram)) {
			break;
		}
		if (!pb_encode_tag(&s, PB_WT_STRING, F_EVENTS) ||
		    !pb_encode_submessage(&s, motion_trace_v1_TraceEvent_fields, &ev)) {
			LOG_ERR("Encoding failed: %s", PB_GET_ERROR(&s));
			return 0;
		}
	}
	*len = s.bytes_written;
	return used;
}

static int open_socket(struct sockaddr_in *dst)
{
	dst->sin_family = AF_INET;
	dst->sin_port = htons(APP_TRACE_COLLECTOR_PORT);
	if (zsock_inet_pton(AF_INET, APP_TRACE_COLLECTOR_IPV4, &dst->sin_addr) != 1) {
		LOG_ERR("Invalid collector address %s", APP_TRACE_COLLECTOR_IPV4);
		return -EINVAL;
	}
	int sock = zsock_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

	if (sock < 0) {
		LOG_ERR("socket() failed (%d)", errno);
		return -errno;
	}
	return sock;
}

// Sends as many full or pending batches as possible; returns when the ring is
// empty or sending fails.
static void export_pending(int sock, const struct sockaddr_in *dst)
{
	while (true) {
		k_spinlock_key_t key = k_spin_lock(&lock);
		size_t n = MIN(ring_count, (size_t)TRACE_BATCH_SCAN);
		uint64_t first_seq = next_event_seq - ring_count;
		uint64_t dropped = dropped_total;

		for (size_t i = 0; i < n; i++) {
			scan[i] = ring[(ring_head + i) % TRACE_RING_CAPACITY];
		}
		k_spin_unlock(&lock, key);

		if (n == 0) {
			return;
		}

		size_t len = 0;
		size_t used = encode_batch(n, first_seq, dropped, &len);

		if (used == 0) {
			send_errors++;
			return;
		}
		if (zsock_sendto(sock, datagram, len, ZSOCK_MSG_DONTWAIT, (const struct sockaddr *)dst,
				 sizeof(*dst)) < 0) {
			// Records stay in the ring and are retried; a full ring counts as loss.
			send_errors++;
			return;
		}

		key = k_spin_lock(&lock);
		ring_head = (ring_head + used) % TRACE_RING_CAPACITY;
		ring_count -= used;
		// Loss must become visible even if no further event is recorded.
		report_drops_locked(0);
		k_spin_unlock(&lock, key);
		exported += used;
		batch_seq++;

		if (used == n && n < TRACE_BATCH_SCAN) {
			return; // everything sent; wait for the next export interval
		}
	}
}

static void export_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	struct sockaddr_in dst;
	int sock = open_socket(&dst);

	if (sock < 0) {
		return;
	}
	LOG_INF("Exporting trace batches to %s:%d", APP_TRACE_COLLECTOR_IPV4,
		APP_TRACE_COLLECTOR_PORT);

	while (true) {
		k_sleep(K_MSEC(TRACE_EXPORT_DELAY_MS));
		if (wifi_is_ready()) {
			export_pending(sock, &dst);
		}
	}
}

K_THREAD_DEFINE(trace_export_tid, EXPORT_THREAD_STACK_SIZE, export_thread, NULL, NULL, NULL,
		EXPORT_THREAD_PRIORITY, 0, 0);
