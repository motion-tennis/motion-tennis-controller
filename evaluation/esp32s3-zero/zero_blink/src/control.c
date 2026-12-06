// SPDX-License-Identifier: MIT
//
// Physics control connection and node state machine (E13-E16).
//
//   Boot -> Connecting: Wi-Fi up, TCP 41040 connected, hello sent
//   Connecting -> Pairing: hello_result accepted
//   Pairing/Suspended: association installation and acknowledgement
//   Pairing/Suspended -> Ready: correlated "resume" with an installed association
//   Ready -> Suspended: "pause"
//   any connected state -> Connecting: link lost (socket closed, malformed frame
//     or no control frame for APP_CONNECTION_EXPIRY_MS)
//   Connecting -> Fault: hello rejected (explicit recovery: reset)
//
// Sampling (controller_input) runs only between run_start and run_stop, which
// require Ready. Link loss stops the run and drops the association: pending
// transactions of the old binding become ineligible and end as local timeouts,
// queued cues are cancelled. The controller never steps its clock.

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>
#include <zephyr/sys/byteorder.h>

#include "app_config.h"
#include "app_time.h"
#include "control.h"
#include "control_codec.h"
#include "feedback.h"
#include "health.h"
#include "led.h"
#include "trace.h"
#include "udp_link.h"
#include "wifi.h"

LOG_MODULE_REGISTER(control, LOG_LEVEL_INF);

#define CONTROL_THREAD_STACK_SIZE 4096
// Above the UDP sender (6) so clock-exchange boundaries are not delayed by it,
// below the feedback threads (3, 4) and the IMU thread (2).
#define CONTROL_THREAD_PRIORITY   5

// A frame that has started must be fully handed to TCP within this time,
// otherwise the connection is closed (a partial frame would break framing).
#define CONTROL_SEND_DEADLINE_MS 200
// Poll period while waiting, for expiry and assembly checks.
#define CONTROL_POLL_MAX_MS      50
// Recently answered commands and associations, for idempotent retries.
#define COMMAND_HISTORY 8

// Dim status colours (the WS2812 is very bright). Cue colours from feedback.c
// override them until the next state change.
#define STATUS_LEVEL 0x06

static const uint8_t zero_uuid[MOTION_UUID_SIZE];

// Shared state, read by the IMU, sender and feedback threads.
static struct {
	enum node_state state;
	struct control_binding binding;
	bool run_active;
	uint8_t run_id[MOTION_UUID_SIZE];
	bool peer_valid;
	struct control_peer peer;
} shared;
static struct k_spinlock shared_lock;

// Control-thread state.
struct command_record {
	bool used;
	uint64_t command_id;
	char operation[CONTROL_OPERATION_MAX + 1];
	bool accepted;
	const char *reason;
};

struct association_record {
	bool used;
	struct control_association request;
	bool accepted;
	const char *reason;
};

static struct command_record commands[COMMAND_HISTORY];
static size_t commands_next;
static struct association_record associations[COMMAND_HISTORY];
static size_t associations_next;

static uint8_t rx_frame[4 + CONTROL_MAX_FRAME_BYTES];
static uint8_t tx_frame[4 + CONTROL_MAX_TX_BYTES];
static uint64_t heartbeat_seq;
static uint32_t frames_dropped;
static uint32_t peer_generation;
static uint16_t udp_port;

// ---------------------------------------------------------------------------
// Shared state accessors

enum node_state control_state(void)
{
	k_spinlock_key_t key = k_spin_lock(&shared_lock);
	enum node_state s = shared.state;

	k_spin_unlock(&shared_lock, key);
	return s;
}

bool control_sample_context(struct control_binding *binding, uint8_t run_id[MOTION_UUID_SIZE])
{
	k_spinlock_key_t key = k_spin_lock(&shared_lock);
	bool active = shared.run_active && shared.binding.association_version != 0;

	if (active) {
		*binding = shared.binding;
		memcpy(run_id, shared.run_id, MOTION_UUID_SIZE);
	}
	k_spin_unlock(&shared_lock, key);
	return active;
}

void control_binding_get(struct control_binding *binding)
{
	k_spinlock_key_t key = k_spin_lock(&shared_lock);

	*binding = shared.binding;
	k_spin_unlock(&shared_lock, key);
}

bool control_peer_get(struct control_peer *peer)
{
	k_spinlock_key_t key = k_spin_lock(&shared_lock);
	bool valid = shared.peer_valid;

	if (valid) {
		*peer = shared.peer;
	}
	k_spin_unlock(&shared_lock, key);
	return valid;
}

bool control_run_id_get(uint8_t out[MOTION_UUID_SIZE])
{
	k_spinlock_key_t key = k_spin_lock(&shared_lock);

	memcpy(out, shared.run_id, MOTION_UUID_SIZE);
	k_spin_unlock(&shared_lock, key);
	return memcmp(out, zero_uuid, MOTION_UUID_SIZE) != 0;
}

static void current_run_id(uint8_t out[MOTION_UUID_SIZE])
{
	(void)control_run_id_get(out);
}

static const char *state_name(enum node_state s)
{
	static const char *const names[] = { "BOOT", "CONNECTING", "PAIRING",
					     "READY", "SUSPENDED", "FAULT" };

	return (unsigned int)s < ARRAY_SIZE(names) ? names[s] : "?";
}

static void show_state(enum node_state s)
{
	switch (s) {
	case NODE_STATE_CONNECTING:
		led_set(STATUS_LEVEL, STATUS_LEVEL, 0); // yellow
		break;
	case NODE_STATE_PAIRING:
		led_set(0, STATUS_LEVEL, STATUS_LEVEL); // cyan
		break;
	case NODE_STATE_READY:
		led_set(STATUS_LEVEL, STATUS_LEVEL, STATUS_LEVEL); // white
		break;
	case NODE_STATE_SUSPENDED:
		led_set(STATUS_LEVEL, STATUS_LEVEL / 3, 0); // orange
		break;
	case NODE_STATE_FAULT:
		led_set(4 * STATUS_LEVEL, 0, 0); // red
		break;
	default:
		break;
	}
}

static void set_state(enum node_state s)
{
	k_spinlock_key_t key = k_spin_lock(&shared_lock);
	enum node_state old = shared.state;

	shared.state = s;
	k_spin_unlock(&shared_lock, key);
	if (old != s) {
		printk("NODE %s -> %s\n", state_name(old), state_name(s));
		show_state(s);
	}
}

// Ends the connection-scoped state. Pending transactions keep the binding of
// their transmission; with the binding cleared none of them can actuate and
// each ends at its local expiry. Queued cues are cancelled with their reason.
static void link_lost(const char *why)
{
	bool had_binding;
	bool had_peer;
	k_spinlock_key_t key = k_spin_lock(&shared_lock);

	had_binding = shared.binding.association_version != 0;
	had_peer = shared.peer_valid;
	shared.run_active = false;
	shared.binding = (struct control_binding){ 0 };
	shared.peer_valid = false;
	k_spin_unlock(&shared_lock, key);

	feedback_cancel_cues(TRACE_DISCONNECT);
	memset(commands, 0, sizeof(commands));
	memset(associations, 0, sizeof(associations));
	if (had_peer || had_binding) {
		LOG_WRN("Control link lost (%s)%s", why,
			had_binding ? "; association dropped, pending work retired" : "");
	}
}

// ---------------------------------------------------------------------------
// Framed send

// Sends one framed envelope. A droppable frame (heartbeat) that the socket
// cannot accept at all is skipped and counted, never queued. A frame that was
// partly accepted is always completed within the deadline, or the connection
// fails, so the length framing stays intact.
static int send_frame(int sock, size_t body_len, bool droppable)
{
	size_t len = body_len + 4;
	size_t sent = 0;
	uint64_t deadline_us = app_now_us() + CONTROL_SEND_DEADLINE_MS * 1000ULL;

	sys_put_be32((uint32_t)body_len, tx_frame);
	while (sent < len) {
		ssize_t n = zsock_send(sock, tx_frame + sent, len - sent, ZSOCK_MSG_DONTWAIT);

		if (n > 0) {
			sent += (size_t)n;
			continue;
		}
		if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
			return -errno;
		}
		if (sent == 0 && droppable) {
			frames_dropped++;
			return 0;
		}
		uint64_t now = app_now_us();

		if (now >= deadline_us) {
			return -ETIMEDOUT;
		}
		struct zsock_pollfd pfd = { .fd = sock, .events = ZSOCK_POLLOUT };
		int wait_ms = (int)((deadline_us - now + 999) / 1000);

		if (zsock_poll(&pfd, 1, wait_ms) < 0) {
			return -errno;
		}
	}
	return 0;
}

// ---------------------------------------------------------------------------
// Heartbeat (ADR 0015)

static int send_heartbeat(int sock)
{
	struct health_reading h;
	struct control_binding b;
	uint8_t run_id[MOTION_UUID_SIZE];
	size_t len;
	enum node_state s = control_state();

	health_get(&h);
	control_binding_get(&b);
	current_run_id(run_id);

	struct control_heartbeat_out hb = {
		.heartbeat_seq = ++heartbeat_seq,
		.state = (s == NODE_STATE_BOOT) ? 0 : (uint32_t)s,
		.association_version = b.association_version,
		.battery_valid = h.battery_valid,
		.battery_millivolts = h.battery_millivolts,
		.battery_soc_percent = h.battery_soc_percent,
		.temperature_valid = h.temperature_valid,
		.cpu_temperature_centi_c = h.cpu_temperature_centi_c,
		.wifi_valid = h.wifi_valid,
		.wifi_rssi_dbm = h.wifi_rssi_dbm,
		.control_frames_dropped = frames_dropped,
	};
	int rc = control_encode_heartbeat(tx_frame + 4, CONTROL_MAX_TX_BYTES, &hb, run_id, &len);

	return rc != 0 ? rc : send_frame(sock, len, true);
}

// ---------------------------------------------------------------------------
// Handlers

static int handle_hello_result(int sock, const struct control_message *m, uint32_t peer_addr)
{
	const struct control_hello_result *r = &m->u.hello_result;

	if (control_state() != NODE_STATE_CONNECTING) {
		LOG_WRN("Repeated hello_result ignored");
		return 0;
	}
	if (!r->accepted) {
		LOG_ERR("hello rejected: %s", r->reason);
		return -EACCES;
	}
	if (m->sender_id == 0 || m->sender_session_id.size != MOTION_UUID_SIZE ||
	    r->game_session_id.size != MOTION_UUID_SIZE) {
		LOG_ERR("hello_result without a complete physics/game identity");
		return -EACCES;
	}

	k_spinlock_key_t key = k_spin_lock(&shared_lock);

	shared.peer.sender_id = m->sender_id;
	memcpy(shared.peer.sender_session_id, m->sender_session_id.bytes, MOTION_UUID_SIZE);
	memcpy(shared.peer.game_session_id, r->game_session_id.bytes, MOTION_UUID_SIZE);
	shared.peer.writer_epoch = r->writer_epoch;
	shared.peer.ipv4_addr = peer_addr;
	shared.peer.generation = ++peer_generation;
	shared.peer_valid = true;
	k_spin_unlock(&shared_lock, key);

	LOG_INF("hello accepted: physics sender %u, writer epoch %llu", m->sender_id,
		r->writer_epoch);
	set_state(NODE_STATE_PAIRING);
	return send_heartbeat(sock);
}

static int handle_clock_exchange(int sock, const struct control_message *m, uint64_t rx_us)
{
	const struct control_clock_exchange *req = &m->u.clock_exchange;
	uint8_t run_id[MOTION_UUID_SIZE];
	uint64_t send_us;
	size_t len;

	if (req->response) {
		// The controller does not initiate exchanges.
		LOG_WRN("Unexpected clock_exchange response %llu ignored", req->exchange_id);
		return 0;
	}
	current_run_id(run_id);
	int rc = control_encode_clock_response(tx_frame + 4, CONTROL_MAX_TX_BYTES, req, rx_us,
					       &send_us, run_id, &len);

	if (rc != 0) {
		return rc;
	}
	rc = send_frame(sock, len, false);
	LOG_DBG("Clock exchange %llu: B=%llu C=%llu", req->exchange_id, rx_us, send_us);
	return rc;
}

static bool same_uuid(const struct control_uuid *a, const struct control_uuid *b)
{
	return a->size == b->size && memcmp(a->bytes, b->bytes, a->size) == 0;
}

static bool same_association(const struct control_association *a,
			     const struct control_association *b)
{
	return a->has_controller == b->has_controller && a->controller_id == b->controller_id &&
	       same_uuid(&a->controller_session_id, &b->controller_session_id) &&
	       a->request_seq == b->request_seq &&
	       same_uuid(&a->tracking_session_id, &b->tracking_session_id) &&
	       a->person_id == b->person_id && a->association_version == b->association_version &&
	       a->calibration_id == b->calibration_id && a->player_slot == b->player_slot &&
	       a->right_hand == b->right_hand && a->command_id == b->command_id;
}

static int answer_association(int sock, const struct control_association *a, bool accepted,
			      const char *reason)
{
	uint8_t run_id[MOTION_UUID_SIZE];
	size_t len;

	current_run_id(run_id);
	int rc = control_encode_association_response(tx_frame + 4, CONTROL_MAX_TX_BYTES, a,
						     accepted, reason, run_id, &len);

	return rc != 0 ? rc : send_frame(sock, len, false);
}

// Decides on an installation; returns NULL when accepted, else the reason.
static const char *install_association(const struct control_association *a)
{
	if (!a->has_controller || a->controller_id != APP_CONTROLLER_ID ||
	    a->controller_session_id.size != MOTION_UUID_SIZE ||
	    memcmp(a->controller_session_id.bytes, motion_codec_session_id(), MOTION_UUID_SIZE) != 0) {
		return "wrong controller or boot session";
	}
	if (a->request_seq != 0) {
		return "association transaction sequence must be zero";
	}
	if (a->association_version == 0 || a->calibration_id == 0) {
		return "missing association version or calibration";
	}

	enum node_state s = control_state();

	if (s != NODE_STATE_PAIRING && s != NODE_STATE_SUSPENDED) {
		return "not suspended";
	}

	struct control_binding current;

	control_binding_get(&current);
	if (a->association_version <= current.association_version) {
		return "stale association version";
	}

	// Retire before acknowledging: from here on pending entries of the old
	// binding cannot actuate (they end as local timeouts) and queued cues of the
	// old association are cancelled with their reason.
	k_spinlock_key_t key = k_spin_lock(&shared_lock);

	shared.binding.association_version = a->association_version;
	shared.binding.calibration_id = a->calibration_id;
	k_spin_unlock(&shared_lock, key);
	feedback_cancel_cues(TRACE_WRONG_SESSION);

	LOG_INF("Association %u installed (calibration %u, slot %u, person %u, %s hand)",
		a->association_version, a->calibration_id, a->player_slot, a->person_id,
		a->right_hand ? "right" : "left");
	return NULL;
}

static int handle_association(int sock, const struct control_message *m)
{
	const struct control_association *a = &m->u.association;

	if (a->response) {
		LOG_WRN("Unexpected association response ignored");
		return 0;
	}
	// Idempotent retry by command ID: same content gets the same answer without
	// installing (and retiring) again.
	for (size_t i = 0; i < COMMAND_HISTORY; i++) {
		struct association_record *r = &associations[i];

		if (r->used && r->request.command_id == a->command_id) {
			if (same_association(&r->request, a)) {
				return answer_association(sock, a, r->accepted, r->reason);
			}
			return answer_association(sock, a, false,
						  "command_id reused with different content");
		}
	}

	const char *reason = install_association(a);
	struct association_record *r = &associations[associations_next];

	associations_next = (associations_next + 1) % COMMAND_HISTORY;
	*r = (struct association_record){
		.used = true, .request = *a, .accepted = reason == NULL, .reason = reason,
	};
	if (reason != NULL) {
		LOG_WRN("Association %u (command %llu) rejected: %s", a->association_version,
			a->command_id, reason);
	}
	return answer_association(sock, a, reason == NULL, reason);
}

// Executes one command; returns NULL when accepted, else the reason.
static const char *execute_command(const struct control_command *c,
				   const struct control_uuid *run_id)
{
	enum node_state s = control_state();
	struct control_binding b;

	control_binding_get(&b);

	if (strcmp(c->operation, "pause") == 0) {
		if (s == NODE_STATE_READY) {
			set_state(NODE_STATE_SUSPENDED);
		} else if (s != NODE_STATE_SUSPENDED) {
			return "not ready";
		}
		return NULL;
	}
	if (strcmp(c->operation, "resume") == 0) {
		if (s == NODE_STATE_READY) {
			return NULL;
		}
		if ((s != NODE_STATE_PAIRING && s != NODE_STATE_SUSPENDED) ||
		    b.association_version == 0) {
			return "no installed association";
		}
		set_state(NODE_STATE_READY);
		return NULL;
	}
	if (strcmp(c->operation, "run_start") == 0) {
		if (s != NODE_STATE_READY) {
			return "not ready";
		}
		if (run_id->size != MOTION_UUID_SIZE ||
		    memcmp(run_id->bytes, zero_uuid, MOTION_UUID_SIZE) == 0) {
			return "missing run_id";
		}

		const char *reason = NULL;
		k_spinlock_key_t key = k_spin_lock(&shared_lock);

		if (shared.run_active) {
			if (memcmp(shared.run_id, run_id->bytes, MOTION_UUID_SIZE) != 0) {
				reason = "another run is active";
			}
		} else {
			memcpy(shared.run_id, run_id->bytes, MOTION_UUID_SIZE);
			shared.run_active = true;
		}
		k_spin_unlock(&shared_lock, key);
		if (reason == NULL) {
			printk("RUN started\n");
		}
		return reason;
	}
	if (strcmp(c->operation, "run_stop") == 0) {
		k_spinlock_key_t key = k_spin_lock(&shared_lock);
		bool was_active = shared.run_active;

		// run_id stays set, so trailing records keep their run until the next start.
		shared.run_active = false;
		k_spin_unlock(&shared_lock, key);
		if (was_active) {
			printk("RUN stopped\n");
		}
		return NULL;
	}
	return "unsupported operation";
}

static int answer_command(int sock, const struct control_command *c, bool accepted,
			  const char *reason)
{
	uint8_t run_id[MOTION_UUID_SIZE];
	size_t len;

	current_run_id(run_id);
	int rc = control_encode_command_response(tx_frame + 4, CONTROL_MAX_TX_BYTES, c, accepted,
						 reason, run_id, &len);

	return rc != 0 ? rc : send_frame(sock, len, false);
}

static int handle_command(int sock, const struct control_message *m)
{
	const struct control_command *c = &m->u.command;

	if (c->response) {
		LOG_WRN("Unexpected command response ignored");
		return 0;
	}
	for (size_t i = 0; i < COMMAND_HISTORY; i++) {
		struct command_record *r = &commands[i];

		if (r->used && r->command_id == c->command_id) {
			if (strcmp(r->operation, c->operation) == 0) {
				return answer_command(sock, c, r->accepted, r->reason);
			}
			return answer_command(sock, c, false, "command_id reused");
		}
	}

	const char *reason = execute_command(c, &m->run_id);
	struct command_record *r = &commands[commands_next];

	commands_next = (commands_next + 1) % COMMAND_HISTORY;
	*r = (struct command_record){ .used = true, .command_id = c->command_id,
				      .accepted = reason == NULL, .reason = reason };
	strncpy(r->operation, c->operation, sizeof(r->operation) - 1);
	LOG_INF("Command %llu %s: %s", c->command_id, c->operation,
		reason == NULL ? "accepted" : reason);
	return answer_command(sock, c, reason == NULL, reason);
}

// Handles one complete frame. A negative return closes the connection.
static int handle_frame(int sock, size_t len, uint64_t rx_us, uint32_t peer_addr)
{
	static struct control_message m;
	int rc = control_decode(rx_frame + 4, len, &m);

	if (rc != 0) {
		return rc;
	}

	enum node_state s = control_state();

	if (s == NODE_STATE_CONNECTING) {
		if (m.body == CONTROL_BODY_HELLO_RESULT) {
			return handle_hello_result(sock, &m, peer_addr);
		}
		if (m.body != CONTROL_BODY_HEARTBEAT) {
			LOG_WRN("Body %d before hello_result ignored", m.body);
		}
		return 0;
	}

	// After hello_result every frame must come from the accepted physics session.
	struct control_peer peer;

	if (!control_peer_get(&peer) || m.sender_id != peer.sender_id ||
	    m.sender_session_id.size != MOTION_UUID_SIZE ||
	    memcmp(m.sender_session_id.bytes, peer.sender_session_id, MOTION_UUID_SIZE) != 0) {
		LOG_WRN("Control frame from another sender session");
		return -EPERM;
	}

	switch (m.body) {
	case CONTROL_BODY_HELLO_RESULT:
		return handle_hello_result(sock, &m, peer_addr);
	case CONTROL_BODY_CLOCK_EXCHANGE:
		return handle_clock_exchange(sock, &m, rx_us);
	case CONTROL_BODY_ASSOCIATION:
		return handle_association(sock, &m);
	case CONTROL_BODY_COMMAND:
		return handle_command(sock, &m);
	case CONTROL_BODY_HEARTBEAT:
		return 0; // liveness only; already refreshed by the complete frame
	default:
		LOG_DBG("Control body ignored");
		return 0;
	}
}

// ---------------------------------------------------------------------------
// Connection

static int open_connection(uint32_t *peer_addr)
{
	struct sockaddr_in addr = {
		.sin_family = AF_INET,
		.sin_port = htons(APP_CONTROL_PORT),
	};

	if (zsock_inet_pton(AF_INET, APP_RECEIVER_IPV4, &addr.sin_addr) != 1) {
		return -EINVAL;
	}
	*peer_addr = addr.sin_addr.s_addr;

	int sock = zsock_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);

	if (sock < 0) {
		return -errno;
	}
	// Small control frames (heartbeat, clock exchange) leave without Nagle delay.
	int one = 1;

	(void)zsock_setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
	if (zsock_connect(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
		int err = -errno;

		zsock_close(sock);
		return err;
	}
	// The socket stays blocking for connect(); every send/recv below passes
	// ZSOCK_MSG_DONTWAIT, so the control thread never blocks on I/O.
	return sock;
}

// Runs one connection until it ends. Returns -EACCES when hello was rejected.
static int run_connection(void)
{
	uint32_t peer_addr;
	int sock = open_connection(&peer_addr);

	if (sock < 0) {
		LOG_WRN("Control connect to %s:%d failed (%d)", APP_RECEIVER_IPV4,
			APP_CONTROL_PORT, sock);
		return sock;
	}
	LOG_INF("Control connected to %s:%d", APP_RECEIVER_IPV4, APP_CONTROL_PORT);

	uint8_t run_id[MOTION_UUID_SIZE];
	size_t len;
	int rc;

	current_run_id(run_id);
	rc = control_encode_hello(tx_frame + 4, CONTROL_MAX_TX_BYTES, udp_port, run_id, &len);
	if (rc == 0) {
		rc = send_frame(sock, len, false);
	}

	uint64_t now = app_now_us();
	uint64_t last_rx_us = now; // the expiry also bounds the wait for hello_result
	uint64_t next_heartbeat_us = now + APP_HEARTBEAT_INTERVAL_MS * 1000ULL;
	uint64_t frame_start_us = 0;
	size_t have = 0;
	size_t need = 4;

	while (rc == 0) {
		now = app_now_us();
		if (now - last_rx_us >= APP_CONNECTION_EXPIRY_MS * 1000ULL) {
			rc = -ETIMEDOUT;
			LOG_WRN("No control frame for %d ms", APP_CONNECTION_EXPIRY_MS);
			break;
		}
		if (have > 0 && now - frame_start_us >= APP_CONTROL_ASSEMBLY_MS * 1000ULL) {
			rc = -ETIMEDOUT;
			LOG_WRN("Control frame incomplete after %d ms", APP_CONTROL_ASSEMBLY_MS);
			break;
		}
		// Heartbeats start with the connection; hello_result does not wait for them.
		if (now >= next_heartbeat_us) {
			next_heartbeat_us += APP_HEARTBEAT_INTERVAL_MS * 1000ULL;
			if (next_heartbeat_us <= now) {
				// Late wake-up: skipped heartbeats are not replayed.
				next_heartbeat_us = now + APP_HEARTBEAT_INTERVAL_MS * 1000ULL;
			}
			rc = send_heartbeat(sock);
			if (rc != 0) {
				break;
			}
		}

		struct zsock_pollfd pfd = { .fd = sock, .events = ZSOCK_POLLIN };
		int wait_ms = (int)MIN((next_heartbeat_us - now + 999) / 1000,
				       (uint64_t)CONTROL_POLL_MAX_MS);

		if (zsock_poll(&pfd, 1, wait_ms) < 0) {
			rc = -errno;
			break;
		}
		if (pfd.revents & (ZSOCK_POLLERR | ZSOCK_POLLNVAL)) {
			rc = -ECONNRESET;
			break;
		}
		if (!(pfd.revents & (ZSOCK_POLLIN | ZSOCK_POLLHUP))) {
			continue;
		}

		ssize_t n = zsock_recv(sock, rx_frame + have, need - have, ZSOCK_MSG_DONTWAIT);

		if (n == 0) {
			rc = -ECONNRESET; // closed by the peer
			break;
		}
		if (n < 0) {
			if (errno == EAGAIN || errno == EWOULDBLOCK) {
				continue;
			}
			rc = -errno;
			break;
		}
		if (have == 0) {
			frame_start_us = app_now_us();
		}
		have += (size_t)n;
		if (have < need) {
			continue;
		}
		if (need == 4) {
			uint32_t body_len = sys_get_be32(rx_frame);

			// Reject zero and oversized lengths before reading the body.
			if (body_len == 0 || body_len > CONTROL_MAX_FRAME_BYTES) {
				LOG_WRN("Control frame length %u rejected", body_len);
				rc = -EMSGSIZE;
				break;
			}
			need = 4 + body_len;
			continue;
		}
		// Complete frame: boundary B for a clock exchange, liveness refresh.
		uint64_t rx_us = app_now_us();

		last_rx_us = rx_us;
		rc = handle_frame(sock, need - 4, rx_us, peer_addr);
		have = 0;
		need = 4;
	}

	zsock_close(sock);
	return rc;
}

static void control_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	if (udp_link_socket(K_FOREVER) < 0) {
		LOG_ERR("No UDP socket, control disabled");
		set_state(NODE_STATE_FAULT);
		return;
	}
	udp_port = udp_link_local_port();

	while (true) {
		wifi_wait_ready(K_FOREVER);
		set_state(NODE_STATE_CONNECTING);

		int rc = run_connection();
		bool was_connected = control_state() != NODE_STATE_CONNECTING;

		set_state(NODE_STATE_CONNECTING);
		link_lost(rc == -ETIMEDOUT ? "expiry"
			  : rc == -EACCES  ? "hello rejected"
					   : "closed or invalid frame");
		if (rc == -EACCES) {
			// Setup failure: stays in Fault until an explicit recovery (reset).
			set_state(NODE_STATE_FAULT);
			return;
		}
		if (was_connected) {
			LOG_INF("Reconnecting: new hello, clock setup and association required");
		}
		k_sleep(K_MSEC(APP_CONTROL_RETRY_MS));
	}
}

K_THREAD_DEFINE(control_tid, CONTROL_THREAD_STACK_SIZE, control_thread, NULL, NULL, NULL,
		CONTROL_THREAD_PRIORITY, 0, SYS_FOREVER_MS);

void control_start(void)
{
	k_thread_start(control_tid);
}
