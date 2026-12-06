// SPDX-License-Identifier: MIT

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <pb_decode.h>
#include <pb_encode.h>
#include "proto/motion.pb.h"

#include "app_config.h"
#include "app_time.h"
#include "control_codec.h"
#include "motion_codec.h"

LOG_MODULE_REGISTER(control_codec, LOG_LEVEL_INF);

#define PROTOCOL_MAJOR 0
#define PROTOCOL_MINOR 3
#define SHA256_SIZE    32

// Control-thread instances; the Envelope union is too large for a stack.
static motion_v03_Envelope rx_envelope;
static motion_v03_Envelope tx_envelope;

// Byte-wise comparison stream: re-encodes the decoded envelope and compares it
// with the received bytes without a second frame-sized buffer.
struct compare_state {
	const uint8_t *buf;
	size_t len;
	size_t pos;
};

static bool compare_write(pb_ostream_t *stream, const pb_byte_t *data, size_t count)
{
	struct compare_state *c = stream->state;

	if (c->pos + count > c->len || memcmp(c->buf + c->pos, data, count) != 0) {
		return false;
	}
	c->pos += count;
	return true;
}

static bool is_canonical(const motion_v03_Envelope *envelope, const uint8_t *buf, size_t len)
{
	struct compare_state c = { .buf = buf, .len = len, .pos = 0 };
	pb_ostream_t stream = { .callback = compare_write, .state = &c, .max_size = len };

	return pb_encode(&stream, motion_v03_Envelope_fields, envelope) && c.pos == len;
}

static void copy_uuid(struct control_uuid *dst, const uint8_t *bytes, pb_size_t size)
{
	dst->size = (uint8_t)MIN(size, sizeof(dst->bytes));
	memcpy(dst->bytes, bytes, dst->size);
}

int control_decode(const uint8_t *buf, size_t len, struct control_message *out)
{
	rx_envelope = (motion_v03_Envelope)motion_v03_Envelope_init_zero;
	pb_istream_t in = pb_istream_from_buffer(buf, len);

	if (!pb_decode(&in, motion_v03_Envelope_fields, &rx_envelope)) {
		LOG_WRN("Control frame not decodable: %s", PB_GET_ERROR(&in));
		return -EBADMSG;
	}
	if (rx_envelope.major != PROTOCOL_MAJOR || rx_envelope.minor != PROTOCOL_MINOR) {
		LOG_WRN("Control version %u.%u rejected", rx_envelope.major, rx_envelope.minor);
		return -EBADMSG;
	}
	// The contract accepts canonical bytes only (exact-hash schema, no unknown fields).
	if (!is_canonical(&rx_envelope, buf, len)) {
		LOG_WRN("Control frame is not canonically encoded");
		return -EBADMSG;
	}

	memset(out, 0, sizeof(*out));
	out->sender_id = rx_envelope.sender_id;
	copy_uuid(&out->sender_session_id, rx_envelope.sender_session_id.bytes,
		  rx_envelope.sender_session_id.size);
	copy_uuid(&out->run_id, rx_envelope.run_id.bytes, rx_envelope.run_id.size);

	switch (rx_envelope.which_body) {
	case motion_v03_Envelope_hello_result_tag: {
		const motion_v03_HelloResult *m = &rx_envelope.body.hello_result;
		struct control_hello_result *r = &out->u.hello_result;

		out->body = CONTROL_BODY_HELLO_RESULT;
		r->accepted = m->accepted;
		strncpy(r->reason, m->reason, sizeof(r->reason) - 1);
		copy_uuid(&r->game_session_id, m->game_session_id.bytes, m->game_session_id.size);
		r->writer_epoch = m->writer_epoch;
		return 0;
	}
	case motion_v03_Envelope_association_tag: {
		const motion_v03_Association *m = &rx_envelope.body.association;
		struct control_association *a = &out->u.association;

		out->body = CONTROL_BODY_ASSOCIATION;
		a->has_controller = m->has_controller;
		a->controller_id = m->controller.controller_id;
		copy_uuid(&a->controller_session_id, m->controller.session_id.bytes,
			  m->controller.session_id.size);
		a->request_seq = m->controller.request_seq;
		copy_uuid(&a->tracking_session_id, m->tracking_session_id.bytes,
			  m->tracking_session_id.size);
		a->person_id = m->person_id;
		a->association_version = m->association_version;
		a->calibration_id = m->calibration_id;
		a->player_slot = m->player_slot;
		a->right_hand = m->right_hand;
		a->command_id = m->command_id;
		a->response = m->response;
		a->accepted = m->accepted;
		return 0;
	}
	case motion_v03_Envelope_clock_exchange_tag: {
		const motion_v03_ClockExchange *m = &rx_envelope.body.clock_exchange;
		struct control_clock_exchange *c = &out->u.clock_exchange;

		out->body = CONTROL_BODY_CLOCK_EXCHANGE;
		c->exchange_id = m->exchange_id;
		c->source_send_us = m->source_send_us;
		c->receiver_receive_us = m->receiver_receive_us;
		c->receiver_send_us = m->receiver_send_us;
		c->response = m->response;
		return 0;
	}
	case motion_v03_Envelope_control_command_tag: {
		const motion_v03_ControlCommand *m = &rx_envelope.body.control_command;
		struct control_command *c = &out->u.command;

		out->body = CONTROL_BODY_COMMAND;
		c->command_id = m->command_id;
		strncpy(c->operation, m->operation, sizeof(c->operation) - 1);
		copy_uuid(&c->game_session_id, m->game_session_id.bytes, m->game_session_id.size);
		c->writer_epoch = m->writer_epoch;
		c->batch_id = m->batch_id;
		c->response = m->response;
		// configuration_json_utf8 is not used: configure is rejected explicitly.
		return 0;
	}
	case motion_v03_Envelope_heartbeat_tag:
		out->body = CONTROL_BODY_HEARTBEAT;
		out->u.heartbeat.heartbeat_seq = rx_envelope.body.heartbeat.heartbeat_seq;
		out->u.heartbeat.state = (uint32_t)rx_envelope.body.heartbeat.state;
		return 0;
	case motion_v03_Envelope_hello_tag:
	case motion_v03_Envelope_match_setup_tag:
		out->body = CONTROL_BODY_IGNORED;
		return 0;
	case 0:
		LOG_WRN("Control frame without body");
		return -EBADMSG;
	default:
		// UDP or state-stream body on the control connection.
		LOG_WRN("Body %u is not allowed on the control stream", rx_envelope.which_body);
		return -EPROTO;
	}
}

// Fills the common envelope fields. The message sequence is shared with the UDP
// controller_input envelopes of the same sender session.
static int begin_envelope(pb_size_t body_tag, const uint8_t *run_id)
{
	uint64_t seq;
	int rc = motion_codec_next_message_seq(&seq);

	if (rc != 0) {
		return rc;
	}
	tx_envelope = (motion_v03_Envelope)motion_v03_Envelope_init_zero;
	tx_envelope.major = PROTOCOL_MAJOR;
	tx_envelope.minor = PROTOCOL_MINOR;
	tx_envelope.sender_id = APP_CONTROLLER_ID;
	tx_envelope.sender_session_id.size = MOTION_UUID_SIZE;
	memcpy(tx_envelope.sender_session_id.bytes, motion_codec_session_id(), MOTION_UUID_SIZE);
	tx_envelope.message_seq = seq;
	tx_envelope.clock_id = APP_CLOCK_ID;
	// All zero while no run is assigned (16 bytes, as the envelope requires).
	tx_envelope.run_id.size = MOTION_UUID_SIZE;
	memcpy(tx_envelope.run_id.bytes, run_id, MOTION_UUID_SIZE);
	tx_envelope.which_body = body_tag;
	return 0;
}

static int finish_envelope(uint8_t *buf, size_t size, size_t *out_len)
{
	tx_envelope.sent_time_us = app_now_us();
	pb_ostream_t stream = pb_ostream_from_buffer(buf, size);

	if (!pb_encode(&stream, motion_v03_Envelope_fields, &tx_envelope)) {
		LOG_ERR("Control encoding failed: %s", PB_GET_ERROR(&stream));
		return -EMSGSIZE;
	}
	*out_len = stream.bytes_written;
	return 0;
}

static int hash_from_hex(const char *hex, uint8_t *out)
{
	return hex2bin(hex, strlen(hex), out, SHA256_SIZE) == SHA256_SIZE ? 0 : -EINVAL;
}

int control_encode_hello(uint8_t *buf, size_t size, uint16_t receive_udp_port,
			 const uint8_t *run_id, size_t *out_len)
{
	int rc = begin_envelope(motion_v03_Envelope_hello_tag, run_id);

	if (rc != 0) {
		return rc;
	}
	motion_v03_Hello *h = &tx_envelope.body.hello;

	strncpy(h->role, "controller", sizeof(h->role) - 1);
	h->profile_sha256.size = SHA256_SIZE;
	h->schema_sha256.size = SHA256_SIZE;
	if (hash_from_hex(APP_PROFILE_SHA256_HEX, h->profile_sha256.bytes) != 0 ||
	    hash_from_hex(APP_SCHEMA_SHA256_HEX, h->schema_sha256.bytes) != 0) {
		LOG_ERR("Invalid contract hash from the build");
		return -EINVAL;
	}
	h->receive_udp_port = receive_udp_port;
	return finish_envelope(buf, size, out_len);
}

int control_encode_heartbeat(uint8_t *buf, size_t size, const struct control_heartbeat_out *hb,
			     const uint8_t *run_id, size_t *out_len)
{
	int rc = begin_envelope(motion_v03_Envelope_heartbeat_tag, run_id);

	if (rc != 0) {
		return rc;
	}
	motion_v03_Heartbeat *m = &tx_envelope.body.heartbeat;

	m->heartbeat_seq = hb->heartbeat_seq;
	m->state = (motion_v03_NodeState)hb->state;
	m->association_version = hb->association_version;
	m->battery_valid = hb->battery_valid;
	m->battery_millivolts = hb->battery_valid ? hb->battery_millivolts : 0;
	m->battery_soc_percent = hb->battery_valid ? hb->battery_soc_percent : 0;
	m->temperature_valid = hb->temperature_valid;
	m->cpu_temperature_centi_c = hb->temperature_valid ? hb->cpu_temperature_centi_c : 0;
	m->wifi_valid = hb->wifi_valid;
	m->wifi_rssi_dbm = hb->wifi_valid ? hb->wifi_rssi_dbm : 0;
	m->control_frames_dropped = hb->control_frames_dropped;
	return finish_envelope(buf, size, out_len);
}

int control_encode_clock_response(uint8_t *buf, size_t size,
				  const struct control_clock_exchange *request,
				  uint64_t receive_us, uint64_t *send_us, const uint8_t *run_id,
				  size_t *out_len)
{
	int rc = begin_envelope(motion_v03_Envelope_clock_exchange_tag, run_id);

	if (rc != 0) {
		return rc;
	}
	motion_v03_ClockExchange *m = &tx_envelope.body.clock_exchange;

	m->exchange_id = request->exchange_id;
	m->source_send_us = request->source_send_us; // initiator time A, echoed
	m->receiver_receive_us = receive_us;         // B: complete request frame
	m->response = true;
	// C as late as possible: the remaining encoding takes a few microseconds and
	// the frame is handed to the socket right after this function returns.
	*send_us = app_now_us();
	m->receiver_send_us = *send_us;
	return finish_envelope(buf, size, out_len);
}

int control_encode_association_response(uint8_t *buf, size_t size,
					const struct control_association *request,
					bool accepted, const char *reason,
					const uint8_t *run_id, size_t *out_len)
{
	int rc = begin_envelope(motion_v03_Envelope_association_tag, run_id);

	if (rc != 0) {
		return rc;
	}
	motion_v03_Association *m = &tx_envelope.body.association;

	// Echo the received association and command unchanged.
	m->has_controller = request->has_controller;
	m->controller.controller_id = request->controller_id;
	m->controller.session_id.size = request->controller_session_id.size;
	memcpy(m->controller.session_id.bytes, request->controller_session_id.bytes,
	       request->controller_session_id.size);
	m->controller.request_seq = request->request_seq;
	m->tracking_session_id.size = request->tracking_session_id.size;
	memcpy(m->tracking_session_id.bytes, request->tracking_session_id.bytes,
	       request->tracking_session_id.size);
	m->person_id = request->person_id;
	m->association_version = request->association_version;
	m->calibration_id = request->calibration_id;
	m->player_slot = request->player_slot;
	m->right_hand = request->right_hand;
	m->command_id = request->command_id;
	m->response = true;
	m->accepted = accepted;
	if (reason != NULL) {
		strncpy(m->reason, reason, sizeof(m->reason) - 1);
	}
	return finish_envelope(buf, size, out_len);
}

int control_encode_command_response(uint8_t *buf, size_t size,
				    const struct control_command *request, bool accepted,
				    const char *reason, const uint8_t *run_id, size_t *out_len)
{
	int rc = begin_envelope(motion_v03_Envelope_control_command_tag, run_id);

	if (rc != 0) {
		return rc;
	}
	motion_v03_ControlCommand *m = &tx_envelope.body.control_command;

	m->command_id = request->command_id;
	strncpy(m->operation, request->operation, sizeof(m->operation) - 1);
	m->game_session_id.size = request->game_session_id.size;
	memcpy(m->game_session_id.bytes, request->game_session_id.bytes,
	       request->game_session_id.size);
	m->writer_epoch = request->writer_epoch;
	m->batch_id = request->batch_id;
	m->response = true;
	m->accepted = accepted;
	if (reason != NULL) {
		strncpy(m->reason, reason, sizeof(m->reason) - 1);
	}
	return finish_envelope(buf, size, out_len);
}
