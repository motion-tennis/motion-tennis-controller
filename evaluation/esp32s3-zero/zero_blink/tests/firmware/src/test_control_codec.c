// SPDX-License-Identifier: MIT
//
// Control-plane codec (src/control_codec.c): accepted and rejected bodies,
// canonical encoding, and the responses the controller sends.

#include <errno.h>
#include <string.h>
#include <zephyr/ztest.h>

#include <pb_decode.h>
#include <pb_encode.h>
#include "proto/motion.pb.h"

#include "app_config.h"
#include "control_codec.h"
#include "fakes.h"
#include "motion_codec.h"

static motion_v03_Envelope envelope;
static struct control_message msg;
static uint8_t buf[CONTROL_MAX_FRAME_BYTES];
static const uint8_t run_id[MOTION_UUID_SIZE] = { 1, 2, 3, 4, 5, 6, 7, 8,
						  9, 10, 11, 12, 13, 14, 15, 16 };

// An envelope from the physics peer with the given body tag (body left zero).
static void begin(pb_size_t body_tag)
{
	envelope = (motion_v03_Envelope)motion_v03_Envelope_init_zero;
	envelope.major = 0;
	envelope.minor = 3;
	envelope.sender_id = 100;
	envelope.sender_session_id.size = MOTION_UUID_SIZE;
	memset(envelope.sender_session_id.bytes, 0x55, MOTION_UUID_SIZE);
	envelope.message_seq = 1;
	envelope.which_body = body_tag;
}

static size_t encode(void)
{
	pb_ostream_t out = pb_ostream_from_buffer(buf, sizeof(buf));

	zassert_true(pb_encode(&out, motion_v03_Envelope_fields, &envelope), "%s",
		     PB_GET_ERROR(&out));
	return out.bytes_written;
}

// Decodes a frame produced by the controller into envelope.
static void decode(size_t len)
{
	envelope = (motion_v03_Envelope)motion_v03_Envelope_init_zero;
	pb_istream_t in = pb_istream_from_buffer(buf, len);

	zassert_true(pb_decode(&in, motion_v03_Envelope_fields, &envelope), "%s",
		     PB_GET_ERROR(&in));
	zassert_equal(envelope.sender_id, APP_CONTROLLER_ID);
	zassert_mem_equal(envelope.sender_session_id.bytes, motion_codec_session_id(),
			  MOTION_UUID_SIZE);
	zassert_mem_equal(envelope.run_id.bytes, run_id, MOTION_UUID_SIZE);
}

static void control_codec_before(void *fixture)
{
	ARG_UNUSED(fixture);
	fakes_reset();
}

ZTEST_SUITE(control_codec, NULL, NULL, control_codec_before, NULL, NULL);

ZTEST(control_codec, test_decode_hello_result)
{
	begin(motion_v03_Envelope_hello_result_tag);
	motion_v03_HelloResult *m = &envelope.body.hello_result;

	m->accepted = true;
	strcpy(m->reason, "ok");
	m->game_session_id.size = MOTION_UUID_SIZE;
	memset(m->game_session_id.bytes, 0x66, MOTION_UUID_SIZE);
	m->writer_epoch = 5;
	size_t len = encode();

	zassert_ok(control_decode(buf, len, &msg));
	zassert_equal(msg.body, CONTROL_BODY_HELLO_RESULT);
	zassert_equal(msg.sender_id, 100);
	zassert_equal(msg.sender_session_id.size, MOTION_UUID_SIZE);
	zassert_true(msg.u.hello_result.accepted);
	zassert_str_equal(msg.u.hello_result.reason, "ok");
	zassert_equal(msg.u.hello_result.game_session_id.size, MOTION_UUID_SIZE);
	zassert_equal(msg.u.hello_result.writer_epoch, 5);
}

ZTEST(control_codec, test_decode_association)
{
	begin(motion_v03_Envelope_association_tag);
	motion_v03_Association *m = &envelope.body.association;

	m->has_controller = true;
	m->controller.controller_id = APP_CONTROLLER_ID;
	m->controller.session_id.size = MOTION_UUID_SIZE;
	m->controller.request_seq = 3;
	m->person_id = 2;
	m->association_version = 4;
	m->calibration_id = 6;
	m->player_slot = 1;
	m->right_hand = true;
	m->command_id = 99;
	size_t len = encode();

	zassert_ok(control_decode(buf, len, &msg));
	zassert_equal(msg.body, CONTROL_BODY_ASSOCIATION);
	zassert_true(msg.u.association.has_controller);
	zassert_equal(msg.u.association.controller_id, APP_CONTROLLER_ID);
	zassert_equal(msg.u.association.association_version, 4);
	zassert_equal(msg.u.association.calibration_id, 6);
	zassert_true(msg.u.association.right_hand);
	zassert_equal(msg.u.association.command_id, 99);
	zassert_false(msg.u.association.response);
}

ZTEST(control_codec, test_decode_command)
{
	begin(motion_v03_Envelope_control_command_tag);
	motion_v03_ControlCommand *m = &envelope.body.control_command;

	m->command_id = 7;
	strcpy(m->operation, "run_start");
	m->writer_epoch = 2;
	m->batch_id = 8;
	size_t len = encode();

	zassert_ok(control_decode(buf, len, &msg));
	zassert_equal(msg.body, CONTROL_BODY_COMMAND);
	zassert_str_equal(msg.u.command.operation, "run_start");
	zassert_equal(msg.u.command.command_id, 7);
	zassert_equal(msg.u.command.batch_id, 8);
}

ZTEST(control_codec, test_decode_ignores_hello)
{
	begin(motion_v03_Envelope_hello_tag);
	strcpy(envelope.body.hello.role, "physics");
	size_t len = encode();

	zassert_ok(control_decode(buf, len, &msg));
	zassert_equal(msg.body, CONTROL_BODY_IGNORED);
}

ZTEST(control_codec, test_decode_rejects_udp_body)
{
	begin(motion_v03_Envelope_feedback_result_tag);
	size_t len = encode();

	zassert_equal(control_decode(buf, len, &msg), -EPROTO);
}

ZTEST(control_codec, test_decode_rejects_missing_body)
{
	begin(0);
	size_t len = encode();

	zassert_equal(control_decode(buf, len, &msg), -EBADMSG);
}

ZTEST(control_codec, test_decode_rejects_other_version)
{
	begin(motion_v03_Envelope_heartbeat_tag);
	envelope.major = 1;
	size_t len = encode();

	zassert_equal(control_decode(buf, len, &msg), -EBADMSG);
}

ZTEST(control_codec, test_decode_rejects_non_canonical_bytes)
{
	begin(motion_v03_Envelope_heartbeat_tag);
	envelope.body.heartbeat.heartbeat_seq = 1;
	size_t len = encode();

	// A repeated sender_id field (tag 3, varint) still decodes, but the bytes
	// differ from the canonical encoding of the decoded message.
	buf[len++] = (3 << 3) | 0;
	buf[len++] = 100;
	zassert_equal(control_decode(buf, len, &msg), -EBADMSG);
}

ZTEST(control_codec, test_encode_hello)
{
	size_t len;

	zassert_ok(control_encode_hello(buf, CONTROL_MAX_TX_BYTES, 41000, run_id, &len));
	decode(len);
	zassert_equal(envelope.which_body, motion_v03_Envelope_hello_tag);
	zassert_str_equal(envelope.body.hello.role, "controller");
	zassert_equal(envelope.body.hello.receive_udp_port, 41000);
	zassert_equal(envelope.body.hello.schema_sha256.size, 32);
	zassert_equal(envelope.body.hello.profile_sha256.size, 32);
}

ZTEST(control_codec, test_encode_clock_response)
{
	const struct control_clock_exchange request = { .exchange_id = 17,
							.source_send_us = 5000 };
	uint64_t send_us = 0;
	size_t len;

	fake_now_us = 9000;
	zassert_ok(control_encode_clock_response(buf, CONTROL_MAX_TX_BYTES, &request, 8000,
						 &send_us, run_id, &len));
	zassert_equal(send_us, 9000, "C is taken from the local clock");
	decode(len);
	const motion_v03_ClockExchange *m = &envelope.body.clock_exchange;

	zassert_equal(envelope.which_body, motion_v03_Envelope_clock_exchange_tag);
	zassert_equal(m->exchange_id, 17);
	zassert_equal(m->source_send_us, 5000, "A is echoed");
	zassert_equal(m->receiver_receive_us, 8000, "B is the receive boundary");
	zassert_equal(m->receiver_send_us, 9000);
	zassert_true(m->response);
}

ZTEST(control_codec, test_encode_association_response_echoes_request)
{
	struct control_association request = {
		.has_controller = true,
		.controller_id = APP_CONTROLLER_ID,
		.controller_session_id = { .size = MOTION_UUID_SIZE },
		.request_seq = 3,
		.association_version = 4,
		.calibration_id = 6,
		.player_slot = 2,
		.right_hand = true,
		.command_id = 99,
	};
	size_t len;

	zassert_ok(control_encode_association_response(buf, CONTROL_MAX_TX_BYTES, &request,
						       false, "busy", run_id, &len));
	decode(len);
	const motion_v03_Association *m = &envelope.body.association;

	zassert_equal(m->association_version, 4);
	zassert_equal(m->calibration_id, 6);
	zassert_equal(m->player_slot, 2);
	zassert_equal(m->command_id, 99);
	zassert_true(m->response);
	zassert_false(m->accepted);
	zassert_str_equal(m->reason, "busy");
}

ZTEST(control_codec, test_encode_heartbeat_hides_invalid_values)
{
	const struct control_heartbeat_out hb = {
		.heartbeat_seq = 3,
		.state = 3,
		.battery_valid = false,
		.battery_millivolts = 3700,
		.wifi_valid = true,
		.wifi_rssi_dbm = -55,
	};
	size_t len;

	zassert_ok(control_encode_heartbeat(buf, CONTROL_MAX_TX_BYTES, &hb, run_id, &len));
	decode(len);
	zassert_equal(envelope.body.heartbeat.heartbeat_seq, 3);
	zassert_equal(envelope.body.heartbeat.battery_millivolts, 0,
		      "an invalid battery value is not sent");
	zassert_equal(envelope.body.heartbeat.wifi_rssi_dbm, -55);
}

ZTEST(control_codec, test_message_seq_is_shared_with_udp)
{
	struct imu_sample sample = { .sample_id = 1 };
	uint8_t udp[MOTION_MAX_UDP_BYTES];
	uint64_t udp_seq;
	size_t len;

	zassert_ok(motion_encode_controller_input(&sample, udp, sizeof(udp), &len, &udp_seq));
	zassert_ok(control_encode_hello(buf, CONTROL_MAX_TX_BYTES, 41000, run_id, &len));
	decode(len);
	zassert_equal(envelope.message_seq, udp_seq + 1);
}
