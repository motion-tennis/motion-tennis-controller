// SPDX-License-Identifier: MIT
//
// UDP codec (src/motion_codec.c): controller_input encoding and the
// feedback_result acceptance rules.

#include <string.h>
#include <zephyr/ztest.h>

#include <pb_decode.h>
#include <pb_encode.h>
#include "proto/motion.pb.h"

#include "app_config.h"
#include "fakes.h"
#include "motion_codec.h"

#define WIRE_UINT64_MAX ((1ULL << 56) - 1)

// Large nanopb messages stay off the test thread stack.
static motion_v03_Envelope envelope;
static uint8_t buf[MOTION_MAX_UDP_BYTES];

static struct imu_sample make_sample(void)
{
	struct imu_sample s = {
		.sample_id = 42,
		.t0_us = 1000000,
		.capture_us = 1000030,
		.accel_m_s2 = { 0.5f, -9.75f, 1.25f },
		.gyro_rad_s = { 0.1f, -0.2f, 3.0f },
		.saturated = true,
		.association_version = 3,
		.calibration_id = 9,
	};

	for (int i = 0; i < MOTION_UUID_SIZE; i++) {
		s.run_id[i] = (uint8_t)(0xa0 + i);
	}
	return s;
}

static void decode_envelope(const uint8_t *data, size_t len)
{
	envelope = (motion_v03_Envelope)motion_v03_Envelope_init_zero;
	pb_istream_t in = pb_istream_from_buffer(data, len);

	zassert_true(pb_decode(&in, motion_v03_Envelope_fields, &envelope), "%s",
		     PB_GET_ERROR(&in));
}

// A committed HIT for request_seq addressed to this controller and boot session.
static void make_feedback(uint64_t request_seq)
{
	envelope = (motion_v03_Envelope)motion_v03_Envelope_init_zero;
	envelope.major = 0;
	envelope.minor = 3;
	envelope.sender_id = 100;
	envelope.sender_session_id.size = MOTION_UUID_SIZE;
	memset(envelope.sender_session_id.bytes, 0x55, MOTION_UUID_SIZE);
	envelope.which_body = motion_v03_Envelope_feedback_result_tag;

	motion_v03_FeedbackResult *fb = &envelope.body.feedback_result;

	fb->has_transaction = true;
	fb->transaction.controller_id = APP_CONTROLLER_ID;
	fb->transaction.session_id.size = MOTION_UUID_SIZE;
	memcpy(fb->transaction.session_id.bytes, motion_codec_session_id(), MOTION_UUID_SIZE);
	fb->transaction.request_seq = request_seq;
	fb->outcome = motion_v03_Outcome_HIT;
	fb->committed = true;
	fb->game_session_id.size = MOTION_UUID_SIZE;
	memset(fb->game_session_id.bytes, 0x66, MOTION_UUID_SIZE);
	fb->writer_epoch = 4;
	fb->batch_id = 11;
	fb->event_index = 2;
	fb->state_version = 12;
	fb->simulation_tick = 13;
	fb->has_cue = true;
	fb->cue.kind = motion_v03_CueKind_CUE_HIT;
	fb->cue.cue_id = 77;
	fb->cue.intensity = 0.75f;
	fb->cue.duration_ms = 120;
	fb->cue.electrical_eligible = true;
}

static size_t encode_envelope(void)
{
	pb_ostream_t out = pb_ostream_from_buffer(buf, sizeof(buf));

	zassert_true(pb_encode(&out, motion_v03_Envelope_fields, &envelope), "%s",
		     PB_GET_ERROR(&out));
	return out.bytes_written;
}

static void motion_codec_before(void *fixture)
{
	ARG_UNUSED(fixture);
	fakes_reset();
}

ZTEST_SUITE(motion_codec, NULL, NULL, motion_codec_before, NULL, NULL);

ZTEST(motion_codec, test_encode_controller_input_fields)
{
	struct imu_sample s = make_sample();
	size_t len = 0;
	uint64_t seq = 0;

	fake_now_us = 1000100;
	zassert_ok(motion_encode_controller_input(&s, buf, sizeof(buf), &len, &seq));
	zassert_true(len > 0 && len <= IMU_PACKET_MAX_BYTES, "len %zu", len);
	decode_envelope(buf, len);

	zassert_equal(envelope.major, 0);
	zassert_equal(envelope.minor, 3);
	zassert_equal(envelope.sender_id, APP_CONTROLLER_ID);
	zassert_equal(envelope.message_seq, seq);
	zassert_equal(envelope.clock_id, APP_CLOCK_ID);
	zassert_equal(envelope.sent_time_us, 1000100);
	zassert_equal(envelope.sender_session_id.size, MOTION_UUID_SIZE);
	zassert_mem_equal(envelope.sender_session_id.bytes, motion_codec_session_id(),
			  MOTION_UUID_SIZE);
	zassert_equal(envelope.run_id.size, MOTION_UUID_SIZE);
	zassert_mem_equal(envelope.run_id.bytes, s.run_id, MOTION_UUID_SIZE);
	zassert_equal(envelope.which_body, motion_v03_Envelope_controller_input_tag);

	const motion_v03_ControllerInput *in = &envelope.body.controller_input;

	zassert_true(in->has_transaction);
	zassert_equal(in->transaction.controller_id, APP_CONTROLLER_ID);
	zassert_mem_equal(in->transaction.session_id.bytes, motion_codec_session_id(),
			  MOTION_UUID_SIZE);
	zassert_equal(in->transaction.request_seq, 42, "request_seq is the sample_id");
	zassert_equal(in->sample_id, 42);
	zassert_equal(in->t0_us, 1000000);
	zassert_equal(in->capture.value_us, 1000030);
	zassert_equal(in->capture.kind, motion_v03_TimeKind_DRIVER_FRAME);
	zassert_equal(in->original_sensor_ticks, 0, "MPU-6050 has no sensor timestamp");
	zassert_equal(in->association_version, 3);
	zassert_equal(in->calibration_id, 9);
	zassert_equal(in->specific_force_m_s2.y, -9.75f);
	zassert_equal(in->angular_velocity_rad_s.z, 3.0f);
	zassert_true(in->sensor_saturated);
}

ZTEST(motion_codec, test_message_seq_increments)
{
	struct imu_sample s = make_sample();
	size_t len;
	uint64_t first, second;

	zassert_ok(motion_encode_controller_input(&s, buf, sizeof(buf), &len, &first));
	zassert_ok(motion_encode_controller_input(&s, buf, sizeof(buf), &len, &second));
	zassert_equal(second, first + 1);
}

ZTEST(motion_codec, test_encode_rejects_too_small_buffer)
{
	struct imu_sample s = make_sample();
	size_t len;
	uint64_t seq;

	zassert_equal(motion_encode_controller_input(&s, buf, 10, &len, &seq), -EMSGSIZE);
}

ZTEST(motion_codec, test_encode_rejects_sample_id_beyond_wire_limit)
{
	struct imu_sample s = make_sample();
	size_t len;
	uint64_t seq;

	s.sample_id = WIRE_UINT64_MAX + 1;
	zassert_equal(motion_encode_controller_input(&s, buf, sizeof(buf), &len, &seq),
		      -EOVERFLOW);
}

ZTEST(motion_codec, test_decode_committed_hit)
{
	struct motion_feedback fb;

	make_feedback(42);
	size_t len = encode_envelope();

	zassert_ok(motion_decode_feedback(buf, len, &fb));
	zassert_equal(fb.request_seq, 42);
	zassert_equal(fb.sender_id, 100);
	zassert_equal(fb.sender_session_size, MOTION_UUID_SIZE);
	zassert_equal(fb.outcome, motion_v03_Outcome_HIT);
	zassert_true(fb.committed);
	zassert_equal(fb.game_session_size, MOTION_UUID_SIZE);
	zassert_equal(fb.writer_epoch, 4);
	zassert_equal(fb.batch_id, 11);
	zassert_equal(fb.event_index, 2);
	zassert_equal(fb.cue_kind, MOTION_CUE_HIT);
	zassert_equal(fb.cue_id, 77);
	zassert_equal(fb.intensity, 0.75f);
	zassert_equal(fb.duration_ms, 120);
	zassert_true(fb.electrical_eligible);
	zassert_true(motion_feedback_is_canonical(buf, len));
}

ZTEST(motion_codec, test_decode_without_cue)
{
	struct motion_feedback fb;

	make_feedback(43);
	envelope.body.feedback_result.has_cue = false;
	size_t len = encode_envelope();

	zassert_ok(motion_decode_feedback(buf, len, &fb));
	zassert_equal(fb.cue_kind, MOTION_CUE_NONE);
	zassert_false(fb.electrical_eligible);
}

ZTEST(motion_codec, test_decode_rejects_garbage)
{
	static const uint8_t garbage[] = { 0xff, 0xff, 0xff, 0xff, 0xff };
	struct motion_feedback fb;

	zassert_equal(motion_decode_feedback(garbage, sizeof(garbage), &fb), -EBADMSG);
}

ZTEST(motion_codec, test_decode_rejects_other_version)
{
	struct motion_feedback fb;

	make_feedback(44);
	envelope.minor = 2;
	size_t len = encode_envelope();

	zassert_equal(motion_decode_feedback(buf, len, &fb), -EBADMSG);
}

ZTEST(motion_codec, test_decode_rejects_other_body)
{
	struct motion_feedback fb;

	make_feedback(45);
	envelope.which_body = motion_v03_Envelope_heartbeat_tag;
	envelope.body.heartbeat = (motion_v03_Heartbeat)motion_v03_Heartbeat_init_zero;
	size_t len = encode_envelope();

	zassert_equal(motion_decode_feedback(buf, len, &fb), -EBADMSG);
}

ZTEST(motion_codec, test_decode_rejects_other_controller)
{
	struct motion_feedback fb;

	make_feedback(46);
	envelope.body.feedback_result.transaction.controller_id = APP_CONTROLLER_ID + 1;
	size_t len = encode_envelope();

	zassert_equal(motion_decode_feedback(buf, len, &fb), -ESRCH);
}

ZTEST(motion_codec, test_decode_rejects_earlier_boot_session)
{
	struct motion_feedback fb;

	make_feedback(47);
	envelope.body.feedback_result.transaction.session_id.bytes[0] ^= 0xff;
	size_t len = encode_envelope();

	zassert_equal(motion_decode_feedback(buf, len, &fb), -ESRCH);
}

ZTEST(motion_codec, test_decode_rejects_uncommitted_hit)
{
	struct motion_feedback fb;

	make_feedback(48);
	envelope.body.feedback_result.committed = false;
	size_t len = encode_envelope();

	zassert_equal(motion_decode_feedback(buf, len, &fb), -EINVAL);
	zassert_equal(fb.request_seq, 48, "request_seq is set for an inconsistent message");
}

ZTEST(motion_codec, test_decode_rejects_committed_failure)
{
	struct motion_feedback fb;

	make_feedback(49);
	envelope.body.feedback_result.outcome = motion_v03_Outcome_TIMEOUT;
	size_t len = encode_envelope();

	zassert_equal(motion_decode_feedback(buf, len, &fb), -EINVAL);
}

ZTEST(motion_codec, test_decode_accepts_uncommitted_failure)
{
	struct motion_feedback fb;

	make_feedback(50);
	envelope.body.feedback_result.outcome = motion_v03_Outcome_OVERLOADED;
	envelope.body.feedback_result.committed = false;
	size_t len = encode_envelope();

	zassert_ok(motion_decode_feedback(buf, len, &fb));
	zassert_equal(fb.outcome, motion_v03_Outcome_OVERLOADED);
}

ZTEST(motion_codec, test_canonical_check_detects_different_bytes)
{
	struct motion_feedback fb;

	make_feedback(51);
	size_t len = encode_envelope();

	zassert_ok(motion_decode_feedback(buf, len, &fb));
	zassert_false(motion_feedback_is_canonical(buf, len - 1));
	buf[len - 1] ^= 0x01;
	zassert_false(motion_feedback_is_canonical(buf, len));
}
