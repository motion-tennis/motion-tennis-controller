// SPDX-License-Identifier: MIT

#include <errno.h>
#include <string.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>

#include <pb_decode.h>
#include <pb_encode.h>
#include "proto/motion.pb.h"

#include "app_time.h"
#include "app_config.h"
#include "motion_codec.h"

LOG_MODULE_REGISTER(motion_codec, LOG_LEVEL_INF);

#define PROTOCOL_MAJOR 0
#define PROTOCOL_MINOR 3
#define UUID_SIZE      MOTION_UUID_SIZE
// Every uint64 on the wire is limited to 2^56 - 1 (docs/protocol.md).
#define WIRE_UINT64_MAX ((1ULL << 56) - 1)

static uint8_t session_id[UUID_SIZE];
static uint64_t message_seq;
static struct k_spinlock seq_lock;

// The Envelope is a large union (all message types); keep it out of thread stacks.
// Separate instances for the encoding (IMU) and the receiver thread.
static motion_v03_Envelope envelope;
static motion_v03_Envelope rx_envelope;
static uint8_t rx_reencoded[MOTION_MAX_UDP_BYTES];

static int motion_codec_init(void)
{
	// A new session at every boot; IDs and counters are never reused across restarts.
	sys_rand_get(session_id, sizeof(session_id));
	message_seq = 0;
	return 0;
}

SYS_INIT(motion_codec_init, APPLICATION, 0);

const uint8_t *motion_codec_session_id(void)
{
	return session_id;
}

int motion_codec_next_message_seq(uint64_t *seq)
{
	int rc = 0;
	k_spinlock_key_t key = k_spin_lock(&seq_lock);

	if (message_seq >= WIRE_UINT64_MAX) {
		rc = -EOVERFLOW;
	} else {
		*seq = ++message_seq;
	}
	k_spin_unlock(&seq_lock, key);
	return rc;
}

int motion_encode_controller_input(const struct imu_sample *sample, uint8_t *buf,
				   size_t buf_size, size_t *out_len, uint64_t *out_message_seq)
{
	uint64_t seq;

	if (sample->sample_id > WIRE_UINT64_MAX || motion_codec_next_message_seq(&seq) != 0) {
		// The session must be replaced before reaching the wire limit.
		return -EOVERFLOW;
	}

	envelope = (motion_v03_Envelope)motion_v03_Envelope_init_zero;

	envelope.major = PROTOCOL_MAJOR;
	envelope.minor = PROTOCOL_MINOR;
	envelope.sender_id = APP_CONTROLLER_ID;
	envelope.sender_session_id.size = UUID_SIZE;
	memcpy(envelope.sender_session_id.bytes, session_id, UUID_SIZE);
	envelope.message_seq = seq;
	envelope.clock_id = APP_CLOCK_ID;
	// run_id of the active run, assigned by the control plane with run_start.
	envelope.run_id.size = UUID_SIZE;
	memcpy(envelope.run_id.bytes, sample->run_id, UUID_SIZE);

	envelope.which_body = motion_v03_Envelope_controller_input_tag;
	motion_v03_ControllerInput *in = &envelope.body.controller_input;

	in->has_transaction = true;
	in->transaction.controller_id = APP_CONTROLLER_ID;
	in->transaction.session_id.size = UUID_SIZE;
	memcpy(in->transaction.session_id.bytes, session_id, UUID_SIZE);
	in->transaction.request_seq = sample->sample_id;

	in->t0_us = sample->t0_us;
	in->sample_id = sample->sample_id;

	// Polling read: the time the driver read the data, not a hardware capture.
	// Uncertainty is one sampling period of the sensor (200 Hz).
	in->has_capture = true;
	in->capture.value_us = sample->capture_us;
	in->capture.clock_id = APP_CLOCK_ID;
	in->capture.kind = motion_v03_TimeKind_DRIVER_FRAME;
	in->capture.uncertainty_us = 5000;
	in->capture.timing_valid = true;

	// The MPU-6050 has no sensor timestamp; 0 (field absent).
	in->original_sensor_ticks = 0;
	// Binding installed over the control connection when this sample started.
	in->association_version = sample->association_version;
	in->calibration_id = sample->calibration_id;

	in->has_specific_force_m_s2 = true;
	in->specific_force_m_s2.x = sample->accel_m_s2[0];
	in->specific_force_m_s2.y = sample->accel_m_s2[1];
	in->specific_force_m_s2.z = sample->accel_m_s2[2];
	in->has_angular_velocity_rad_s = true;
	in->angular_velocity_rad_s.x = sample->gyro_rad_s[0];
	in->angular_velocity_rad_s.y = sample->gyro_rad_s[1];
	in->angular_velocity_rad_s.z = sample->gyro_rad_s[2];
	in->sensor_saturated = sample->saturated;
	// No battery measurement yet (0 = unknown).
	in->battery_millivolts = 0;

	// Set last so it is as close as possible to the actual send.
	envelope.sent_time_us = app_now_us();

	pb_ostream_t stream = pb_ostream_from_buffer(buf, MIN(buf_size, MOTION_MAX_UDP_BYTES));

	if (!pb_encode(&stream, motion_v03_Envelope_fields, &envelope)) {
		LOG_ERR("Encoding failed: %s", PB_GET_ERROR(&stream));
		return -EMSGSIZE;
	}
	*out_len = stream.bytes_written;
	*out_message_seq = envelope.message_seq;
	return 0;
}

bool motion_feedback_is_canonical(const uint8_t *buf, size_t len)
{
	// The protocol accepts only canonical bytes: compare with a re-encoding of
	// the last decoded envelope.
	pb_ostream_t re = pb_ostream_from_buffer(rx_reencoded, sizeof(rx_reencoded));

	return pb_encode(&re, motion_v03_Envelope_fields, &rx_envelope) &&
	       re.bytes_written == len && memcmp(rx_reencoded, buf, len) == 0;
}

int motion_decode_feedback(const uint8_t *buf, size_t len, struct motion_feedback *out)
{
	rx_envelope = (motion_v03_Envelope)motion_v03_Envelope_init_zero;
	pb_istream_t in = pb_istream_from_buffer(buf, len);

	if (!pb_decode(&in, motion_v03_Envelope_fields, &rx_envelope)) {
		LOG_WRN("Decoding failed: %s", PB_GET_ERROR(&in));
		return -EBADMSG;
	}

	if (rx_envelope.major != PROTOCOL_MAJOR || rx_envelope.minor != PROTOCOL_MINOR) {
		LOG_WRN("Version %u.%u rejected", rx_envelope.major, rx_envelope.minor);
		return -EBADMSG;
	}
	if (rx_envelope.which_body != motion_v03_Envelope_feedback_result_tag) {
		LOG_WRN("Unexpected body %u", rx_envelope.which_body);
		return -EBADMSG;
	}

	const motion_v03_FeedbackResult *fb = &rx_envelope.body.feedback_result;
	const motion_v03_Transaction *tr = &fb->transaction;

	if (!fb->has_transaction || tr->controller_id != APP_CONTROLLER_ID ||
	    tr->session_id.size != UUID_SIZE ||
	    memcmp(tr->session_id.bytes, session_id, UUID_SIZE) != 0) {
		// Wrong controller or an earlier boot session.
		return -ESRCH;
	}
	out->request_seq = tr->request_seq;
	bool hit_or_miss = fb->outcome == motion_v03_Outcome_HIT ||
			   fb->outcome == motion_v03_Outcome_MISS;

	// Hit/miss requires a committed result; failures are never committed.
	if (fb->committed != hit_or_miss) {
		LOG_WRN("Request %llu: committed=%d does not match outcome %d",
			tr->request_seq, fb->committed, fb->outcome);
		return -EINVAL;
	}

	out->request_seq = tr->request_seq;
	out->sender_id = rx_envelope.sender_id;
	out->sender_session_size = (uint8_t)MIN(rx_envelope.sender_session_id.size, UUID_SIZE);
	memcpy(out->sender_session_id, rx_envelope.sender_session_id.bytes, out->sender_session_size);
	out->outcome = fb->outcome;
	out->committed = fb->committed;
	out->game_session_size = (uint8_t)MIN(fb->game_session_id.size, UUID_SIZE);
	memcpy(out->game_session_id, fb->game_session_id.bytes, out->game_session_size);
	out->writer_epoch = fb->writer_epoch;
	out->batch_id = fb->batch_id;
	out->event_index = fb->event_index;
	out->state_version = fb->state_version;
	out->simulation_tick = fb->simulation_tick;
	out->cue_kind = fb->has_cue ? fb->cue.kind : MOTION_CUE_NONE;
	out->cue_id = fb->has_cue ? fb->cue.cue_id : 0;
	out->intensity = fb->has_cue ? fb->cue.intensity : 0.0f;
	out->duration_ms = fb->has_cue ? fb->cue.duration_ms : 0;
	out->electrical_eligible = fb->has_cue && fb->cue.electrical_eligible;
	return 0;
}
