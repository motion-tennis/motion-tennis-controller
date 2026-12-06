// SPDX-License-Identifier: MIT
//
// Encodes IMU samples as motion.v03.Envelope { controller_input } (spec/motion.proto).

#ifndef MOTION_CODEC_H_
#define MOTION_CODEC_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu.h"

// Maximum UDP payload for controller messages (docs/protocol.md).
#define MOTION_MAX_UDP_BYTES 1200
#define MOTION_UUID_SIZE     16

// The 16-byte controller session of this boot (created at system start).
const uint8_t *motion_codec_session_id(void);

// Next Envelope.message_seq of this sender session. The sequence is shared by
// UDP controller_input and TCP control envelopes. Returns -EOVERFLOW at the
// 2^56 - 1 wire limit (the session must be replaced before).
int motion_codec_next_message_seq(uint64_t *seq);

// Encodes one sample. Returns 0 and sets *out_len, or a negative errno.
// On success *message_seq is the Envelope.message_seq used.
int motion_encode_controller_input(const struct imu_sample *sample, uint8_t *buf,
				   size_t buf_size, size_t *out_len, uint64_t *message_seq);

// Cue kinds and outcomes as numbered in spec/motion.proto.
enum motion_cue_kind { MOTION_CUE_NONE = 0, MOTION_CUE_HIT = 1, MOTION_CUE_MISS = 2, MOTION_CUE_FAULT = 3 };

// Decoded content of a feedback_result. Identity checks against the control
// association (sender, game session, writer epoch, event) happen in feedback.c.
struct motion_feedback {
	uint32_t sender_id;          // Envelope.sender_id
	uint8_t sender_session_id[MOTION_UUID_SIZE];
	uint8_t sender_session_size; // as received; valid sessions have 16 bytes
	uint64_t request_seq;
	uint32_t outcome;            // motion.v03.Outcome
	bool committed;
	uint8_t game_session_id[MOTION_UUID_SIZE];
	uint8_t game_session_size;
	uint64_t writer_epoch;
	uint64_t batch_id;
	uint32_t event_index;
	uint64_t state_version;
	uint64_t simulation_tick;
	uint32_t cue_kind;           // enum motion_cue_kind
	uint64_t cue_id;
	float intensity;             // requested, normalised 0..1
	uint32_t duration_ms;
	bool electrical_eligible;
};

// Decodes an Envelope { feedback_result } and checks version, body, controller ID,
// sender session and the committed/outcome rule. Returns 0; -EBADMSG for
// undecodable data or a wrong version/body; -ESRCH for another controller or
// boot session; -EINVAL for an inconsistent message for this session (then
// out->request_seq is set).
int motion_decode_feedback(const uint8_t *buf, size_t len, struct motion_feedback *out);

// True if buf equals the canonical re-encoding of the envelope decoded last by
// motion_decode_feedback(). Called after the cue was handed to the output, so
// the check does not delay actuation (it only counts, it never rejects).
bool motion_feedback_is_canonical(const uint8_t *buf, size_t len);

#endif // MOTION_CODEC_H_
