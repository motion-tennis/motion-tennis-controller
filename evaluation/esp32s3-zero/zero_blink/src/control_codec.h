// SPDX-License-Identifier: MIT
//
// Control-plane messages on the physics control connection (TCP 41040): the
// same motion.v03.Envelope as UDP, four-byte big-endian length framing
// (docs/protocol.md "Control operations and lifecycle"). Only the control thread
// uses these functions.

#ifndef CONTROL_CODEC_H_
#define CONTROL_CODEC_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "motion_codec.h"

// Bounded control frame accepted by the controller. The largest body the
// controller accepts on this connection is control_command with a structural
// maximum of 4379 bytes (documentation evidence/s0-contract-report.json). The
// 65536-byte outer limit is not an allocation instruction.
#define CONTROL_MAX_FRAME_BYTES 4400
// Largest frame the controller sends (hello is 173 bytes at its structural
// maximum; responses never carry configuration JSON).
#define CONTROL_MAX_TX_BYTES 512

#define CONTROL_REASON_MAX 128
#define CONTROL_OPERATION_MAX 16

enum control_body {
	CONTROL_BODY_HELLO_RESULT,
	CONTROL_BODY_ASSOCIATION,
	CONTROL_BODY_CLOCK_EXCHANGE,
	CONTROL_BODY_COMMAND,
	CONTROL_BODY_HEARTBEAT,
	// Valid control-stream body that the controller does not handle (hello,
	// match_setup): ignored, the connection stays open.
	CONTROL_BODY_IGNORED,
};

struct control_uuid {
	uint8_t bytes[MOTION_UUID_SIZE];
	uint8_t size; // 0..16 as received; valid identities have exactly 16
};

struct control_hello_result {
	bool accepted;
	char reason[CONTROL_REASON_MAX + 1];
	struct control_uuid game_session_id;
	uint64_t writer_epoch;
};

// Association as received. Every field is kept so that an idempotent retry can
// be compared with the original installation and echoed unchanged.
struct control_association {
	bool has_controller;
	uint32_t controller_id;
	struct control_uuid controller_session_id;
	uint64_t request_seq;
	struct control_uuid tracking_session_id;
	uint32_t person_id;
	uint32_t association_version;
	uint32_t calibration_id;
	uint32_t player_slot;
	bool right_hand;
	uint64_t command_id;
	bool response;
	bool accepted;
};

struct control_clock_exchange {
	uint64_t exchange_id;
	uint64_t source_send_us;
	uint64_t receiver_receive_us;
	uint64_t receiver_send_us;
	bool response;
};

struct control_command {
	uint64_t command_id;
	char operation[CONTROL_OPERATION_MAX + 1];
	struct control_uuid game_session_id;
	uint64_t writer_epoch;
	uint64_t batch_id;
	bool response;
};

struct control_heartbeat_in {
	uint64_t heartbeat_seq;
	uint32_t state;
};

struct control_message {
	uint32_t sender_id;
	struct control_uuid sender_session_id;
	struct control_uuid run_id;
	enum control_body body;
	union {
		struct control_hello_result hello_result;
		struct control_association association;
		struct control_clock_exchange clock_exchange;
		struct control_command command;
		struct control_heartbeat_in heartbeat;
	} u;
};

// Health and state carried by the controller's heartbeat (motion.v03.Heartbeat).
struct control_heartbeat_out {
	uint64_t heartbeat_seq;
	uint32_t state; // motion.v03.NodeState
	uint32_t association_version;
	bool battery_valid;
	uint32_t battery_millivolts;
	uint32_t battery_soc_percent;
	bool temperature_valid;
	int32_t cpu_temperature_centi_c;
	bool wifi_valid;
	int32_t wifi_rssi_dbm;
	uint32_t control_frames_dropped;
};

// Decodes one control frame body. Returns 0; -EBADMSG for undecodable or
// non-canonical bytes, a wrong protocol version or a missing body; -EPROTO for
// a body that is not allowed on the control stream (UDP or state-stream bodies).
// Both errors close the connection; payload bytes are never rescanned.
int control_decode(const uint8_t *buf, size_t len, struct control_message *out);

// Encoders write one Envelope into buf (without the length prefix) and set
// *out_len. Each returns 0 or a negative errno. The envelope carries this boot's
// sender session, the shared message sequence and the current run_id.
int control_encode_hello(uint8_t *buf, size_t size, uint16_t receive_udp_port,
			 const uint8_t *run_id, size_t *out_len);
int control_encode_heartbeat(uint8_t *buf, size_t size, const struct control_heartbeat_out *hb,
			     const uint8_t *run_id, size_t *out_len);
// Answers a Pi-initiated exchange. receive_us is boundary B (complete request
// frame). Boundary C is taken inside, immediately before encoding, and returned
// in *send_us; the caller hands the frame to the socket right afterwards.
int control_encode_clock_response(uint8_t *buf, size_t size,
				  const struct control_clock_exchange *request,
				  uint64_t receive_us, uint64_t *send_us, const uint8_t *run_id,
				  size_t *out_len);
int control_encode_association_response(uint8_t *buf, size_t size,
					const struct control_association *request,
					bool accepted, const char *reason,
					const uint8_t *run_id, size_t *out_len);
int control_encode_command_response(uint8_t *buf, size_t size,
				    const struct control_command *request, bool accepted,
				    const char *reason, const uint8_t *run_id, size_t *out_len);

#endif // CONTROL_CODEC_H_
