// SPDX-License-Identifier: MIT
//
// Node state machine and physics control connection (TCP 41040):
// hello/hello_result, Pi-initiated clock exchange, association installation,
// heartbeat and pause/resume/run_start/run_stop commands
// (documentation docs/controller.md and docs/protocol.md).

#ifndef CONTROL_H_
#define CONTROL_H_

#include <stdbool.h>
#include <stdint.h>

#include "motion_codec.h"

// Node states of docs/controller.md. The values from CONNECTING on equal
// motion.v03.NodeState; BOOT is reported as NODE_UNSPECIFIED.
enum node_state {
	NODE_STATE_BOOT = 0,
	NODE_STATE_CONNECTING = 1,
	NODE_STATE_PAIRING = 2,
	NODE_STATE_READY = 3,
	NODE_STATE_SUSPENDED = 4,
	NODE_STATE_FAULT = 5,
};

// Installed association. association_version 0 means none is installed.
struct control_binding {
	uint32_t association_version;
	uint32_t calibration_id;
};

// The physics peer accepted by hello_result on the current connection.
struct control_peer {
	uint32_t sender_id;
	uint8_t sender_session_id[MOTION_UUID_SIZE];
	uint8_t game_session_id[MOTION_UUID_SIZE];
	uint64_t writer_epoch;
	uint32_t ipv4_addr;  // network byte order
	uint32_t generation; // increments with every accepted hello_result
};

// Starts the control thread (after Wi-Fi start).
void control_start(void);

enum node_state control_state(void);

// Context for one regular sampling boundary: returns false while no run is
// active (no transaction is started then); otherwise the binding and run ID
// that the sample carries and its pending entry keeps.
bool control_sample_context(struct control_binding *binding, uint8_t run_id[MOTION_UUID_SIZE]);

// Currently installed association (association_version 0 if none).
void control_binding_get(struct control_binding *binding);

// run_id of the current or last run (from run_start); false while none was
// assigned in this boot, then out is all zero.
bool control_run_id_get(uint8_t out[MOTION_UUID_SIZE]);

// The accepted physics peer; false while there is none.
bool control_peer_get(struct control_peer *peer);

#endif // CONTROL_H_
