// SPDX-License-Identifier: MIT

#ifndef FEEDBACK_H_
#define FEEDBACK_H_

#include <stdint.h>

#include "trace.h"

struct feedback_stats {
	uint32_t received;      // datagrams received
	uint32_t matched;       // valid responses to an open transaction
	uint32_t late;          // response after the local expiry
	uint32_t duplicate;     // second response to a completed transaction
	uint32_t unknown;       // no matching transaction
	uint32_t invalid;       // undecodable, wrong session/controller/version or inconsistent
	uint32_t rejected;      // decodable, but not from the accepted physics association:
				// sender endpoint/session, game session, writer epoch,
				// event identity or node not Ready
	uint32_t retired;       // open transaction sent under a retired association
	uint32_t not_canonical; // decodable but not canonically encoded
	uint32_t cues_applied;  // cues shown on the LED
	uint32_t cues_suppressed; // duplicate cue ID, queue full, expired before output,
				  // or cancelled by re-pairing/link loss
	uint32_t last_rtt_us;   // tr - t0 of the last matched response
};

void feedback_get_stats(struct feedback_stats *stats);

// Cancels every queued cue (re-pairing or control link loss). Each cancelled
// cue is counted and traced as suppressed with the given reason.
void feedback_cancel_cues(enum trace_reason reason);

#endif // FEEDBACK_H_
