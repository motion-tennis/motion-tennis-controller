// SPDX-License-Identifier: MIT
//
// Pending transactions: every sent controller_input waits here for its matching
// feedback_result until the local expiry (docs/controller.md).

#ifndef PENDING_H_
#define PENDING_H_

#include <stdbool.h>
#include <stdint.h>

#include "control.h"

// Capacity from spec/reference-profile.json (controller_pending_transactions).
#define PENDING_CAPACITY 16

enum pending_result {
	PENDING_MATCHED,   // open transaction found and completed
	PENDING_LATE,      // transaction already retired as local timeout
	PENDING_DUPLICATE, // transaction already completed by an earlier response
	PENDING_RETIRED,   // open, but sent under an association that is no longer
			   // installed: not consumed, it ends as a local timeout
	PENDING_UNKNOWN,   // never sent or too old to classify
};

struct pending_stats {
	uint32_t timeouts;   // retired at t0 + expiry without a response
	uint32_t overloaded; // not sent because the table was full
};

// Registers a transaction before sending, with the association/calibration
// used for its transmission. Returns false if the table is full.
bool pending_add(uint64_t request_seq, uint64_t t0_us, uint64_t now_us,
		 const struct control_binding *binding);

// Completes a transaction whose stored binding equals *current. On
// PENDING_MATCHED and PENDING_LATE, *t0_us is set. An open entry with another
// binding is left open (PENDING_RETIRED): a late response from the same boot
// but a retired association can never drive feedback (docs/controller.md).
enum pending_result pending_take(uint64_t request_seq, uint64_t now_us,
				 const struct control_binding *current, uint64_t *t0_us);

// Turns a transaction that pending_take() just matched into a local timeout,
// because its response turned out to be recorded at or after the expiry.
void pending_retire_late(uint64_t request_seq);

// Retires transactions older than the expiry (each one traced as a timeout).
void pending_expire(uint64_t now_us);

// Removes a transaction whose send failed; it ends as input_dropped instead.
void pending_remove(uint64_t request_seq);

void pending_get_stats(struct pending_stats *stats);

#endif // PENDING_H_
