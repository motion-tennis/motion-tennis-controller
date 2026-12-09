// SPDX-License-Identifier: MIT
//
// Test doubles for the monotonic clock and the trace recorder.

#ifndef FAKES_H_
#define FAKES_H_

#include <stdint.h>

// Value returned by esp_timer_get_time(), i.e. app_now_us().
extern int64_t fake_now_us;

// Calls of trace_transaction(TRACE_TRANSACTION_TIMEOUT, ...).
extern uint32_t fake_trace_timeouts;
extern uint64_t fake_trace_last_seq;

void fakes_reset(void);

#endif // FAKES_H_
