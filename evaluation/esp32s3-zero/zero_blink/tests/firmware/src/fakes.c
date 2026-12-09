// SPDX-License-Identifier: MIT

#include "fakes.h"

#include <esp_timer.h>

#include "trace.h"

int64_t fake_now_us;
uint32_t fake_trace_timeouts;
uint64_t fake_trace_last_seq;

void fakes_reset(void)
{
	fake_now_us = 0;
	fake_trace_timeouts = 0;
	fake_trace_last_seq = 0;
}

int64_t esp_timer_get_time(void)
{
	return fake_now_us;
}

void trace_transaction(enum trace_type type, uint64_t request_seq)
{
	if (type == TRACE_TRANSACTION_TIMEOUT) {
		fake_trace_timeouts++;
		fake_trace_last_seq = request_seq;
	}
}
