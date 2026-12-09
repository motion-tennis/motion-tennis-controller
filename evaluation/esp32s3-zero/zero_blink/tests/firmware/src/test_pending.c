// SPDX-License-Identifier: MIT
//
// Pending transaction table (src/pending.c): matching, expiry, late and
// duplicate classification, association binding and capacity.

#include <zephyr/ztest.h>

#include "app_config.h"
#include "fakes.h"
#include "pending.h"

#define EXPIRY APP_TRANSACTION_EXPIRY_US

static const struct control_binding binding_v1 = { .association_version = 1,
						   .calibration_id = 7 };
static const struct control_binding binding_v2 = { .association_version = 2,
						   .calibration_id = 7 };

// The module keeps its state for the whole test binary. Every test empties the
// table before it starts and uses its own request_seq range, so entries in the
// completed/expired history of earlier tests cannot be confused with its own.
static void pending_before(void *fixture)
{
	ARG_UNUSED(fixture);
	pending_expire(UINT64_MAX / 2);
	fakes_reset();
}

ZTEST_SUITE(pending, NULL, NULL, pending_before, NULL, NULL);

ZTEST(pending, test_take_matches_open_transaction)
{
	uint64_t t0 = 0;

	zassert_true(pending_add(100, 1000, 1000, &binding_v1));
	zassert_equal(pending_take(100, 1000 + EXPIRY - 1, &binding_v1, &t0), PENDING_MATCHED);
	zassert_equal(t0, 1000);
	zassert_equal(fake_trace_timeouts, 0);
}

ZTEST(pending, test_second_response_is_duplicate)
{
	uint64_t t0 = 0;

	zassert_true(pending_add(200, 1000, 1000, &binding_v1));
	zassert_equal(pending_take(200, 2000, &binding_v1, &t0), PENDING_MATCHED);
	zassert_equal(pending_take(200, 3000, &binding_v1, &t0), PENDING_DUPLICATE);
}

ZTEST(pending, test_response_at_expiry_is_late)
{
	struct pending_stats before, after;
	uint64_t t0 = 0;

	pending_get_stats(&before);
	zassert_true(pending_add(300, 1000, 1000, &binding_v1));
	// Expiry is inclusive: now - t0 >= expiry retires the transaction.
	zassert_equal(pending_take(300, 1000 + EXPIRY, &binding_v1, &t0), PENDING_LATE);
	zassert_equal(t0, 1000);
	pending_get_stats(&after);
	zassert_equal(after.timeouts - before.timeouts, 1);
	zassert_equal(fake_trace_timeouts, 1);
	zassert_equal(fake_trace_last_seq, 300);
}

ZTEST(pending, test_other_binding_is_retired_and_stays_open)
{
	uint64_t t0 = 0;

	zassert_true(pending_add(400, 1000, 1000, &binding_v1));
	zassert_equal(pending_take(400, 2000, &binding_v2, &t0), PENDING_RETIRED);
	// Not consumed: it still ends as a local timeout, never as a match under v2.
	zassert_equal(pending_take(400, 3000, &binding_v2, &t0), PENDING_RETIRED);
	pending_expire(1000 + EXPIRY);
	zassert_equal(fake_trace_timeouts, 1);
	zassert_equal(pending_take(400, 1000 + EXPIRY, &binding_v1, &t0), PENDING_LATE);
}

ZTEST(pending, test_calibration_change_is_retired)
{
	const struct control_binding recalibrated = { .association_version = 1,
						      .calibration_id = 8 };
	uint64_t t0 = 0;

	zassert_true(pending_add(450, 1000, 1000, &binding_v1));
	zassert_equal(pending_take(450, 2000, &recalibrated, &t0), PENDING_RETIRED);
}

ZTEST(pending, test_unknown_request_seq)
{
	uint64_t t0 = 12345;

	zassert_equal(pending_take(500, 1000, &binding_v1, &t0), PENDING_UNKNOWN);
	zassert_equal(t0, 12345, "t0 must not be written for an unknown transaction");
}

ZTEST(pending, test_full_table_counts_overload)
{
	struct pending_stats before, after;

	pending_get_stats(&before);
	for (uint64_t i = 0; i < PENDING_CAPACITY; i++) {
		zassert_true(pending_add(600 + i, 1000, 1000, &binding_v1), "entry %llu", i);
	}
	zassert_false(pending_add(600 + PENDING_CAPACITY, 1000, 1000, &binding_v1));
	pending_get_stats(&after);
	zassert_equal(after.overloaded - before.overloaded, 1);

	// Adding expires old entries first, which frees the table again.
	zassert_true(pending_add(700, 1000 + EXPIRY, 1000 + EXPIRY, &binding_v1));
	zassert_equal(fake_trace_timeouts, PENDING_CAPACITY);
}

ZTEST(pending, test_removed_transaction_is_unknown)
{
	uint64_t t0 = 0;

	zassert_true(pending_add(800, 1000, 1000, &binding_v1));
	pending_remove(800);
	zassert_equal(pending_take(800, 2000, &binding_v1, &t0), PENDING_UNKNOWN);
	pending_expire(1000 + EXPIRY);
	zassert_equal(fake_trace_timeouts, 0, "a removed send failure is not a timeout");
}

ZTEST(pending, test_retire_late_turns_match_into_timeout)
{
	struct pending_stats before, after;
	uint64_t t0 = 0;

	pending_get_stats(&before);
	zassert_true(pending_add(900, 1000, 1000, &binding_v1));
	zassert_equal(pending_take(900, 2000, &binding_v1, &t0), PENDING_MATCHED);
	pending_retire_late(900);
	pending_get_stats(&after);
	zassert_equal(after.timeouts - before.timeouts, 1);
	zassert_equal(fake_trace_last_seq, 900);
	// A repeated response is now classified as late, not as duplicate.
	zassert_equal(pending_take(900, 3000, &binding_v1, &t0), PENDING_LATE);
	zassert_equal(t0, 1000);
}
