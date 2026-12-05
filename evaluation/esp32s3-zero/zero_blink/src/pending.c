// SPDX-License-Identifier: MIT

#include <zephyr/kernel.h>

#include "app_config.h"
#include "pending.h"
#include "trace.h"

// Recently completed / expired transactions, to classify duplicate and late responses.
#define HISTORY_SIZE 32

struct entry {
	uint64_t request_seq;
	uint64_t t0_us;
	struct control_binding binding; // association/calibration at transmission
	bool used;
};

struct history {
	struct entry e[HISTORY_SIZE];
	size_t next;
};

static struct entry table[PENDING_CAPACITY];
static struct history completed;
static struct history expired;
static struct pending_stats stats;
static K_MUTEX_DEFINE(lock);

static void history_add(struct history *h, const struct entry *e)
{
	h->e[h->next] = *e;
	h->next = (h->next + 1) % HISTORY_SIZE;
}

static const struct entry *history_find(const struct history *h, uint64_t request_seq)
{
	for (size_t i = 0; i < HISTORY_SIZE; i++) {
		if (h->e[i].used && h->e[i].request_seq == request_seq) {
			return &h->e[i];
		}
	}
	return NULL;
}

static void expire_locked(uint64_t now_us)
{
	for (size_t i = 0; i < PENDING_CAPACITY; i++) {
		if (table[i].used && now_us - table[i].t0_us >= APP_TRANSACTION_EXPIRY_US) {
			history_add(&expired, &table[i]);
			table[i].used = false;
			stats.timeouts++;
			// Local terminal outcome: no valid response before t0 + expiry.
			trace_transaction(TRACE_TRANSACTION_TIMEOUT, table[i].request_seq);
		}
	}
}

bool pending_add(uint64_t request_seq, uint64_t t0_us, uint64_t now_us,
		 const struct control_binding *binding)
{
	bool added = false;

	k_mutex_lock(&lock, K_FOREVER);
	expire_locked(now_us);
	for (size_t i = 0; i < PENDING_CAPACITY; i++) {
		if (!table[i].used) {
			table[i] = (struct entry){ .request_seq = request_seq, .t0_us = t0_us,
						   .binding = *binding, .used = true };
			added = true;
			break;
		}
	}
	if (!added) {
		stats.overloaded++;
	}
	k_mutex_unlock(&lock);
	return added;
}

enum pending_result pending_take(uint64_t request_seq, uint64_t now_us,
				 const struct control_binding *current, uint64_t *t0_us)
{
	enum pending_result result = PENDING_UNKNOWN;
	const struct entry *old;

	k_mutex_lock(&lock, K_FOREVER);
	expire_locked(now_us);
	for (size_t i = 0; i < PENDING_CAPACITY; i++) {
		if (table[i].used && table[i].request_seq == request_seq) {
			if (table[i].binding.association_version != current->association_version ||
			    table[i].binding.calibration_id != current->calibration_id) {
				result = PENDING_RETIRED;
				break;
			}
			*t0_us = table[i].t0_us;
			history_add(&completed, &table[i]);
			table[i].used = false;
			result = PENDING_MATCHED;
			break;
		}
	}
	if (result == PENDING_UNKNOWN) {
		// History entries are classified by transaction only: a duplicate or
		// late response never actuates, whatever its binding.
		if (history_find(&completed, request_seq) != NULL) {
			result = PENDING_DUPLICATE;
		} else if ((old = history_find(&expired, request_seq)) != NULL) {
			*t0_us = old->t0_us;
			result = PENDING_LATE;
		}
	}
	k_mutex_unlock(&lock);
	return result;
}

void pending_retire_late(uint64_t request_seq)
{
	k_mutex_lock(&lock, K_FOREVER);
	for (size_t i = 0; i < HISTORY_SIZE; i++) {
		struct entry *e = &completed.e[i];

		if (e->used && e->request_seq == request_seq) {
			history_add(&expired, e);
			e->used = false;
			stats.timeouts++;
			trace_transaction(TRACE_TRANSACTION_TIMEOUT, request_seq);
			break;
		}
	}
	k_mutex_unlock(&lock);
}

void pending_expire(uint64_t now_us)
{
	k_mutex_lock(&lock, K_FOREVER);
	expire_locked(now_us);
	k_mutex_unlock(&lock);
}

void pending_remove(uint64_t request_seq)
{
	k_mutex_lock(&lock, K_FOREVER);
	for (size_t i = 0; i < PENDING_CAPACITY; i++) {
		if (table[i].used && table[i].request_seq == request_seq) {
			table[i].used = false;
		}
	}
	k_mutex_unlock(&lock);
}

void pending_get_stats(struct pending_stats *out)
{
	k_mutex_lock(&lock, K_FOREVER);
	*out = stats;
	k_mutex_unlock(&lock);
}
