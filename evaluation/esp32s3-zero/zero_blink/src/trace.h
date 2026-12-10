// SPDX-License-Identifier: MIT
//
// Trace recorder: compact records in a bounded ring, exported asynchronously as
// motion.trace.v1.TraceBatch datagrams (documentation spec/trace.proto, ADR 0013).
// Recording never blocks: when the ring is full the record is lost and counted,
// then reported with a LOG_DROP event.

#ifndef TRACE_H_
#define TRACE_H_

#include <stdbool.h>
#include <stdint.h>

// Event types and reasons: numeric values of motion.trace.v1.EventType / Reason.
enum trace_type {
	TRACE_TRANSACTION_START = 1,
	TRACE_APPLICATION_RESPONSE = 2,
	TRACE_TRANSACTION_TIMEOUT = 3,
	TRACE_INPUT_DROPPED = 4,
	TRACE_ELECTRICAL_FEEDBACK = 5,
	TRACE_FEEDBACK_SUPPRESSED = 6,
	TRACE_RESPONSE_DISCARDED = 7,
	TRACE_FAULT_OUTPUT = 8,
	TRACE_LOG_DROP = 9,
	TRACE_PACKET_SEND = 20,
	TRACE_LINK_UP = 50,
	TRACE_LINK_DOWN = 51,
};

enum trace_reason {
	TRACE_REASON_NONE = 0,
	TRACE_SAMPLE_QUEUE_FULL = 1,
	TRACE_PENDING_FULL = 2,
	TRACE_NO_NETWORK = 3,
	TRACE_SEND_FAILED = 4,
	TRACE_ENCODE_FAILED = 5,
	TRACE_SENSOR_READ_FAILED = 6,
	TRACE_MISSED_BOUNDARY = 7,
	TRACE_LATE = 20,
	TRACE_DUPLICATE = 21,
	TRACE_UNKNOWN_TRANSACTION = 22,
	TRACE_MALFORMED = 23,
	TRACE_WRONG_SESSION = 24,
	TRACE_INCONSISTENT = 25,
	TRACE_CUE_EXPIRED = 40,
	TRACE_CUE_QUEUE_FULL = 41,
	TRACE_CUE_REPLACED = 42,
	TRACE_CUE_DUPLICATE = 43,
	TRACE_DISCONNECT = 61, // control link lost (trace.proto DISCONNECT)
};

enum trace_output { TRACE_OUTPUT_NONE = 0, TRACE_OUTPUT_LED = 1, TRACE_OUTPUT_MOTOR = 2 };

// Body field number of controller_input in motion.v03.Envelope.
#define TRACE_MESSAGE_TYPE_CONTROLLER_INPUT 20

// One compact record (32 bytes). Which optional values apply depends on the type.
struct trace_record {
	uint64_t mono_us;      // event time on the local monotonic clock
	uint64_t request_seq;  // 0 = no transaction; otherwise own controller session
	uint64_t value;        // sample_id, cue_id, message_seq or LOG_DROP count
	uint8_t type;          // enum trace_type
	uint8_t reason;        // enum trace_reason
	uint8_t output;        // enum trace_output
	uint8_t outcome;       // motion.v03.Outcome
	uint8_t cue_kind;      // reserved for diagnostics, not exported
	uint8_t pad[3];
};

struct trace_stats {
	// Transaction balance, counted when recorded (independent of ring loss):
	// started = responses + timeouts + dropped_inputs + still open.
	uint64_t started;
	uint64_t responses;
	uint64_t timeouts;
	uint64_t dropped_inputs;
	// Ring and export.
	uint64_t recorded;    // records accepted into the ring (= next event_seq)
	uint64_t dropped;     // records lost because the ring was full
	uint64_t exported;    // records sent to the collector
	uint64_t batches;     // datagrams sent
	uint32_t send_errors; // failed datagram sends (records are kept and retried)
	uint32_t used;        // records currently in the ring
};

// Records one event. Safe from any thread; never blocks.
//
// Within one source, trace-v1 requires mono_us to be non-decreasing in event_seq
// order. The time is therefore fixed under the ring lock: mono_us = 0 means
// "now"; an earlier time (for example a receipt time taken before decoding) is
// raised to the last recorded time if another thread recorded in between.
// Returns the recorded time.
uint64_t trace_record(struct trace_record *rec);

// Returns the time a record with this mono_us would get if it were recorded now
// (raised to the last recorded time), without recording anything. Used to take
// decisions such as the transaction expiry on the same time that is recorded.
uint64_t trace_order_time(uint64_t mono_us);

// Records an application_response only if its recorded time is before
// t0_us + expiry_us. The time is fixed and checked under the ring lock, so no
// other record can raise it past the expiry afterwards. Returns false (nothing
// recorded) if the response is at or after the expiry; *tr_us is the time.
bool trace_record_response(struct trace_record *rec, uint64_t t0_us, uint64_t expiry_us,
			   uint64_t *tr_us);

// Convenience wrappers; all record the current time unless a time is given.
void trace_transaction(enum trace_type type, uint64_t request_seq);
// Returns the recorded start time, used as the transaction's t0.
uint64_t trace_start(uint64_t request_seq, uint64_t sample_id);
// Same with an earlier boundary time (e.g. stamped in the data-ready ISR);
// raised to the last recorded time like any other record, 0 means now.
uint64_t trace_start_at(uint64_t request_seq, uint64_t sample_id, uint64_t mono_us);
void trace_drop(uint64_t request_seq, enum trace_reason reason);

void trace_get_stats(struct trace_stats *stats);

#endif // TRACE_H_
