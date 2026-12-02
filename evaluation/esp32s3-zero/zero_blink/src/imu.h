// SPDX-License-Identifier: MIT

#ifndef IMU_H_
#define IMU_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>

// One regular IMU sampling boundary (one controller_input transaction).
struct imu_sample {
	uint64_t sample_id;     // Starts at 1, increments per sampling boundary
	uint64_t t0_us;         // Sampling boundary on the local monotonic clock
	uint64_t capture_us;    // Time the sensor data was read
	float accel_m_s2[3];    // Specific force including gravity
	float gyro_rad_s[3];    // Angular velocity
	bool saturated;         // Any axis at or near the configured full scale
	bool simulated;         // Generated data instead of the MPU-6050
};

// Upper bound of one encoded controller_input (currently 133 bytes).
#define IMU_PACKET_MAX_BYTES 256

// One sample, already encoded by the IMU thread (M3 stage "read and encode"),
// waiting for the hand-over to the network stack.
struct imu_packet {
	struct imu_sample sample;
	uint64_t message_seq;             // Envelope.message_seq used for buf
	uint16_t len;                     // Encoded length in bytes
	uint8_t buf[IMU_PACKET_MAX_BYTES]; // Envelope { controller_input }
};

// Filled by the IMU thread, consumed by the UDP sender thread.
extern struct k_msgq imu_msgq;

// M3 stage "read and encode" (t0 to end of encoding) measured on the node:
// count, maximum and number above the 0.50 ms budget since boot.
#define IMU_READ_ENCODE_BUDGET_US 500
struct imu_stage_stats {
	uint32_t count;
	uint32_t over_budget;
	uint32_t max_us;
};
void imu_get_stage_stats(struct imu_stage_stats *stats);

// Number of samples that could not be queued because the queue was full.
uint32_t imu_overloaded_count(void);

// Pauses or resumes sampling (evaluation stand-in for the run_stop/run_start
// control commands). While paused no transaction is started, so open
// transactions can finish before a trace is evaluated.
void imu_toggle_sampling(void);

#endif // IMU_H_
