// SPDX-License-Identifier: MIT
//
// Diagnostic health readings for the control heartbeat: CPU temperature from
// the ESP32-S3 internal sensor and Wi-Fi RSSI. The battery stays "not
// measured" until the fuel gauge exists (E12). Readings are diagnostic only.

#ifndef HEALTH_H_
#define HEALTH_H_

#include <stdbool.h>
#include <stdint.h>

struct health_reading {
	bool battery_valid;
	uint32_t battery_millivolts;
	uint32_t battery_soc_percent;
	bool temperature_valid;
	int32_t cpu_temperature_centi_c; // 0.01 degree Celsius
	bool wifi_valid;
	int32_t wifi_rssi_dbm;
};

// Returns the latest readings. Sensors are queried at most once per second;
// in between the cached values are returned. Called by the control thread only.
void health_get(struct health_reading *out);

#endif // HEALTH_H_
