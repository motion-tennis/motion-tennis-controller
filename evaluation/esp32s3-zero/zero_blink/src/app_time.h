// SPDX-License-Identifier: MIT
//
// Single local monotonic clock for every controller timestamp (t0, capture, tr,
// t1, sent_time_us and trace records). All local differences such as tr - t0
// must use this one clock (documentation docs/timing.md).
//
// On the ESP32-S3 the 64-bit system timer gives microsecond resolution; the
// Zephyr uptime would only resolve 100 us (CONFIG_SYS_CLOCK_TICKS_PER_SEC=10000).

#ifndef APP_TIME_H_
#define APP_TIME_H_

#include <stdint.h>
#include <esp_timer.h>

static inline uint64_t app_now_us(void)
{
	return (uint64_t)esp_timer_get_time();
}

#endif // APP_TIME_H_
