// SPDX-License-Identifier: MIT
//
// Test double for the ESP-IDF timer header included by src/app_time.h.
// The value is controlled by the tests (src/fakes.c).

#ifndef ESP_TIMER_H_
#define ESP_TIMER_H_

#include <stdint.h>

int64_t esp_timer_get_time(void);

#endif // ESP_TIMER_H_
