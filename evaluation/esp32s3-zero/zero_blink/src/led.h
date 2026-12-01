// SPDX-License-Identifier: MIT

#ifndef LED_H_
#define LED_H_

#include <stdbool.h>
#include <stdint.h>

// Initialises the onboard WS2812 LED. Returns false if the LED is not available.
bool led_init(void);

// Sets the LED colour; thread-safe. Returns 0 or a negative errno.
int led_set(uint8_t r, uint8_t g, uint8_t b);

#endif // LED_H_
