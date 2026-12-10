// SPDX-License-Identifier: MIT
//
// Passive buzzer on a PWM channel (devicetree alias buzzer0), an evaluation
// stand-in for the vibration motor. Without the alias all calls do nothing.

#ifndef BUZZER_H_
#define BUZZER_H_

#include <stdbool.h>
#include <stdint.h>

// Tone frequencies per cue kind.
#define BUZZER_HIT_HZ  2700U
#define BUZZER_MISS_HZ 1200U

// Initialises the buzzer and keeps it silent. Returns false if no buzzer is
// configured or the PWM device is not ready.
bool buzzer_init(void);

// Starts a tone of frequency_hz for duration_ms; a running tone is replaced.
// Returns 0 or a negative errno (-ENODEV without a buzzer).
int buzzer_start(uint32_t frequency_hz, uint32_t duration_ms);

#endif // BUZZER_H_
