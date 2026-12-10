// SPDX-License-Identifier: MIT
//
// Passive buzzer driven with a 50 % square wave from the ESP32-S3 LEDC PWM.
// A passive buzzer needs the tone frequency from the driver; a constant level
// gives no sound. The tone is stopped by a delayed work item, so the caller
// (the feedback output thread) never blocks for the tone duration.

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/logging/log.h>

#include "buzzer.h"

LOG_MODULE_REGISTER(buzzer, LOG_LEVEL_INF);

#define BUZZER_NODE DT_ALIAS(buzzer0)

#if DT_NODE_EXISTS(BUZZER_NODE)

static const struct pwm_dt_spec buzzer = PWM_DT_SPEC_GET(BUZZER_NODE);
static K_MUTEX_DEFINE(buzzer_lock);
static bool buzzer_ready;
// Incremented per tone; a stop scheduled for an older tone does nothing.
static uint32_t tone_generation;
static uint32_t stop_generation;

static void stop_tone(struct k_work *work)
{
	ARG_UNUSED(work);

	k_mutex_lock(&buzzer_lock, K_FOREVER);
	if (stop_generation == tone_generation) {
		// Pulse 0: the LEDC driver stops the channel with the output low.
		(void)pwm_set_pulse_dt(&buzzer, 0);
	}
	k_mutex_unlock(&buzzer_lock);
}

static K_WORK_DELAYABLE_DEFINE(stop_work, stop_tone);

bool buzzer_init(void)
{
	if (!pwm_is_ready_dt(&buzzer)) {
		LOG_ERR("Buzzer PWM %s is not ready", buzzer.dev->name);
		return false;
	}
	(void)pwm_set_pulse_dt(&buzzer, 0);
	buzzer_ready = true;
	LOG_INF("Buzzer on %s channel %u (hit %u Hz, miss %u Hz)", buzzer.dev->name,
		buzzer.channel, BUZZER_HIT_HZ, BUZZER_MISS_HZ);
	return true;
}

int buzzer_start(uint32_t frequency_hz, uint32_t duration_ms)
{
	if (!buzzer_ready || frequency_hz == 0U) {
		return -ENODEV;
	}

	uint32_t period_ns = (uint32_t)(NSEC_PER_SEC / frequency_hz);

	k_mutex_lock(&buzzer_lock, K_FOREVER);
	tone_generation++;
	stop_generation = tone_generation;
	int rc = pwm_set_dt(&buzzer, period_ns, period_ns / 2U);

	k_mutex_unlock(&buzzer_lock);
	if (rc != 0) {
		LOG_ERR("Buzzer start failed (%d)", rc);
		return rc;
	}
	k_work_reschedule(&stop_work, K_MSEC(duration_ms));
	return 0;
}

#else // no buzzer0 alias in the devicetree

bool buzzer_init(void)
{
	return false;
}

int buzzer_start(uint32_t frequency_hz, uint32_t duration_ms)
{
	ARG_UNUSED(frequency_hz);
	ARG_UNUSED(duration_ms);
	return -ENODEV;
}

#endif
