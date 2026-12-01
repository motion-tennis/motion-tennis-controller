// SPDX-License-Identifier: MIT
//
// Onboard WS2812 RGB LED of the ESP32-S3-Zero (GPIO21, SPI2 / led_strip).

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/led_strip.h>
#include <zephyr/logging/log.h>

#include "led.h"

LOG_MODULE_REGISTER(led, LOG_LEVEL_INF);

#define STRIP_NODE       DT_ALIAS(led_strip)
#define STRIP_NUM_PIXELS DT_PROP(STRIP_NODE, chain_length)

static const struct device *const strip = DEVICE_DT_GET(STRIP_NODE);
static K_MUTEX_DEFINE(led_lock);

bool led_init(void)
{
	if (!device_is_ready(strip)) {
		LOG_ERR("LED strip %s is not ready", strip->name);
		return false;
	}
	return true;
}

int led_set(uint8_t r, uint8_t g, uint8_t b)
{
	struct led_rgb pixels[STRIP_NUM_PIXELS];

	for (size_t i = 0; i < STRIP_NUM_PIXELS; i++) {
		pixels[i] = (struct led_rgb){ .r = r, .g = g, .b = b };
	}
	k_mutex_lock(&led_lock, K_FOREVER);
	int rc = led_strip_update_rgb(strip, pixels, STRIP_NUM_PIXELS);
	k_mutex_unlock(&led_lock);
	return rc;
}
