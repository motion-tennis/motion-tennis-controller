// SPDX-License-Identifier: MIT
//
// zero_blink: evaluation firmware for the Waveshare ESP32-S3-Zero.
// main() sets the status LED and starts Wi-Fi and the physics control
// connection (control.c). IMU acquisition (imu.c), UDP sending (udp_sender.c),
// feedback handling (feedback.c) and the control connection run in their own
// threads. Sampling runs between the run_start and run_stop control commands.

#include <zephyr/kernel.h>

#include "control.h"
#include "led.h"
#include "wifi.h"
#include "tp.h"

// Dim white at boot: firmware running, outputs off, not connected yet.
#define BOOT_LED_LEVEL 0x08

static K_WORK_DELAYABLE_DEFINE(toggle_work, toggle_work_handler);

static void button_pressed(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	printk("zero_blink running on %s\n", CONFIG_BOARD_TARGET);

	if (led_init()) {
		led_set(BOOT_LED_LEVEL, BOOT_LED_LEVEL, BOOT_LED_LEVEL);
	}
	tp_init();
	wifi_start();
	control_start();
	return 0;
}
