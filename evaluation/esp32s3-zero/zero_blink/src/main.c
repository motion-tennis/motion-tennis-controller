// SPDX-License-Identifier: MIT
//
// zero_blink: evaluation firmware for the Waveshare ESP32-S3-Zero.
// main() sets the status LED, enables the BOOT button (pause/resume sampling)
// and starts Wi-Fi. IMU acquisition (imu.c), UDP
// sending (udp_sender.c) and feedback handling (feedback.c) run in their own
// threads.

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>

#include "imu.h"
#include "led.h"
#include "wifi.h"
#include "tp.h"

// Dim white at boot: firmware running, no feedback cue received yet.
#define BOOT_LED_LEVEL 0x08
#define BUTTON_DEBOUNCE_MS 200

// BOOT button (GPIO0, alias sw0): pauses and resumes sampling.
static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static struct gpio_callback button_cb;

static void toggle_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	imu_toggle_sampling();
}

static K_WORK_DELAYABLE_DEFINE(toggle_work, toggle_work_handler);

static void button_pressed(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	// Debounce: only the last edge within the window toggles.
	k_work_reschedule(&toggle_work, K_MSEC(BUTTON_DEBOUNCE_MS));
}

static void button_init(void)
{
	if (!gpio_is_ready_dt(&button) || gpio_pin_configure_dt(&button, GPIO_INPUT) != 0 ||
	    gpio_pin_interrupt_configure_dt(&button, GPIO_INT_EDGE_TO_ACTIVE) != 0) {
		printk("BOOT button not available\n");
		return;
	}
	gpio_init_callback(&button_cb, button_pressed, BIT(button.pin));
	gpio_add_callback(button.port, &button_cb);
}

int main(void)
{
	printk("zero_blink running on %s\n", CONFIG_BOARD_TARGET);

	if (led_init()) {
		led_set(BOOT_LED_LEVEL, BOOT_LED_LEVEL, BOOT_LED_LEVEL);
	}
	button_init();
	tp_init();
	wifi_start();
	return 0;
}
