// SPDX-License-Identifier: MIT
//
// GPIO timing test points, see tp.h.

#include "tp.h"

#if APP_TEST_POINTS
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(tp, LOG_LEVEL_INF);

// All test points are on GPIO bank 0 of the ESP32-S3 (GPIO0-31).
static const struct device *const gpio0 = DEVICE_DT_GET(DT_NODELABEL(gpio0));
static const gpio_pin_t tp_pins[TP_COUNT] = { 7, 8, 9, 10, 11, 12 };
static bool ready;

int tp_init(void)
{
	if (!device_is_ready(gpio0)) {
		LOG_ERR("gpio0 not ready, test points disabled");
		return -ENODEV;
	}
	for (int i = 0; i < TP_COUNT; i++) {
		int rc = gpio_pin_configure(gpio0, tp_pins[i], GPIO_OUTPUT_INACTIVE);

		if (rc != 0) {
			LOG_ERR("GPIO%u configure failed (%d)", tp_pins[i], rc);
			return rc;
		}
	}
	ready = true;
	LOG_INF("Test points: GPIO7 encode, GPIO8 sendto, GPIO9 tr, GPIO10 t1, GPIO11 match, GPIO12 out");
	return 0;
}

void tp_set(enum tp_id id, bool high)
{
	if (ready) {
		gpio_pin_set_raw(gpio0, tp_pins[id], high ? 1 : 0);
	}
}

void tp_pulse(enum tp_id id)
{
	if (ready) {
		gpio_pin_set_raw(gpio0, tp_pins[id], 1);
		gpio_pin_set_raw(gpio0, tp_pins[id], 0);
	}
}
#endif
