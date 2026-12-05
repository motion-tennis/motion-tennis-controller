// SPDX-License-Identifier: MIT

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>

#include "app_time.h"
#include "health.h"
#include "wifi.h"

LOG_MODULE_REGISTER(health, LOG_LEVEL_INF);

#define HEALTH_REFRESH_US 1000000

#if DT_NODE_HAS_STATUS(DT_NODELABEL(coretemp), okay)
static const struct device *const temp_dev = DEVICE_DT_GET(DT_NODELABEL(coretemp));
#else
static const struct device *const temp_dev;
#endif

static struct health_reading cached;
static uint64_t last_refresh_us;
static bool refreshed_once;

static void read_temperature(struct health_reading *r)
{
	struct sensor_value v;

	r->temperature_valid = false;
	if (temp_dev == NULL || !device_is_ready(temp_dev)) {
		return;
	}
	if (sensor_sample_fetch(temp_dev) != 0 ||
	    sensor_channel_get(temp_dev, SENSOR_CHAN_DIE_TEMP, &v) != 0) {
		return;
	}
	// val2 is in millionths; keep 0.01 degree resolution.
	r->cpu_temperature_centi_c = v.val1 * 100 + v.val2 / 10000;
	r->temperature_valid = true;
}

static void read_rssi(struct health_reading *r)
{
	struct net_if *iface = net_if_get_default();
	struct wifi_iface_status status = { 0 };

	r->wifi_valid = false;
	if (iface == NULL || !wifi_is_ready()) {
		return;
	}
	if (net_mgmt(NET_REQUEST_WIFI_IFACE_STATUS, iface, &status, sizeof(status)) != 0) {
		return;
	}
	if (status.state < WIFI_STATE_ASSOCIATED) {
		return;
	}
	r->wifi_rssi_dbm = status.rssi;
	r->wifi_valid = true;
}

void health_get(struct health_reading *out)
{
	uint64_t now = app_now_us();

	if (!refreshed_once || now - last_refresh_us >= HEALTH_REFRESH_US) {
		refreshed_once = true;
		last_refresh_us = now;
		// No fuel gauge yet (E12): explicitly "not measured", never 0 mV.
		cached.battery_valid = false;
		read_temperature(&cached);
		read_rssi(&cached);
	}
	*out = cached;
}
