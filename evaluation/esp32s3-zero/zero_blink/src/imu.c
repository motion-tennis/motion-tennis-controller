// SPDX-License-Identifier: MIT
//
// IMU acquisition thread: reads the MPU-6050 (or generates test data) at a fixed
// rate and queues one sample per sampling boundary for the UDP sender.
//
// Sampling boundary (TODO E03): with the real sensor and an int-gpios entry in
// the devicetree, every rising edge of the MPU-6050 data-ready interrupt is one
// boundary and t0 is stamped first thing in the GPIO ISR. Without INT (or with
// simulated data) a local k_timer gives the boundaries as before.

#include <errno.h>
#include <math.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>

#include "app_time.h"
#include "control.h"
#include "motion_codec.h"
#include "imu.h"
#include "tp.h"
#include "trace.h"

LOG_MODULE_REGISTER(imu, LOG_LEVEL_INF);

// Sampling rate. The specification (spec/reference-profile.json, controller_hz)
// requires 200 Hz; 10 Hz is used for readable console tests.
#define IMU_SAMPLE_RATE_HZ 200

// 1: send generated data (no MPU-6050 needed), 0: read the real sensor.
#define IMU_USE_SIMULATED_DATA 0

// Full-scale ranges as configured by the driver from accel-fs / gyro-fs in the
// devicetree (an extra overlay may narrow them, e.g. for the saturation test).
#define IMU_NODE                  DT_ALIAS(imu0)
#define IMU_ACCEL_FS_G            DT_PROP(IMU_NODE, accel_fs)
#define IMU_GYRO_FS_DPS           DT_PROP(IMU_NODE, gyro_fs)
#define IMU_ACCEL_FULL_SCALE_M_S2 (IMU_ACCEL_FS_G * 9.80665f)
#define IMU_GYRO_FULL_SCALE_RAD_S (IMU_GYRO_FS_DPS * 3.14159265f / 180.0f)
#define IMU_SATURATION_FRACTION   0.98f

// Digital low-pass filter (register CONFIG, DLPF_CFG 1..6 gives a 1 kHz base
// rate). 2: about 94 Hz accel / 98 Hz gyro bandwidth, below the 100 Hz Nyquist
// limit of 200 Hz sampling, at about 3 ms filter delay (MPU-6050 register map).
#define IMU_DLPF_CFG 2

// Sensor read: 1 = own 14-byte burst read converted in float, 0 = Zephyr
// sensor API (sensor_sample_fetch / sensor_value). Can be overridden with
// -DEXTRA_CFLAGS=-DIMU_DIRECT_BURST=0 for comparison runs.
#ifndef IMU_DIRECT_BURST
#define IMU_DIRECT_BURST 1
#endif

// Stage profile (wake-up, I2C, conversion, encoding) logged every N samples
// of a run; 0 disables it. Logging runs in the IMU thread, so keep N large.
#define IMU_PROFILE_SAMPLES 1000

// Boundary source: 1 = data-ready interrupt on the INT pin, 0 = local timer.
#if !IMU_USE_SIMULATED_DATA && DT_NODE_HAS_PROP(IMU_NODE, int_gpios)
#define IMU_USE_DATA_READY 1
#else
#define IMU_USE_DATA_READY 0
#endif

// Without a data-ready edge for this long the INT line is reported as silent.
#define IMU_EDGE_TIMEOUT_MS 50
// An edge interval above 1.5 periods means edges were not seen by the ISR.
#define IMU_PERIOD_US (USEC_PER_SEC / IMU_SAMPLE_RATE_HZ)

// Pending capacity from the specification (16 entries = 80 ms at 200 Hz).
#define IMU_QUEUE_LENGTH 16

// Includes the nanopb encoding (the Envelope itself is static in motion_codec.c).
#define IMU_THREAD_STACK_SIZE 4096
// Highest application priority: regular sampling must not wait for the
// feedback (3, 4), sender (6) or trace export (10) threads.
#define IMU_THREAD_PRIORITY   2

K_MSGQ_DEFINE(imu_msgq, sizeof(struct imu_packet), IMU_QUEUE_LENGTH, 8);

// Encoded sample under construction; only the IMU thread uses it.
static struct imu_packet pkt;

static struct imu_stage_stats stage;
static struct k_spinlock stage_lock;

void imu_get_stage_stats(struct imu_stage_stats *out)
{
	k_spinlock_key_t key = k_spin_lock(&stage_lock);

	*out = stage;
	k_spin_unlock(&stage_lock, key);
}
static atomic_t overloaded;

// Durations of the last read, for the stage profile (IMU thread only; stay 0
// with simulated data).
static uint32_t last_i2c_us;
static uint32_t last_convert_us;

// Stage profile: sums and maxima of wake-up (t0 -> thread), I2C transfer,
// conversion and encoding over IMU_PROFILE_SAMPLES samples.
struct stage_profile {
	uint32_t n;
	uint64_t sum[4];
	uint32_t max[4];
};

static void profile_add(struct stage_profile *p, const uint32_t us[4])
{
	p->n++;
	for (int i = 0; i < 4; i++) {
		p->sum[i] += us[i];
		p->max[i] = MAX(p->max[i], us[i]);
	}
	if (IMU_PROFILE_SAMPLES > 0 && p->n >= IMU_PROFILE_SAMPLES) {
		LOG_INF("Profile %u samples (avg/max us): wake %llu/%u, i2c %llu/%u, "
			"convert %llu/%u, encode %llu/%u (%s)", p->n,
			p->sum[0] / p->n, p->max[0], p->sum[1] / p->n, p->max[1],
			p->sum[2] / p->n, p->max[2], p->sum[3] / p->n, p->max[3],
			IMU_DIRECT_BURST ? "direct burst" : "sensor API");
		*p = (struct stage_profile){ 0 };
	}
}

uint32_t imu_overloaded_count(void)
{
	return (uint32_t)atomic_get(&overloaded);
}

static bool is_saturated(const struct imu_sample *s)
{
	for (int i = 0; i < 3; i++) {
		if (fabsf(s->accel_m_s2[i]) >= IMU_SATURATION_FRACTION * IMU_ACCEL_FULL_SCALE_M_S2 ||
		    fabsf(s->gyro_rad_s[i]) >= IMU_SATURATION_FRACTION * IMU_GYRO_FULL_SCALE_RAD_S) {
			return true;
		}
	}
	return false;
}

#if IMU_USE_SIMULATED_DATA

// Generated data: device at rest with gravity on Z, plus a slow sinusoidal
// "swing" on X and a rotation around Z, so changing values are visible.
static int read_sample(struct imu_sample *s)
{
	float t = (float)s->t0_us / 1e6f;
	float swing = sinf(2.0f * 3.14159265f * 0.5f * t); // 0.5 Hz

	s->accel_m_s2[0] = 5.0f * swing;
	s->accel_m_s2[1] = 0.0f;
	s->accel_m_s2[2] = 9.80665f;
	s->gyro_rad_s[0] = 0.0f;
	s->gyro_rad_s[1] = 0.0f;
	s->gyro_rad_s[2] = 2.0f * swing;
	s->capture_us = app_now_us();
	s->simulated = true;
	return 0;
}

static bool imu_init(void)
{
	LOG_INF("Using simulated IMU data");
	return true;
}

#else // IMU_USE_SIMULATED_DATA

static const struct device *const imu = DEVICE_DT_GET(IMU_NODE);
static const struct i2c_dt_spec imu_i2c = I2C_DT_SPEC_GET(IMU_NODE);

// MPU-6050 registers (register map rev. 4.2).
#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_INT_PIN_CFG  0x37
#define REG_INT_ENABLE   0x38
#define REG_WHO_AM_I     0x75
#define FS_SEL_MASK      0x18
#define DLPF_CFG_MASK    0x07

#define REG_DATA_START   0x3B // ACCEL_XOUT_H; 14 bytes up to GYRO_ZOUT_L

static int read_sample(struct imu_sample *s)
{
	s->capture_us = app_now_us();
#if IMU_DIRECT_BURST
	// One burst over accel, temperature and gyro, converted in float (the
	// ESP32-S3 has a single-precision FPU only; sensor_value and double are
	// software arithmetic).
	uint8_t buf[14];
	int rc = i2c_burst_read_dt(&imu_i2c, REG_DATA_START, buf, sizeof(buf));
	uint64_t t_i2c = app_now_us();

	if (rc != 0) {
		return rc;
	}
	static const float accel_lsb = IMU_ACCEL_FULL_SCALE_M_S2 / 32768.0f;
	static const float gyro_lsb = IMU_GYRO_FULL_SCALE_RAD_S / 32768.0f;

	for (int i = 0; i < 3; i++) {
		int16_t a = (int16_t)((buf[2 * i] << 8) | buf[2 * i + 1]);
		int16_t g = (int16_t)((buf[8 + 2 * i] << 8) | buf[8 + 2 * i + 1]);

		s->accel_m_s2[i] = a * accel_lsb;
		s->gyro_rad_s[i] = g * gyro_lsb;
	}
#else
	struct sensor_value accel[3];
	struct sensor_value gyro[3];
	int rc = sensor_sample_fetch(imu);
	uint64_t t_i2c = app_now_us();

	if (rc != 0) {
		return rc;
	}
	sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, accel);
	sensor_channel_get(imu, SENSOR_CHAN_GYRO_XYZ, gyro);
	for (int i = 0; i < 3; i++) {
		s->accel_m_s2[i] = (float)sensor_value_to_double(&accel[i]);
		s->gyro_rad_s[i] = (float)sensor_value_to_double(&gyro[i]);
	}
#endif
	last_i2c_us = (uint32_t)(t_i2c - s->capture_us);
	last_convert_us = (uint32_t)(app_now_us() - t_i2c);
	s->simulated = false;
	return 0;
}

// Index of value in 1, 2, 4, 8 times base (the FS_SEL / AFS_SEL encoding).
static uint8_t fs_index(uint32_t value, uint32_t base)
{
	uint8_t i = 0;

	while (i < 3 && (base << i) != value) {
		i++;
	}
	return i;
}

// Sets the DLPF (the driver leaves it at its reset value) and reads back every
// register that defines the sample stream. A mismatch stops the acquisition:
// a stream with an unknown filter, rate or range must not be sent.
static bool imu_configure(void)
{
	uint8_t who, div, cfg, gyro_cfg, accel_cfg;

	if (i2c_reg_update_byte_dt(&imu_i2c, REG_CONFIG, DLPF_CFG_MASK, IMU_DLPF_CFG) != 0 ||
	    i2c_reg_read_byte_dt(&imu_i2c, REG_WHO_AM_I, &who) != 0 ||
	    i2c_reg_read_byte_dt(&imu_i2c, REG_SMPLRT_DIV, &div) != 0 ||
	    i2c_reg_read_byte_dt(&imu_i2c, REG_CONFIG, &cfg) != 0 ||
	    i2c_reg_read_byte_dt(&imu_i2c, REG_GYRO_CONFIG, &gyro_cfg) != 0 ||
	    i2c_reg_read_byte_dt(&imu_i2c, REG_ACCEL_CONFIG, &accel_cfg) != 0) {
		LOG_ERR("IMU register access failed");
		return false;
	}

	uint8_t dlpf = cfg & DLPF_CFG_MASK;
	uint32_t base_hz = (dlpf >= 1 && dlpf <= 6) ? 1000 : 8000;
	uint32_t rate_hz = base_hz / (1 + div);
	uint8_t gyro_sel = (gyro_cfg & FS_SEL_MASK) >> 3;
	uint8_t accel_sel = (accel_cfg & FS_SEL_MASK) >> 3;

	LOG_INF("IMU readback: WHO_AM_I=0x%02x SMPLRT_DIV=%u CONFIG=0x%02x (DLPF_CFG=%u) "
		"GYRO_CONFIG=0x%02x (+-%u dps) ACCEL_CONFIG=0x%02x (+-%u g) -> sensor rate %u Hz",
		who, div, cfg, dlpf, gyro_cfg, 250U << gyro_sel, accel_cfg, 2U << accel_sel,
		rate_hz);

	bool ok = true;

	if (dlpf != IMU_DLPF_CFG || div != DT_PROP(IMU_NODE, smplrt_div)) {
		LOG_ERR("IMU filter/divider readback differs: DLPF_CFG %u (want %u), "
			"SMPLRT_DIV %u (want %u)", dlpf, IMU_DLPF_CFG, div,
			DT_PROP(IMU_NODE, smplrt_div));
		ok = false;
	}
	if (rate_hz != IMU_SAMPLE_RATE_HZ) {
		LOG_ERR("IMU sensor rate %u Hz differs from the sampling rate %u Hz", rate_hz,
			IMU_SAMPLE_RATE_HZ);
		ok = false;
	}
	if (gyro_sel != fs_index(IMU_GYRO_FS_DPS, 250) ||
	    accel_sel != fs_index(IMU_ACCEL_FS_G, 2)) {
		LOG_ERR("IMU range readback differs from the devicetree (+-%u dps, +-%u g)",
			IMU_GYRO_FS_DPS, IMU_ACCEL_FS_G);
		ok = false;
	}
	if (who != 0x68) {
		// Compatibles and clones (e.g. 0x72) are driven with the MPU-6050
		// register map. On MPU-6500-family chips the accelerometer filter is
		// ACCEL_CONFIG2 (0x1D), which is not configured here.
		LOG_WRN("WHO_AM_I 0x%02x is not 0x68 (MPU-6050): register map assumed, "
			"accelerometer filter unverified", who);
	}
	return ok;
}

#if IMU_USE_DATA_READY

// INT_PIN_CFG 0x00: active high, push-pull, 50 us pulse per new sample (not
// latched, so a missed edge never leaves the line stuck). INT_ENABLE bit 0:
// DATA_RDY_EN, set once all sensor registers hold the new sample.
#define INT_PIN_CFG_VALUE   0x00
#define INT_ENABLE_DATA_RDY 0x01

static const struct gpio_dt_spec imu_int = GPIO_DT_SPEC_GET(IMU_NODE, int_gpios);
static struct gpio_callback imu_int_cb;
static K_SEM_DEFINE(edge_sem, 0, K_SEM_MAX_LIMIT);
static struct k_spinlock edge_lock;
static uint32_t edge_count; // edges seen by the ISR since boot
static uint64_t edge_t0_us; // time of the newest edge

static void imu_int_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	// t0 first: the sampling boundary on the local clock.
	uint64_t now = app_now_us();
	k_spinlock_key_t key = k_spin_lock(&edge_lock);

	edge_count++;
	edge_t0_us = now;
	k_spin_unlock(&edge_lock, key);
	k_sem_give(&edge_sem);
}

static bool imu_int_init(void)
{
	uint8_t pin_cfg, enable;

	if (!gpio_is_ready_dt(&imu_int) || gpio_pin_configure_dt(&imu_int, GPIO_INPUT) != 0 ||
	    gpio_pin_interrupt_configure_dt(&imu_int, GPIO_INT_EDGE_TO_ACTIVE) != 0) {
		LOG_ERR("INT GPIO %s pin %u not usable", imu_int.port->name, imu_int.pin);
		return false;
	}
	gpio_init_callback(&imu_int_cb, imu_int_isr, BIT(imu_int.pin));
	if (gpio_add_callback_dt(&imu_int, &imu_int_cb) != 0) {
		LOG_ERR("INT callback registration failed");
		return false;
	}
	if (i2c_reg_write_byte_dt(&imu_i2c, REG_INT_PIN_CFG, INT_PIN_CFG_VALUE) != 0 ||
	    i2c_reg_write_byte_dt(&imu_i2c, REG_INT_ENABLE, INT_ENABLE_DATA_RDY) != 0 ||
	    i2c_reg_read_byte_dt(&imu_i2c, REG_INT_PIN_CFG, &pin_cfg) != 0 ||
	    i2c_reg_read_byte_dt(&imu_i2c, REG_INT_ENABLE, &enable) != 0) {
		LOG_ERR("IMU interrupt register access failed");
		return false;
	}
	LOG_INF("IMU INT readback: INT_PIN_CFG=0x%02x INT_ENABLE=0x%02x -> data-ready edges on "
		"%s pin %u", pin_cfg, enable, imu_int.port->name, imu_int.pin);
	if (pin_cfg != INT_PIN_CFG_VALUE || enable != INT_ENABLE_DATA_RDY) {
		LOG_ERR("IMU interrupt readback differs (want 0x%02x/0x%02x)", INT_PIN_CFG_VALUE,
			INT_ENABLE_DATA_RDY);
		return false;
	}
	return true;
}

#endif // IMU_USE_DATA_READY

static bool imu_init(void)
{
	if (!device_is_ready(imu)) {
		LOG_ERR("%s not ready, check wiring and I2C address", imu->name);
		return false;
	}
	if (!imu_configure()) {
		LOG_ERR("IMU configuration not verified, acquisition stopped");
		return false;
	}
#if IMU_USE_DATA_READY
	if (!imu_int_init()) {
		LOG_ERR("IMU data-ready interrupt not set up, acquisition stopped");
		return false;
	}
#endif
	LOG_INF("Using %s", imu->name);
	return true;
}

#endif // IMU_USE_SIMULATED_DATA

#if IMU_USE_DATA_READY

// Waits for the next data-ready edge. *boundaries is the number of edges since
// the previous call (more than 1: the thread fell behind and missed them; 0: a
// surplus semaphore count, nothing new) and *t0_us the ISR time of the newest.
// Returns -EAGAIN if no edge arrived within IMU_EDGE_TIMEOUT_MS.
static int wait_boundary(uint32_t *boundaries, uint64_t *t0_us)
{
	static uint32_t edges_taken;

	if (k_sem_take(&edge_sem, K_MSEC(IMU_EDGE_TIMEOUT_MS)) != 0) {
		return -EAGAIN;
	}
	k_spinlock_key_t key = k_spin_lock(&edge_lock);

	*boundaries = edge_count - edges_taken;
	edges_taken = edge_count;
	*t0_us = edge_t0_us;
	k_spin_unlock(&edge_lock, key);
	return 0;
}

static void start_boundaries(void)
{
	LOG_INF("Sampling boundary: MPU-6050 data-ready INT (%d Hz), "
		"transactions only during a run", IMU_SAMPLE_RATE_HZ);
}

#else // timer boundaries

K_TIMER_DEFINE(imu_timer, NULL, NULL);

// Blocks until the next timer boundary; *boundaries > 1 means boundaries were
// missed. t0 is stamped by the trace when the transaction starts.
static int wait_boundary(uint32_t *boundaries, uint64_t *t0_us)
{
	*boundaries = k_timer_status_sync(&imu_timer);
	*t0_us = 0;
	return 0;
}

static void start_boundaries(void)
{
	LOG_INF("Sampling clock %d Hz (k_timer), transactions only during a run",
		IMU_SAMPLE_RATE_HZ);
	k_timer_start(&imu_timer, K_USEC(IMU_PERIOD_US), K_USEC(IMU_PERIOD_US));
}

#endif // IMU_USE_DATA_READY

static void imu_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	uint64_t sample_id = 0;
	uint32_t missed = 0;
	uint32_t errors = 0;
	uint32_t silent = 0;       // edge timeouts during a run
	uint32_t edge_gaps = 0;    // edges the ISR never saw (interval > 1.5 periods)
	uint64_t last_edge_us = 0;
	struct stage_profile profile = { 0 };

	if (!imu_init()) {
		return;
	}

	// Measurement transactions start only during a run (run_start in Ready,
	// docs/controller.md). Boundaries arrive from boot; boundaries outside a
	// run start no transaction and are not missed boundaries.
	start_boundaries();

	while (true) {
		uint32_t expired;
		uint64_t edge_us;
		struct imu_sample s = { 0 };
		struct control_binding binding;

		if (wait_boundary(&expired, &edge_us) != 0) {
			// Only reported during a run; between runs the sensor keeps running.
			if (control_sample_context(&binding, s.run_id)) {
				silent++;
				if (silent % 20 == 1) { // at most once per second
					LOG_WRN("No data-ready edge for %d ms (total %u), check the "
						"INT line", IMU_EDGE_TIMEOUT_MS, silent);
				}
			}
			last_edge_us = 0;
			continue;
		}
		if (expired == 0) {
			continue; // surplus semaphore count, the edge was already taken
		}
		if (edge_us != 0) {
			// Edges lost before the ISR (e.g. interrupts blocked for a whole
			// period) are counted only; no transaction is invented for them.
			if (last_edge_us != 0 && edge_us - last_edge_us > 3 * IMU_PERIOD_US / 2) {
				int64_t periods = (int64_t)((edge_us - last_edge_us + IMU_PERIOD_US / 2) /
							    IMU_PERIOD_US);
				int64_t lost = periods - (int64_t)expired;

				if (lost > 0) {
					edge_gaps += (uint32_t)lost;
					LOG_WRN("Data-ready interval %llu us: %lld edge(s) not seen (total %u)",
						edge_us - last_edge_us, lost, edge_gaps);
				}
			}
			last_edge_us = edge_us;
		}

		if (!control_sample_context(&binding, s.run_id)) {
			continue; // no active run: boundaries are not generated, not missed
		}
		s.association_version = binding.association_version;
		s.calibration_id = binding.calibration_id;

		// Missed boundaries still get their own transaction (no gaps in
		// request_seq). They are recorded when detected and dropped at once.
		for (uint32_t k = 1; k < expired; k++) {
			uint64_t id = ++sample_id;

			trace_start(id, id);
			trace_drop(id, TRACE_MISSED_BOUNDARY);
			missed++;
		}
		if (expired > 1) {
			LOG_WRN("Missed %u sampling boundaries (total %u)", expired - 1, missed);
		}

		// t0 is the recorded start time of the transaction: the ISR time of
		// the data-ready edge, or now for timer boundaries.
		s.sample_id = ++sample_id;
		s.t0_us = trace_start_at(s.sample_id, s.sample_id, edge_us);
		tp_set(TP_ENCODE, true);

		int rc = read_sample(&s);

		if (rc != 0) {
			errors++;
			tp_set(TP_ENCODE, false);
			trace_drop(s.sample_id, TRACE_SENSOR_READ_FAILED);
			LOG_WRN("Sample %llu: read failed (%d), errors=%u", s.sample_id, rc, errors);
			continue;
		}
		s.saturated = is_saturated(&s);

		// Encode here, in the highest-priority thread, so that the M3 stage
		// "read and encode" (budget 0.50 ms) does not include waiting for the
		// lower-priority sender thread.
		size_t len = 0;
		uint64_t encode_start_us = app_now_us();

		pkt.sample = s;
		rc = motion_encode_controller_input(&s, pkt.buf, sizeof(pkt.buf), &len,
						    &pkt.message_seq);
		tp_set(TP_ENCODE, false); // end of the read and encode window

		uint64_t encode_end_us = app_now_us();
		uint32_t re_us = (uint32_t)(encode_end_us - s.t0_us);
		// Wake-up: t0 (ISR) until the read starts, including trace_start.
		const uint32_t parts[4] = {
			(uint32_t)(s.capture_us - s.t0_us), last_i2c_us, last_convert_us,
			(uint32_t)(encode_end_us - encode_start_us),
		};

		profile_add(&profile, parts);
		k_spinlock_key_t key = k_spin_lock(&stage_lock);

		stage.count++;
		stage.max_us = MAX(stage.max_us, re_us);
		if (re_us > IMU_READ_ENCODE_BUDGET_US) {
			stage.over_budget++;
		}
		k_spin_unlock(&stage_lock, key);
		if (rc != 0) {
			trace_drop(s.sample_id, TRACE_ENCODE_FAILED);
			LOG_ERR("Sample %llu: encode failed (%d)", s.sample_id, rc);
			continue;
		}
		pkt.len = (uint16_t)len;

		// Never block the sampling thread; a full queue ends the transaction.
		if (k_msgq_put(&imu_msgq, &pkt, K_NO_WAIT) != 0) {
			atomic_inc(&overloaded);
			trace_drop(s.sample_id, TRACE_SAMPLE_QUEUE_FULL);
		}
	}
}

K_THREAD_DEFINE(imu_tid, IMU_THREAD_STACK_SIZE, imu_thread, NULL, NULL, NULL,
		IMU_THREAD_PRIORITY, 0, 0);
