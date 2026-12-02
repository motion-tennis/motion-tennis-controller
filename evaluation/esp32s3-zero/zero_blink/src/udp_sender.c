// SPDX-License-Identifier: MIT
//
// UDP sender thread: takes queued IMU samples, encodes each one as
// motion.v03.Envelope { controller_input } and sends it once to the receiver.
// Input UDP is not retransmitted (docs/controller.md).

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>

#include "app_time.h"
#include "app_config.h"
#include "feedback.h"
#include "imu.h"
#include "motion_codec.h"
#include "pending.h"
#include "tp.h"
#include "trace.h"
#include "udp_link.h"
#include "wifi.h"

LOG_MODULE_REGISTER(udp_sender, LOG_LEVEL_INF);

// Print one status line per N samples (1 at 10 Hz; e.g. 20 at 200 Hz).
#define SENDER_PRINT_DIVIDER 20

#define SENDER_THREAD_STACK_SIZE 4096
#define SENDER_THREAD_PRIORITY   6

static int link_sock = -ENOTCONN;
static K_SEM_DEFINE(link_ready, 0, 1);

int udp_link_socket(k_timeout_t timeout)
{
	if (k_sem_take(&link_ready, timeout) != 0) {
		return -EAGAIN;
	}
	k_sem_give(&link_ready); // keep it available for further callers
	return link_sock;
}

static int open_socket(struct sockaddr_in *dst)
{
	dst->sin_family = AF_INET;
	dst->sin_port = htons(APP_RECEIVER_PORT);
	if (zsock_inet_pton(AF_INET, APP_RECEIVER_IPV4, &dst->sin_addr) != 1) {
		LOG_ERR("Invalid receiver address %s", APP_RECEIVER_IPV4);
		return -EINVAL;
	}

	int sock = zsock_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

	if (sock < 0) {
		LOG_ERR("socket() failed (%d)", errno);
		return -errno;
	}

	// Fixed local port: controller_input leaves from it, feedback_result arrives on it.
	struct sockaddr_in local = {
		.sin_family = AF_INET,
		.sin_port = htons(APP_LOCAL_UDP_PORT),
		.sin_addr.s_addr = htonl(INADDR_ANY),
	};

	if (zsock_bind(sock, (struct sockaddr *)&local, sizeof(local)) < 0) {
		LOG_ERR("bind(%d) failed (%d)", APP_LOCAL_UDP_PORT, errno);
		zsock_close(sock);
		return -errno;
	}
	return sock;
}

static void sender_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	struct sockaddr_in dst;
	static struct imu_packet pkt; // static: keeps the 256-byte buffer off the stack
	int sock;

	sock = open_socket(&dst);
	if (sock < 0) {
		return;
	}
	link_sock = sock;
	k_sem_give(&link_ready);
	LOG_INF("Sending controller_input to %s:%d", APP_RECEIVER_IPV4, APP_RECEIVER_PORT);

	while (true) {
		k_msgq_get(&imu_msgq, &pkt, K_FOREVER);

		const struct imu_sample s = pkt.sample;
		size_t len = pkt.len;
		uint64_t message_seq = pkt.message_seq;

		uint64_t send_start_us = 0;
		ssize_t sent = 0;

		// Encoded by the IMU thread. Every transaction ends here as
		// input_dropped, or stays open as pending.

		if (!wifi_is_ready()) {
			// Encoded but no network: not buffered for later.
			trace_drop(s.sample_id, TRACE_NO_NETWORK);
			continue;
		}
		if (!pending_add(s.sample_id, s.t0_us, app_now_us())) {
			// Pending table full: the attempt is rejected as overloaded.
			trace_drop(s.sample_id, TRACE_PENDING_FULL);
			continue;
		}

		// Hand-over to the network stack starts here: end of the M3 stage
		// "read and encode". The sendto() duration belongs to the transmit
		// stage and is visible on test point GPIO8.
		send_start_us = app_now_us();
		tp_set(TP_SEND, true);
		sent = zsock_sendto(sock, pkt.buf, len, ZSOCK_MSG_DONTWAIT,
				    (struct sockaddr *)&dst, sizeof(dst));
		tp_set(TP_SEND, false);

		if (sent < 0) {
			pending_remove(s.sample_id);
			trace_drop(s.sample_id, TRACE_SEND_FAILED);
			LOG_WRN("Sample %llu: sendto failed (%d)", s.sample_id, errno);
		} else {
			struct trace_record send = {
				.type = TRACE_PACKET_SEND,
				.request_seq = s.sample_id,
				.value = message_seq,
				.mono_us = send_start_us, // raised if needed to keep order
			};

			trace_record(&send);
		}

		if ((s.sample_id % SENDER_PRINT_DIVIDER) == 0) {
			struct feedback_stats fb;
			struct trace_stats tr;
			struct imu_stage_stats re;

			imu_get_stage_stats(&re);
			feedback_get_stats(&fb);
			trace_get_stats(&tr);
			// tx: transaction balance (start = resp + timeout + drop + open).
			printk("#%llu %s %u B | a %6.2f %6.2f %6.2f | g %5.2f %5.2f %5.2f%s | "
			       "rtt=%.1f ms | tx start=%llu resp=%llu timeout=%llu drop=%llu open=%llu | "
			       "disc late=%u dup=%u unk=%u inv=%u | trace ring=%u lost=%llu batches=%llu | "
			       "read+encode max=%u us over=%u/%u\n",
			       s.sample_id, s.simulated ? "SIM" : "IMU", (unsigned int)len,
			       (double)s.accel_m_s2[0], (double)s.accel_m_s2[1],
			       (double)s.accel_m_s2[2], (double)s.gyro_rad_s[0],
			       (double)s.gyro_rad_s[1], (double)s.gyro_rad_s[2],
			       s.saturated ? " SAT" : "", (double)fb.last_rtt_us / 1000.0,
			       tr.started, tr.responses, tr.timeouts, tr.dropped_inputs,
			       tr.started - tr.responses - tr.timeouts - tr.dropped_inputs, fb.late,
			       fb.duplicate, fb.unknown, fb.invalid, tr.used, tr.dropped, tr.batches,
			       re.max_us, re.over_budget, re.count);
		}

	}
}

K_THREAD_DEFINE(sender_tid, SENDER_THREAD_STACK_SIZE, sender_thread, NULL, NULL, NULL,
		SENDER_THREAD_PRIORITY, 0, 0);
