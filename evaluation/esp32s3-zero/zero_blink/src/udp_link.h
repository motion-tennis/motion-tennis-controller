// SPDX-License-Identifier: MIT
//
// The single UDP socket of the controller, bound to APP_LOCAL_UDP_PORT. The
// sender thread creates it; the feedback receiver uses the same socket, so the
// receiver of controller_input can reply to the datagram's source endpoint.

#ifndef UDP_LINK_H_
#define UDP_LINK_H_

#include <zephyr/kernel.h>

// Waits until the socket exists. Returns the socket or a negative errno.
int udp_link_socket(k_timeout_t timeout);

#endif // UDP_LINK_H_
