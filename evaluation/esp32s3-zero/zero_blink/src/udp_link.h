// SPDX-License-Identifier: MIT
//
// The single UDP socket of the controller. It is bound to a port chosen by the
// network stack, which hello announces as Hello.receive_udp_port. The sender
// thread creates it; the feedback receiver uses the same socket, so the
// receiver of controller_input can reply to the datagram's source endpoint.

#ifndef UDP_LINK_H_
#define UDP_LINK_H_

#include <zephyr/kernel.h>

// Waits until the socket exists. Returns the socket or a negative errno.
int udp_link_socket(k_timeout_t timeout);

// Local port of that socket (valid once udp_link_socket() returned a socket).
uint16_t udp_link_local_port(void);

#endif // UDP_LINK_H_
