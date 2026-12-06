// SPDX-License-Identifier: MIT
//
// Application settings for the controller test firmware.
// Wi-Fi credentials are kept separately in wifi_credentials.h (not committed).

#ifndef APP_CONFIG_H_
#define APP_CONFIG_H_

// Provisioned numeric node ID of this controller (Envelope.sender_id and
// Transaction.controller_id). Must be nonzero and unique per controller.
#define APP_CONTROLLER_ID 1

// Identifier of this controller's local monotonic clock (Envelope.clock_id and
// ControllerInput.capture.clock_id). Placeholder until the clock-mapping contract
// assigns IDs.
#define APP_CLOCK_ID 1

// Receiver of controller_input messages (the Raspberry Pi), see docs/protocol.md.
// For tests this can be any PC on the same network running a UDP listener.
#define APP_RECEIVER_IPV4 "192.168.1.100"
#define APP_RECEIVER_PORT 41000

// Physics control connection on the Pi (spec/reference-profile.json, control_tcp_pi).
// The controller connects to the same host as APP_RECEIVER_IPV4.
#define APP_CONTROL_PORT 41040

// Connection health (reference profile timing_us): heartbeat interval and expiry
// without any received control frame.
#define APP_HEARTBEAT_INTERVAL_MS  250
#define APP_CONNECTION_EXPIRY_MS   1000
// A started control frame must be complete within this time (docs/protocol.md).
#define APP_CONTROL_ASSEMBLY_MS    1000
// Wait before a new connection attempt after a failure or link loss.
#define APP_CONTROL_RETRY_MS       1000

// The local UDP port for controller_input/feedback_result is chosen by the network
// stack at boot and announced in Hello.receive_udp_port. The schema and profile
// hashes for Hello are computed from proto/ by CMakeLists.txt.

// Trace collector (debug-units), reference port 41030. By default the same PC
// that receives controller_input.
#define APP_TRACE_COLLECTOR_IPV4 APP_RECEIVER_IPV4
#define APP_TRACE_COLLECTOR_PORT 41030

// Local transaction expiry after t0 (spec/reference-profile.json, controller_expiry).
#define APP_TRANSACTION_EXPIRY_US 50000

// GPIO timing test points for the logic analyzer (src/tp.h): 1 on, 0 off.
#define APP_TEST_POINTS 1

#endif // APP_CONFIG_H_
