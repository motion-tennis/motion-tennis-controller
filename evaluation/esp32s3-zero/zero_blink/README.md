# zero_blink

Zephyr test firmware for the **Waveshare ESP32-S3-Zero** in the Motion Tennis controller
evaluation. It is used to try out individual building blocks of the controller before they move
into the controller firmware.

**Status:** test and evaluation code. It builds for `esp32s3_zero/esp32s3/procpu` with Zephyr
v4.4.0. Encoding, feedback decoding and the pending-transaction logic were checked on a host; the
return path was tested end to end against a simulated controller. The trace exporter (`src/trace.c`)
was compiled on a host, sent through the collector and accepted by the unchanged debug-units
auditor. Wi-Fi, UDP delivery, the LED feedback, trace export and the real MPU-6050 have not yet been
verified on the device.

Everyday commands (Pi simulation, recording, replay, console, unit tests) are collected in
[QUICKSTART.md](QUICKSTART.md).

## What the firmware does

| Function | Source | Details |
| --- | --- | --- |
| Status / feedback LED | `src/main.c`, `src/control.c`, `src/led.c` | The onboard WS2812 RGB LED (GPIO21) is dim white after boot, then shows the node state (see [Control plane](#control-plane-tcp-41040)) and the last received cue (see [Return path](#return-path-feedback_result)) |
| IMU acquisition | `src/imu.c` | A thread with the highest application priority reads one sample per sampling boundary from an MPU-6050 over I²C, or generates test data; transactions start only during a run (`run_start` … `run_stop`). With the real sensor and `int-gpios` in the devicetree each rising edge of the MPU-6050 data-ready interrupt is one sampling boundary and `t0` is stamped in the GPIO ISR (TODO E03); otherwise (simulated data, no INT) a 200 Hz `k_timer` gives the boundaries |
| Protobuf encoding | `src/imu.c`, `src/motion_codec.c` | The IMU thread encodes every sample right after reading it into one `motion.v03.Envelope { controller_input }` (`proto/motion.proto`), nanopb, 133 bytes, and queues the finished datagram, so the M3 stage "read and encode" does not wait for the sender thread |
| UDP sending | `src/udp_sender.c` | A second thread takes the encoded datagrams, registers each as a pending transaction with its association/calibration and sends it once from a local port chosen at boot (announced in `hello`) to the receiver (UDP port 41000) |
| Return path | `src/feedback.c`, `src/pending.c` | Receives `feedback_result` on that port, validates it against the control association, matches it to the pending transaction (16 entries, 50 ms expiry) and shows eligible cues on the LED |
| Buzzer (optional) | `src/buzzer.c`, `overlays/buzzer_gpio38.overlay`, `overlays/buzzer.conf` | Evaluation stand-in for the vibration motor: a passive buzzer on GPIO38 (LEDC PWM) plays 2.7 kHz for HIT and 1.2 kHz for MISS cues for the cue duration (at most 50 ms); without the overlay nothing changes. A piezo buzzer can be driven directly, a magnetic one needs a transistor and a flyback diode |
| Transaction accounting and trace export | `src/trace.c` | Records every transaction's start and exactly one terminal outcome plus send, cue, discard and link events in a 1,024-record ring; a low-priority thread exports them as `motion.trace.v1.TraceBatch` to UDP 41030 |
| Control plane | `src/control.c`, `src/control_codec.c`, `src/health.c` | TCP connection to the Pi physics control port 41040: `hello`/`hello_result`, Pi-initiated clock exchange, association installation, `pause`/`resume`/`run_start`/`run_stop`, heartbeat every 250 ms with node state, CPU temperature and Wi-Fi RSSI, link expiry after 1 s |
| Wi-Fi station | `src/wifi.c` | WPA2-PSK, IPv4 via DHCP, power save disabled, automatic reconnect after 5 s |

```text
INT ISR ──> IMU thread + nanopb ──> queue (16) ──> sender thread ────────> UDP :port → :41000 ──> receiver
            (MPU-6050 or simulated)            │             Envelope{controller_input}          │
                                               └─> pending table (16, 50 ms expiry)              │
                                                         ▲                                       │
LED <── output thread <── cue queue (2) <── feedback RX thread <── UDP :port <── feedback_result ┘

control thread <══ TCP 41040 (hello, clock exchange, association, commands, heartbeat) ══> Pi physics

all threads ──> trace ring (1,024) ──> export thread (every 10 ms) ──> TraceBatch ──> UDP :41030 ──> trace_collector.py
```

The console (USB, `/dev/ttyACM0`) shows Wi-Fi status and one line per sample:

```text
<inf> wifi: Connecting to "my-network"...
<inf> wifi: Connected, waiting for DHCP
<inf> wifi: IPv4 address: 192.168.1.57
#12 SIM 133 B | a   2.94   0.00   9.81 | g  1.18  0.00  0.00 | rtt=4.2 ms | tx start=12 resp=11 timeout=0 drop=0 open=1 | disc late=0 dup=0 unk=0 inv=0 rej=0 ret=0 | trace ring=3 lost=0 batches=40
CUE HIT id=1 req=12 intensity=0.70 duration=30 ms | tr-t0=4.3 ms t1-t0=4.6 ms
```

| Field | Meaning |
| --- | --- |
| `#12` | sample ID (also `request_seq`), starts at 1 after every boot |
| `SIM` / `IMU` | generated data or MPU-6050 |
| `133 B` | size of the encoded message |
| `a`, `g` | acceleration in m/s² (including gravity), angular rate in rad/s |
| `SAT` | shown if any axis is at ≥ 98 % of the full scale |
| `rtt` | `tr - t0` of the last matched `feedback_result` |
| `tx start resp timeout drop open` | transaction balance: every started transaction ends as exactly one response, local timeout or input drop; `open` are still pending (start = resp + timeout + drop + open) |
| `disc late dup unk inv rej ret` | discarded responses: after the expiry / repeated / without a matching transaction / invalid (undecodable, wrong session or controller, inconsistent `committed`) / rejected by the association checks (sender endpoint or session, game session, writer epoch, event identity, node not Ready) / sent under a retired association |
| `trace ring lost batches` | records waiting in the trace ring / records lost because the ring was full / trace datagrams sent |
| `read+encode max over` | M3 stage "read and encode" measured in the IMU thread (`t0` to end of encoding): maximum in µs and number of samples above the 0.50 ms budget / all samples since boot. A separate `<inf> imu: Profile …` line every 1,000 samples splits it into `wake` (`t0` in the ISR to the read), `i2c`, `convert` and `encode` (TODO E05) |
| `CUE …` line | a cue was shown: kind, cue ID, transaction, requested intensity and duration, `tr - t0` and `t1 - t0` |

### Message content

`proto/motion.proto` and `proto/motion.options` are copies of `documentation/spec/motion.proto` and
`documentation/scripts/contract/motion.options` (contract `motion.v03`, proposed, with the
`Heartbeat` message of ADR 0015); `proto/reference-profile.json` is a copy of
`documentation/spec/reference-profile.json`, used only for `Hello.profile_sha256`;
`proto/trace.proto` and `proto/trace.options` are copies of `documentation/spec/trace.proto` and
`spec/trace.options` (trace wire version 1.0, proposed). nanopb generates the C code during the
build. Keep the copies identical to the documentation repository.

| Field | Value |
| --- | --- |
| `major` / `minor` | 0 / 3 |
| `sender_id`, `transaction.controller_id` | `APP_CONTROLLER_ID` |
| `sender_session_id`, `transaction.session_id` | 16 random bytes, new at every boot |
| `message_seq` | 1, 2, 3, … per session |
| `sent_time_us` | local monotonic time at encoding |
| `clock_id`, `capture.clock_id` | `APP_CLOCK_ID` |
| `run_id` | from the `run_start` command (envelope `run_id`); 16 zero bytes before the first run |
| `transaction.request_seq`, `sample_id` | sample counter from 1 |
| `t0_us` | sampling boundary (timer wake-up), local monotonic µs |
| `capture` | read time, `DRIVER_FRAME`, uncertainty 5000 µs, `timing_valid = true` |
| `specific_force_m_s2`, `angular_velocity_rad_s` | sensor values in SI units |
| `sensor_saturated` | any axis ≥ 98 % of the full scale |
| `association_version`, `calibration_id` | installed association at the sampling boundary (nonzero; no sample is sent without one) |
| `original_sensor_ticks`, `battery_millivolts` | 0 (not available yet) |

## Return path (`feedback_result`)

The protocol answers **every** `controller_input` with exactly one `motion.v03.Envelope { feedback_result }`
(`documentation/docs/protocol.md`, `documentation/docs/controller.md`). Only a cue with
`electrical_eligible = true` actuates; ordinary samples are answered as `MISS` with `CUE_NONE`.

| Step | Behaviour |
| --- | --- |
| Receive | One UDP socket, bound to a port chosen by the network stack and announced as `Hello.receive_udp_port`, sends `controller_input` and receives `feedback_result`, so a receiver can reply to the datagram's source endpoint. The candidate `tr` is taken when the datagram is complete |
| Validate | Version 0.3, body `feedback_result`, own controller ID and boot session, `committed = true` exactly for `HIT`/`MISS`. Non-canonical encodings are counted; this re-encoding check runs only after the response was handled and its cue handed to the output thread, so it does not delay actuation |
| Association (E17) | Source IP = control peer and source port = 41000; envelope `sender_id`/`sender_session_id` = physics session from `hello_result`; `game_session_id` and `writer_epoch` = `hello_result`; committed results need `event_index` 0..7 and a durable event key `(game, epoch, batch, event_index)` not applied before (last 16); failed outcomes must not carry `batch_id`, `event_index`, `state_version` or `simulation_tick`; the node must be Ready. Rejections are traced as `response_discarded` (`wrong_session`, `inconsistent` or `duplicate`) and never actuate |
| Match | The transaction must be open in the pending table (16 entries). Its stored association/calibration must equal the installed one; otherwise the response is discarded (`ret`) and the transaction ends as a local timeout. At or after `t0` + 50 ms it is retired as a local timeout. The response time stamp and the expiry check are done together under the trace lock (`trace_record_response()`); a response that would be recorded at or after the expiry becomes a local timeout plus a `late` discard; later responses are counted as `late`, repeated ones as `dup`, and neither actuates |
| Cue queue | Two entries; a hit cue replaces a queued miss when full; a repeated cue ID never actuates twice; a cue that cannot start before its transaction expires is suppressed. Every suppression is logged |
| Output | **Evaluation:** the LED colour changes and stays until the next cue. Brightness follows the requested intensity; the duration (capped at 50 ms) is printed but not used for the LED |

| Cue | LED | Later with the vibration motor |
| --- | --- | --- |
| `CUE_HIT`, eligible | green | intensity 0.7, 30 ms |
| `CUE_MISS`, eligible | blue | intensity 0.25, 15 ms |
| `CUE_FAULT` (failure outcome, not eligible) | red | motor off |
| `CUE_NONE` or not eligible | unchanged | nothing |

`t1` is taken after the LED update has been written. For the motor, `t1` must be the measured
drive onset, not the command.

## Control plane (TCP 41040)

`src/control.c` implements the node state machine of `documentation/docs/controller.md` over the
physics control connection (same `motion.v03.Envelope`, four-byte big-endian length framing):

| State | Entered by | LED |
| --- | --- | --- |
| Connecting | Wi-Fi up; TCP connect and `hello` (role `controller`, schema/profile SHA-256, `receive_udp_port`) | yellow |
| Pairing | `hello_result` accepted: physics sender session, game session and writer epoch are stored | cyan |
| Ready | `resume` with an installed association | white |
| Suspended | `pause` | orange |
| Fault | `hello` rejected; stays until a reset | red |

| Message | Controller behaviour |
| --- | --- |
| `clock_exchange` (`response = false`) | Answered at once with the same `exchange_id` and `source_send_us`, `receiver_receive_us` = complete request frame, `receiver_send_us` = immediately before encoding. The ESP32 clock is never changed |
| `association` | Installed only in Pairing or Suspended, for this controller and boot session, `request_seq = 0`, nonzero version and calibration, version above the installed one. Before the acknowledgement, pending transactions of the old binding become ineligible (they end as local timeouts) and queued cues are cancelled. A retry with the same `command_id` and content gets the same answer without installing again |
| `control_command` | `pause`, `resume`, `run_start` (Ready, nonzero envelope `run_id`), `run_stop`; others are rejected as unsupported. Every command gets a result with the same `command_id`; a retry gets the cached result |
| `heartbeat` | Sent every 250 ms: `heartbeat_seq`, node state, association version, CPU temperature (internal sensor), Wi-Fi RSSI, skipped control frames; battery invalid until E12. A heartbeat the TCP buffer cannot take is skipped and counted, never queued |
| any frame | Refreshes liveness. No frame for 1 s, a zero/oversized length (> 4,400 bytes), an incomplete frame after 1 s, a malformed or non-canonical frame, a UDP body or another sender session close the connection |

On link loss the run stops, the association and peer are dropped, queued cues are cancelled
(`disconnect`) and the controller reconnects after 1 s; a new `hello`, clock setup and association
are required. The console shows `NODE <old> -> <new>`, `RUN started` / `RUN stopped` and every
command result.

`CMakeLists.txt` computes `Hello.schema_sha256` and `Hello.profile_sha256` from `proto/motion.proto`
and `proto/reference-profile.json` and stops the build if either file has CRLF line endings
(`.gitattributes` keeps them LF).

### Control stub (`tools/control_stub.py`)

Plays the Pi physics side for one controller on a PC: TCP 41040 and UDP 41000. It checks `hello`
against its own copy of the contract files, installs association v1, sends `resume` and
`run_start`, a heartbeat every 250 ms and a clock exchange every second (prints `A B C D`, offset and
delay), answers every Nth sample with a committed `HIT`/`MISS` and stops the run after `--duration`.

```powershell
python <path>\zero_blink\tools\control_stub.py --duration 10
python <path>\zero_blink\tools\control_stub.py --repair-at 3 --e17-negative
```

| Option | Effect |
| --- | --- |
| `--duration S` | run length (default 10 s) |
| `--feedback-every N` | answer every Nth sample (default 20) |
| `--repair-at S` | pause, install association v2, resume; then answer the last v1 sample (must count as `ret`, never actuate) |
| `--e17-negative` | once, send four `feedback_result` with wrong writer epoch, wrong game session, a repeated event identity and a commit identity on a failed outcome (all must count as `rej`) |
| `--control-port`, `--udp-port`, `--bind`, `--proto-dir` | endpoints and contract files |

### Silent peer (`tools/silent_peer.py`)

Checks the 1 s control-link expiry: it accepts `hello`, installs association v1, sends `resume` and
`run_start`, then after `--silent-after` seconds (default 2) stops sending anything while keeping the
connection open. It reports the time from its last frame to the controller closing the connection
and `PASS` if that is within 1.0–1.15 s, and counts the controller heartbeats received while silent.
The controller must then stop the run and reconnect.

```powershell
python <path>\zero_blink\tools\silent_peer.py
```

Both tools use the same Python environment as `udp_receiver.py`. They are happy-path tools, not the
fault-injecting stub of E18. `udp_receiver.py` alone no longer starts a run, and its placeholder
game identities are rejected by the association checks.

## Transaction accounting and trace export

Requirements F-06 and N-04: every started transaction ends with a correlated result or a counted
local failure, and losses are reported instead of hidden. The firmware records the events of the
trace-v1 contract (`debug-units/docs/trace-format.md`) and exports them in the proposed live wire
encoding (`documentation/spec/trace.proto`, ADR 0013).

| Where | Start | Terminal outcome (exactly one) | Further events |
| --- | --- | --- | --- |
| IMU thread | `transaction_start` (its time is `t0`) | `input_dropped`: `missed_boundary` (missed timer period, gets its own `request_seq`), `sensor_read_failed`, `sample_queue_full` | |
| Sender thread | | `input_dropped`: `encode_failed`, `no_network`, `pending_full`, `send_failed` | `packet_send` with `message_seq` |
| Pending table | | `transaction_timeout` at `t0` + 50 ms | |
| Feedback receiver | | `application_response` with `outcome` and `electrical_output` (`led` for an eligible cue, otherwise null) | `response_discarded`: `late`, `duplicate`, `unknown_transaction`, `malformed`, `wrong_session`, `inconsistent` |
| Cue output | | | `electrical_feedback` (`t1`) or `feedback_suppressed`: `cue_expired`, `cue_queue_full`, `cue_replaced`, `cue_duplicate` |
| Wi-Fi | | | `link_up`, `link_down` |

All timestamps (`t0`, capture, `tr`, `t1`, `sent_time_us`, trace records) come from one clock,
`app_now_us()` in `src/app_time.h`: the ESP32-S3 64-bit system timer with 1 µs resolution. The
Zephyr uptime would only resolve 100 µs.

Thread priorities (lower number = more important): IMU 2, cue output 3, feedback receiver 4,
sender 6, trace export 10. Sampling has the highest priority so that responses and cues do not delay
the sampling boundaries.

### Timing test points (logic analyzer)

With `APP_TEST_POINTS 1` (`src/app_config.h`) four GPIOs mark the node's stage boundaries
(`src/tp.c`). They only toggle pins and do not change sampling, sending or feedback.

| GPIO | Signal | Measures |
| --- | --- | --- |
| 7 | high at `t0`, low after encoding | read and encode stage (budget 0.50 ms) |
| 8 | high while `zsock_sendto()` runs | hand-over to the network stack (transmit stage) |
| 9 | short pulse at candidate `tr` (complete datagram) | start of validate and activate |
| 10 | short pulse after the cue output was written (`t1`) | end of validate and activate (budget 1.50 ms); for the motor compare with the actual drive signal |
| 11 | short pulse when a cue response is decoded, matched, recorded and handed to the output thread | splits validate and activate |
| 12 | short pulse when the output thread starts the cue output | splits validate and activate |

`packet_send` in the trace now carries the time just **before** `zsock_sendto()` (start of the
hand-over), so `packet_send - transaction_start` is the read and encode stage; the `sendto()`
duration is only visible on GPIO8. Connect the analyzer ground to the board GND.

Recording never blocks: records go into a 1,024-entry ring (32 bytes each); if it is full the
record is lost, counted and later reported as a `log_drop` event in the controller's own sequence.
`event_seq` is assigned on entry and the time is fixed under the ring lock, so times never decrease
in sequence order (a trace-v1 requirement): a time taken earlier, for example the receipt time of a
response, is raised to the last recorded time if another thread recorded in between. A low-priority
thread exports the oldest records every 10 ms (reference value) as one `TraceBatch` of at most
1,200 bytes and removes them only after a successful send; without Wi-Fi they wait in the ring.

Transactions start only between the `run_start` and `run_stop` control commands. After
`run_stop`, wait about one second (open transactions end within 50 ms and the ring is exported
every 10 ms), then stop the collector, and the trace contains no transaction without a terminal
outcome. Trace batches keep an empty `run_id`, so the collector assigns the run: the ring numbers
events per boot session, while trace-v1 numbers them per run, so a `run_id` appearing mid-session
would break the sequence (run-scoped export belongs to TODO E20). `controller_input` carries the
`run_id` from `run_start`.

### Trace collector (`tools/trace_collector.py`)

Receives `TraceBatch` datagrams on UDP 41030, validates them (size, version, canonical encoding,
identity lengths, run), converts every event into one trace-v1 JSONL record and writes the run
header. Rejected datagrams, batch and event sequence gaps and the `log_drop` cross-check are written
to `<output>.collector.json`; records are never filled in or renumbered.

```powershell
python <path>\zero_blink\tools\trace_collector.py --check <path>\debug-units
```

| Option | Effect |
| --- | --- |
| `--port N` | UDP port (default 41030) |
| `--out FILE` | output JSONL (default `tools/traces/run-<timestamp>.jsonl`, ignored by git) |
| `--run-id ID` | run ID (default `run-<timestamp>`) |
| `--synthetic` | mark the run as generated/replayed evidence |
| `--check DIR` | run `DIR/scripts/check_trace.py` on the output when stopping |

Procedure: start the collector and `control_stub.py` on the PC whose address is
`APP_TRACE_COLLECTOR_IPV4`, **then** reset the controller (RESET button); the stub starts the run and
stops it after `--duration`; wait about one second, then stop the collector with Ctrl+C. Hold the
controller in reset while starting both tools: the stub accepts one connection only. The order matters:
trace-v1 requires every event sequence from 0, so records sent before the collector listens make
the trace incomplete. The auditor reports response and electrical
timing (median, p95, p99), outcomes, drops, timeouts, cue suppression and any incomplete evidence.
It uses the same Python environment as the receiver.

### Trace plots (`tools/plot_trace.py`)

Draws one or more trace-v1 JSONL runs as PNG files next to the first run (or `--out-dir`) and prints
a summary with the same nearest-rank percentiles as the auditor. Requires `pip install matplotlib`.

```powershell
python <path>\zero_blink\tools\plot_trace.py tools\traces\run-20261201-210029.jsonl
python <path>\zero_blink\tools\plot_trace.py run-10hz.jsonl run-200hz.jsonl --show
```

| Output | Content |
| --- | --- |
| `<run>.timeline.png` | Response time `tr - t0` per transaction over time with local timeouts at the 50 ms expiry; responses, timeouts and drops per second; interval between transaction starts (sampling cadence and jitter) |
| `<run>.distribution.png` | Histogram of `tr - t0` with median, p95 and p99; cumulative share of responses with the LED `t1 - t0` values |
| `comparison-<a>-vs-<b>.distribution.png` | Up to three runs compared as shares (runs of different length and rate) |

`--show` also opens interactive windows (zoom, pan).

## Limitations

- Sampling uses a timer, not the MPU-6050 data-ready interrupt; `t0` is the timer wake-up.
- A failed sensor read or a missed timer period is logged, not sent as a failure record.
- Control plane (E13–E17): built and tested only on `native_sim` with host sockets against
  `tools/control_stub.py` (see [Control plane](#control-plane-tcp-41040)); not yet against the
  real Pi control service, which does not exist, nor with fault injection (E18).
- The `Heartbeat` message is a proposed contract change (documentation ADR 0015); a peer needs the
  same `motion.proto` and profile bytes, or `hello` fails.
- Clock exchange: the controller only answers Pi-initiated exchanges; `B` is taken when the frame is
  complete in the control thread, `C` immediately before encoding the response, so thread wake-up
  and encoding time are part of the observation.
- `configure`, `commit_status`, `reset_session` and `subscribe_state` are rejected as unsupported;
  the receiver endpoint is fixed in `app_config.h`, not taken from a configuration command.
- The Pi is assumed to send `feedback_result` from the same physics sender session that answered
  `hello` and from UDP port 41000.
- Battery fields in the heartbeat stay `battery_valid = false` until the fuel gauge exists (E12).
- `fault_output` (fault indication on timeout or disconnect) is not implemented; fault cues from the
  receiver only turn the LED red and are not traced as electrical output.
- Ring capacity and export delay are fixed in `src/trace.c`, not taken from a run manifest.
- 2.4 GHz Wi-Fi only (ESP32-S3).

## Configuration

| File | Setting | Default |
| --- | --- | --- |
| `src/wifi_credentials.h` | `WIFI_SSID`, `WIFI_PASSWORD` | see [Wi-Fi credentials](#wi-fi-credentials) |
| `src/app_config.h` | `APP_RECEIVER_IPV4` – IPv4 address of the receiver | `"192.168.1.100"` |
| | `APP_RECEIVER_PORT` | `41000` |
| | `APP_CONTROLLER_ID` – nonzero, unique per controller | `1` |
| | `APP_CLOCK_ID` | `1` |
| | `APP_CONTROL_PORT` – Pi physics control port (same host as the receiver) | `41040` |
| | `APP_HEARTBEAT_INTERVAL_MS`, `APP_CONNECTION_EXPIRY_MS` – heartbeat and link expiry (reference profile) | `250`, `1000` |
| | `APP_CONTROL_ASSEMBLY_MS`, `APP_CONTROL_RETRY_MS` – frame assembly deadline, wait before reconnecting | `1000`, `1000` |
| | `APP_TRANSACTION_EXPIRY_US` – local expiry after `t0` (reference profile) | `50000` |
| | `APP_TRACE_COLLECTOR_IPV4`, `APP_TRACE_COLLECTOR_PORT` – trace collector | receiver address, `41030` |
| `src/trace.c` | `TRACE_RING_CAPACITY`, `TRACE_EXPORT_DELAY_MS` | `1024`, `10` |
| `src/imu.c` | `IMU_SAMPLE_RATE_HZ` – 200 per specification, 10 for readable console tests | `200` |
| | `IMU_USE_SIMULATED_DATA` – `1` generated data, `0` MPU-6050 | `0` |
| | `IMU_DLPF_CFG` – MPU-6050 low-pass filter written at boot (`2`: ≈ 94/98 Hz, 1 kHz base rate) | `2` |
| | `IMU_DIRECT_BURST` – `1` own 14-byte burst read (0x3B–0x48) converted in `float`, `0` Zephyr sensor API (`sensor_sample_fetch`, `sensor_value`/`double`); override for comparison runs with `-DEXTRA_CFLAGS=-DIMU_DIRECT_BURST=0` | `1` |
| | `IMU_PROFILE_SAMPLES` – log a stage profile (`wake`, `i2c`, `convert`, `encode`, avg/max µs) every N samples of a run; `0` off | `1000` |
| `src/udp_sender.c` | `SENDER_PRINT_DIVIDER` – console line every N samples (e.g. 20 at 200 Hz) | `1` |
| overlay | I²C0 pins, MPU-6050 ranges (±16 g, ±2000 °/s), `smplrt-div = 4` (1 kHz / 5 = 200 Hz with the DLPF), `&wifi` and `&coretemp` enabled | |

Simulated data: Z = 9.81 m/s² (gravity), a 0.5 Hz sine on accel X (±5 m/s²) and gyro Z (±2 rad/s).
Without a connected MPU-6050 its driver only logs an initialisation error at boot.

After changing the overlay, `prj.conf` or `CMakeLists.txt`, run a **pristine** build.

### Wi-Fi credentials

The credentials live in `src/wifi_credentials.h`. This file is listed in `.gitignore` so that
passwords never end up in the repository; only the template `wifi_credentials.h.example` is
committed.

1. Create the file from the template (once per checkout):

   ```sh
   cp src/wifi_credentials.h.example src/wifi_credentials.h
   ```

2. Enter the network:

   ```c
   #define WIFI_SSID     "my-network"
   #define WIFI_PASSWORD "my-password" // WPA2-PSK, 8 to 63 characters
   ```

3. Set `APP_RECEIVER_IPV4` in `src/app_config.h` to the IPv4 address of the PC that runs the
   receiver (Windows: `ipconfig`, entry of the Wi-Fi adapter).

4. Build and flash. The console shows `IPv4 address: …` once the connection is up.

The network must offer 2.4 GHz and WPA2-PSK.
The build fails with `wifi_credentials.h: No such file or directory` if step 1 was skipped.

## Build and flash

Requirements (see `documentation/docs/zephyr-eval-setup.md` for the complete setup):

- Zephyr **v4.4.0** west workspace with the modules `hal_espressif`, `nanopb`, `mbedtls`,
  `tf-psa-crypto` and the Espressif blobs:

  ```sh
  west config manifest.project-filter -- '-.*,+hal_espressif,+nanopb,+mbedtls,+tf-psa-crypto'
  west update
  west blobs fetch hal_espressif
  ```

- `protoc` and the Python protobuf packages in the workspace venv (nanopb generator):

  ```sh
  sudo apt install protobuf-compiler
  pip install protobuf grpcio-tools
  ```

- Zephyr SDK 1.0.1 with `xtensa-espressif_esp32s3_zephyr-elf`, `esptool`
  (`west packages pip --install`) and the custom board definition in [`../board`](../board).

From the west workspace, with this repository cloned to `~/zephyrproject/motion-tennis-controller`:

```sh
E=$HOME/zephyrproject/motion-tennis-controller/evaluation/esp32s3-zero
west build -p -b esp32s3_zero/esp32s3/procpu $E/zero_blink -d build/zero_blink \
  -- -DBOARD_ROOT=$E/board
west flash -d build/zero_blink
python -m serial.tools.miniterm --exit-char 24 /dev/ttyACM0 115200   # quit with Ctrl+X
```

Under WSL the board must be attached with `usbipd attach --wsl --busid <BUSID> --auto-attach`
in an administrator PowerShell before flashing.

## Unit tests

Two independent suites, both without hardware.

**Firmware** (`tests/firmware/`, ztest on `native_sim`): `pending.c`, `motion_codec.c` and
`control_codec.c` are compiled unchanged against test doubles for the ESP32 timer and the trace
recorder (`tests/firmware/src/fakes.c`). Covered: transaction matching, inclusive expiry,
late/duplicate/retired classification, table capacity; `controller_input` fields, wire limits and
the `feedback_result` acceptance rules; accepted and rejected control bodies, canonical encoding and
the controller's responses. Needs a host `gcc` with 32-bit support (`gcc-multilib`, on Fedora
`glibc-devel.i686`); use `-p native_sim/native/64` otherwise.

```sh
# from the west workspace, venv active
E=$HOME/zephyrproject/motion-tennis-controller/evaluation/esp32s3-zero
west twister -T $E/zero_blink/tests/firmware -p native_sim -O build/twister-zero-blink
# or build and run directly, with the full ztest output:
west build -p -b native_sim $E/zero_blink/tests/firmware -d build/zero_blink_tests
./build/zero_blink_tests/zephyr/zephyr.exe
```

**Python tools** (`tools/tests/`, pytest): recording round trip of `control_stub.py --record`
into `plot_imu.load()`, the plot summary, and the orientation, calibration and position estimate
of `replay_imu.py` on synthetic motions with known results (rest, 90° pitch about x, a 10 cm lift
with the clone's accelerometer offset). The `control_stub.py` tests are skipped without
`grpcio-tools`.

```sh
pip install pytest numpy matplotlib protobuf grpcio-tools
python -m pytest evaluation/esp32s3-zero/zero_blink/tools/tests -v
```

## IMU recordings (`tools/plot_imu.py`, `tools/replay_imu.py`)

`control_stub.py --record FILE.csv` writes every received `controller_input` (timestamps, specific
force, angular velocity, saturation) to a CSV file; `tools/recordings/` is ignored by git.

```sh
python tools/control_stub.py --duration 20 --record tools/recordings/imu-$(date +%Y%m%d-%H%M%S).csv
python tools/plot_imu.py tools/recordings/<file>.csv              # static PNG next to the CSV
python tools/replay_imu.py tools/recordings/<file>.csv            # animated racket in a 40 cm room
python tools/replay_imu.py tools/recordings/<file>.csv --save racket.mp4   # or .gif
```

`replay_imu.py` is a visualisation, not the project's sensor fusion (that belongs to the Pi
physics). The racket head points along sensor `-y` (towards the ESP32 end of the breadboard; x is
the pitch axis), changeable with `--forward`. Hold the board still for about a second at the start
and briefly between moves: rest periods calibrate the accelerometer offset and stop position drift.

## Test receiver (`tools/udp_receiver.py`)

A Python script that receives the `controller_input` messages on a PC, so the firmware can be tested
without the Raspberry Pi.

### What it does

- Generates the Python Protobuf module from `proto/motion.proto` at start-up (no generated files
  in the repository).
- Decodes every datagram and prints one line per message:

  ```text
  192.168.1.57 ctrl=1 seq=12 sample=12 133 B | a   2.94   0.00   9.81 | g  1.18  0.00  0.00
  ```

- Marks problems on the packet line: `new session …` (controller rebooted), `missing 2: 10..11`,
  `late sample 30 (reordered)`, `duplicate sample 20`, `NOT CANONICAL` (bytes differ from the
  canonical Protobuf encoding required by the protocol), unexpected version.
- Answers every `controller_input` with a `feedback_result` to the datagram's source endpoint, like
  the Pi would: committed `MISS` with `CUE_NONE` by default, placeholder game identities.
  Keys select the next response:

  | Key | Next response |
  | --- | --- |
  | `h` | committed `HIT` with `CUE_HIT` (0.7, 30 ms, eligible) → LED green |
  | `m` | committed `MISS` with `CUE_MISS` (0.25, 15 ms, eligible) → LED blue |
  | `f` | `TRACKING_UNAVAILABLE`, not committed, `CUE_FAULT` → LED red |
  | `d` | repeats the last response (the controller must count it as `dup` and not actuate) |
  | `l` | delays the next response by 80 ms (the controller must count it as `late`) |
  | `q` | quit |

  Each cue is confirmed with a `>> …` line.
- Keeps a status line pinned to the top of the terminal with statistics over a sliding window:

  ```text
  ctrl 1 [a0a1a2a3] |  10.0 Hz (sender  10.0) | dt  100.0±  3.8 ms [95.0..105.9] | jitter  2.4 ms p99   6.1 | loss 0/100 (0.0%) | total 100 lost 0 dup 0 ooo 0 | 133 B
  ```

  | Field | Meaning |
  | --- | --- |
  | `Hz (sender …)` | receive rate; sender rate derived from the `t0_us` spacing |
  | `dt mean±std [min..max]` | interval between received packets |
  | `jitter std p99` | spread of arrival time minus `t0` (relative one-way delay; the clocks are not synchronised, so no absolute latency) and its 99th percentile above the minimum |
  | `loss n/expected` | missing samples within the window |
  | `total lost dup ooo` | totals since the session started: received, lost, duplicates, reordered |
  | `B` | size of the last message |
  | `NO DATA x s`, `SAT n`, `NONCANON n` | shown only when they apply |
  | `fb n cues F1 H2 M1` | feedback responses sent and cues per kind |

### Options

| Option | Effect |
| --- | --- |
| `--port N` | UDP port (default 41000) |
| `--window S` | statistics window in seconds (default 10) |
| `--raw` | also print the full decoded message |
| `--no-status-line` | print statistics as normal lines every 2 s (for terminals without ANSI support or when redirecting output) |
| `--no-feedback` | receive only, do not answer |
| `--auto-cue S` | send a hit and a miss cue alternately every S seconds |

Quit with **q** or **Ctrl+C**.

### Python environment

The script needs Python 3.10 or newer with `protobuf` and `grpcio-tools`; Python 3.12 is
recommended. `grpcio-tools` brings its own `protoc`, so nothing else is required on Windows.
Create the environment **outside** cloud-synchronised folders such as Nextcloud.

**Option A: Python venv (PowerShell)**

Requires Python 3.12 from python.org (includes the `py` launcher).

```powershell
# Once: allow local scripts such as Activate.ps1
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned

# Create and fill the environment
py -3.12 -m venv $env:USERPROFILE\venvs\motion-proto
& $env:USERPROFILE\venvs\motion-proto\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install protobuf grpcio-tools

# Every time
& $env:USERPROFILE\venvs\motion-proto\Scripts\Activate.ps1
python <path>\zero_blink\tools\udp_receiver.py
deactivate
```

Without activation: `& $env:USERPROFILE\venvs\motion-proto\Scripts\python.exe <path>\zero_blink\tools\udp_receiver.py`.
On Linux: `python3 -m venv ~/venvs/motion-proto` and `source ~/venvs/motion-proto/bin/activate`.

**Option B: Anaconda**

```powershell
# Once, in the Anaconda Prompt: make "conda activate" available in PowerShell
conda init powershell
# then reopen PowerShell (and run Set-ExecutionPolicy as above if scripts are blocked)

# Create and fill the environment
conda create -n motion-proto python=3.12 -y
conda activate motion-proto
pip install protobuf grpcio-tools

# Every time
conda activate motion-proto
python <path>\zero_blink\tools\udp_receiver.py
conda deactivate
```

Install the two packages with **pip**, not conda, so that `protobuf` matches the version
`grpcio-tools` requires.

Check either environment with:

```powershell
python -c "import grpc_tools, google.protobuf; print(google.protobuf.__version__)"
```

### Running it

1. Start the receiver on a PC in the same Wi-Fi network. Under Windows with WSL, run it on
   **Windows**, not in WSL: with the default NAT networking, WSL 2 is not reachable from the
   ESP32.
2. Allow Python through Windows Defender Firewall for **private networks** when prompted
   (UDP 41000, and TCP 41040 for `control_stub.py`).
3. Use Windows Terminal or the VS Code terminal for the pinned status line; otherwise add
   `--no-status-line`.

## MPU-6050 wiring

| MPU-6050 breakout | ESP32-S3-Zero |
| --- | --- |
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO1 |
| SCL | GPIO2 |
| INT | GPIO4 (data-ready edge = sampling boundary; required with the real sensor) |
| AD0 | open or GND → address 0x68 |
| XDA, XCL | not connected |

I²C0 runs at 400 kHz. Most breakouts (e.g. GY-521) have 4.7 kΩ pull-ups; without them, add 4.7 kΩ
from SDA and SCL to 3V3. The Zephyr driver sets the ranges and `smplrt-div` but not the DLPF, so
`src/imu.c` writes `IMU_DLPF_CFG` to `CONFIG` (0x1A) after the driver start; the sensor rate is then
1 kHz / (1 + `smplrt-div`). It then reads back `WHO_AM_I`, `SMPLRT_DIV`, `CONFIG`, `GYRO_CONFIG` and
`ACCEL_CONFIG` and logs them in one line, as observed on the ESP32 WL-DEV board (2026-12-09):

```text
<inf> imu: IMU readback: WHO_AM_I=0x72 SMPLRT_DIV=4 CONFIG=0x02 (DLPF_CFG=2) GYRO_CONFIG=0x18 (+-2000 dps) ACCEL_CONFIG=0x18 (+-16 g) -> sensor rate 200 Hz
<wrn> imu: WHO_AM_I 0x72 is not 0x68 (MPU-6050): register map assumed, accelerometer filter unverified
```

The breakout on that board is a clone with `WHO_AM_I` 0x72, which the Zephyr v4.4.0 driver rejects.
It only works with a local, untracked patch in the Zephyr workspace
(`drivers/sensor/tdk/mpu6050/mpu6050.c`, `mpu6050_init()`: accept `id == 0x72` as
`DEVICE_TYPE_MPU6050`); without it the console shows `mpu6050@68 not ready`.

A filter, divider, rate or range that differs from the devicetree stops the acquisition with an
error (no samples are sent). A `WHO_AM_I` other than 0x68 is logged as a warning: the MPU-6050
register map is assumed, and MPU-6500-family chips would filter the accelerometer with
`ACCEL_CONFIG2`, which is not configured.
`IMU_USE_SIMULATED_DATA` selects generated data instead of the sensor.

Checks for TODO E01 (see [QUICKSTART.md](QUICKSTART.md#imu-checks-todo-e01-and-e02)):
`tools/check_imu_static.py` evaluates a six-pose recording against the static criteria, and
`overlays/imu_saturation_test.overlay` narrows the ranges to ±2 g / ±250 °/s so that shaking by
hand saturates the sensor (`SAT` in the console, `saturated` in the recording).

## Project structure

```text
zero_blink/
├── CMakeLists.txt               # sources, nanopb generation, default overlay
├── prj.conf                     # Kconfig: LED, I2C/sensor, nanopb, Wi-Fi/networking
├── overlays/
│   ├── esp32s3_zero_esp32s3_procpu.overlay   # I2C0 + MPU-6050, Wi-Fi enabled
│   ├── esp32_wl_dev.overlay     # extra overlay for the ESP32 WL-DEV board (I2C on GPIO4/5)
│   └── imu_saturation_test.overlay  # ±2 g / ±250 °/s for the saturation test only
├── proto/
│   ├── motion.proto             # copy of documentation/spec/motion.proto
│   ├── motion.options           # copy of documentation/scripts/contract/motion.options
│   ├── reference-profile.json   # copy of documentation/spec/reference-profile.json (hash only)
│   ├── trace.proto              # copy of documentation/spec/trace.proto
│   └── trace.options            # copy of documentation/spec/trace.options
├── tests/firmware/              # ztest suite for pending, motion_codec, control_codec (native_sim)
├── src/
│   ├── main.c                   # boot LED, starts Wi-Fi and the control connection
│   ├── control.c / control.h    # node state machine, TCP 41040 control connection
│   ├── control_codec.c / .h     # hello, clock exchange, association, command, heartbeat codec
│   ├── health.c / health.h      # CPU temperature and Wi-Fi RSSI for the heartbeat
│   ├── led.c / led.h            # WS2812 LED access (thread-safe)
│   ├── imu.c / imu.h            # acquisition thread, simulated data, sample queue
│   ├── motion_codec.c / .h      # controller_input encoding, feedback_result decoding
│   ├── udp_sender.c             # sender thread, owns the UDP socket (udp_link.h)
│   ├── pending.c / pending.h    # pending transactions, expiry, late/duplicate classification
│   ├── feedback.c / feedback.h  # feedback receiver, cue queue, LED output
│   ├── trace.c / trace.h        # transaction accounting, trace ring, TraceBatch export
│   ├── app_time.h               # common microsecond clock
│   ├── wifi.c / wifi.h          # Wi-Fi station
│   ├── app_config.h             # receiver address, IDs
│   ├── wifi_credentials.h.example
│   └── wifi_credentials.h       # local only, ignored by git
└── tools/
    ├── control_stub.py          # Pi physics control stub (hello, association, run, feedback)
    ├── silent_peer.py           # control-link expiry check (peer goes silent during a run)
    ├── udp_receiver.py          # test receiver with statistics and feedback sender
    ├── trace_collector.py       # trace collector, writes trace-v1 JSONL
    ├── plot_trace.py            # plots of trace-v1 runs
    ├── plot_imu.py              # static plot of an IMU recording
    ├── replay_imu.py            # IMU recording replayed as a moving racket
    ├── check_imu_static.py      # six-pose static check of TODO E01
    └── tests/                   # pytest suite of the tools
```

The overlay is included automatically for this target by `CMakeLists.txt`;
`-DZEPHYR_UTILS_DEFAULT_OVERLAY=OFF` disables it.

## Troubleshooting

| Symptom | Cause / resolution |
| --- | --- |
| `wifi_credentials.h: No such file or directory` | Create it from `wifi_credentials.h.example` |
| `Connection failed (…)`, retrying | Wrong SSID/password, 5 GHz-only network or unsupported security mode |
| Connected but `not_sent` increases | No IPv4 address yet, or wrong `APP_RECEIVER_IPV4` |
| `sent` increases but the receiver shows nothing | Firewall, receiver in WSL instead of Windows, wrong IP or different network (guest Wi-Fi with client isolation) |
| `<err> imu: mpu6050@68 not ready …` | Check wiring, power and AD0. The driver accepts `WHO_AM_I` 0x68 (MPU-6050), 0x70 (MPU-6500), 0x71 (MPU-9250) and 0x19 (MPU-6880); the clone on the WL-DEV board reports 0x72 and needs the local driver patch (see [MPU-6050 wiring](#mpu-6050-wiring)) |
| `<err> imu: IMU … readback differs …`, `configuration not verified` | The sensor did not take the filter, divider or range from the devicetree; no samples are sent. Check the readback line and the overlays |
| `Sample …: read failed (-5)` | I²C NACK or bus error: pull-ups, loose wires, SDA/SCL swapped |
| CMake: `'protoc' not found`, nanopb generator errors | Install `protobuf-compiler` and `pip install protobuf grpcio-tools` in the workspace venv |
| Kconfig `MBEDTLS … y-selected`, CMake `tf-psa-crypto … not an existing directory` | Missing west modules; extend the project filter as shown above |
| `fb ok` stays 0, receiver shows `fb` increasing | Replies do not reach the ESP32: receiver and ESP32 in different networks, or a router/AP blocking client-to-client traffic |
| `timeout` increases with every sample | Responses arrive later than 50 ms or not at all; check `rtt` and the Wi-Fi link |
| Keys have no effect in the receiver | The terminal window needs the keyboard focus; under Windows use a console window, not an IDE output pane |
| Collector shows no batches | `APP_TRACE_COLLECTOR_IPV4` wrong, firewall blocks UDP 41030, or no Wi-Fi |
| `trace lost` increases | Export cannot keep up or the collector is unreachable while the ring fills; the trace is then incomplete |
| Auditor: `expected exactly one transaction_start`, collector shows a first `event_seq` above 0 | The collector started after the controller; start it first, then reset the controller |
| Auditor: `no terminal outcome at trace cutoff` | The collector was stopped while transactions were open; wait about one second after `run_stop` |
| `Control connect … failed (-111)` repeating | No control service on `APP_RECEIVER_IPV4`:41040, or firewall; start `control_stub.py` and allow TCP 41040 |
| Stub: `hello … REJECTED` | Schema or profile bytes differ between firmware and stub (often CRLF line endings); both must use identical `proto/` files |
| `rej` increases | `feedback_result` from another endpoint, session, game session or writer epoch, or while not Ready (paused) |
| Status line garbled in the receiver | Terminal without ANSI support: use Windows Terminal or `--no-status-line` |
| Many cues give no LED/buzzer output, controller console shows `late response after … us` (`disc late` rises), recordings show samples arriving in bursts (`rx_us` gaps of 100–500 ms) | The answer is computed for a sample that reached the PC long after its `t0`, so it arrives after the 50 ms expiry and is correctly discarded. Seen 2026-12-10 over a phone hotspot with the laptop on battery (Windows "Wireless Adapter Settings → Power Saving Mode" = Medium Power Saving on DC; Maximum Performance on AC): the PC's Wi-Fi sleeps and the AP delivers buffered datagrams in bursts. Fix the link (mains power, or `powercfg /setdcvalueindex SCHEME_CURRENT 19cbb8fa-5279-450e-9fac-8a3d5fedd0c1 12bbebe6-58d6-4636-95bb-3217ef867c1a 0` then `powercfg /setactive SCHEME_CURRENT`; a real AP instead of a phone hotspot). `tools/live_imu.py` answers only fresh samples (`--fresh-ms`) and reports each cue's fate from the trace; measurements with `control_stub.py` stay affected |
| `cue_duplicate` / `Cue … already applied` right after a reconnect without reset | The firmware keeps its last 8 applied cue IDs across control sessions; a stub that starts its cue IDs at 1 again is suppressed (TODO E33). `live_imu.py` starts at a time-based ID; with `control_stub.py` reset the controller between runs |
| `No data-ready edge for 50 ms` during a run | INT line not connected or wrong pin (WL-DEV: IO41, ESP32-S3-Zero: GPIO4); the data-ready edge is the sampling boundary (TODO E03) |
| Live view: link ends right after `run_start`, `no control frame … for 1 s` | The tool accepted a connection from the controller's previous boot and the controller was reset afterwards; `live_imu.py` waits for the next connection by itself, `control_stub.py` must be restarted |
| `ModuleNotFoundError: matplotlib` for `plot_*.py`, `replay_imu.py`, `live_imu.py` | `pip install matplotlib numpy` in the Python that runs the tool (workspace venv or Windows Python) |
