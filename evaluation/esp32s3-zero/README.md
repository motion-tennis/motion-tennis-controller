# ESP32-S3-Zero evaluation

[Repository home](../../README.md) · [Workflow](../../docs/workflow.md) · [Zephyr evaluation setup](https://github.com/motion-tennis/documentation/blob/main/docs/zephyr-eval-setup.md)

**Evaluation and test code only.** This directory is not the controller firmware, does not implement the controller contract and provides no evidence for a stage gate. It records what was tried on a Waveshare ESP32-S3-Zero so that parts can be reviewed and taken over into a clean firmware later. Delete or archive it once that firmware exists.

**Scope as an explicit exception:** the active shared stage is S1. Besides a local MPU-6050 capture path, this code also contains Wi-Fi and UDP/Protobuf transport, which belongs to S2. It was added on the requirements engineer's explicit request for evaluation; it does not advance the stage or authorize adjacent work. The ESP32-S3-Zero is not a board decision: the proposed reference board remains the ESP32-S3-DevKitC-1-N8R8.

## Contents

| Directory | Content | License |
| --- | --- | --- |
| [`board/`](board) | Zephyr board definition `esp32s3_zero` (board root for `BOARD_ROOT`), derived with zephyr-utilities from the upstream `waveshare/esp32s3_matrix` board and adapted (WS2812 on GPIO21, single LED) | Apache-2.0, see [`board/LICENSE`](board/LICENSE) and the original file headers; provenance in `zephyr-board-origin.json` |
| [`zero_blink/`](zero_blink) | Test application: MPU-6050 or simulated IMU thread, nanopb encoding of `controller_input`, Wi-Fi station and UDP sender, `feedback_result` return path with pending transactions and LED cues, transaction accounting with trace export (`motion.trace.v1.TraceBatch`), plus the Python test receiver/feedback sender `tools/udp_receiver.py`, trace collector `tools/trace_collector.py` and trace plotter `tools/plot_trace.py`. See its [README](zero_blink/README.md) | MIT; `proto/` holds copies of the shared contract files |
| [`vscode/`](vscode) | VS Code configuration template for a WSL west workspace. See its [README](vscode/README.md) | MIT |
| [`sync_to_wsl.sh`](sync_to_wsl.sh) | Copies `zero_blink` (and optionally `board`) from a Windows checkout into the WSL workspace, see [below](#working-in-a-windows-checkout) | MIT |

## Verified so far

| Item | State |
| --- | --- |
| Board definition, minimal application | Built, flashed and running on one module (onboard LED) |
| Toolchain | Zephyr v4.4.0, SDK 1.0.1, Ubuntu 26.04 under WSL 2; details in the [evaluation setup](https://github.com/motion-tennis/documentation/blob/main/docs/zephyr-eval-setup.md) |
| VS Code build/flash/monitor | Confirmed by the user |
| Protobuf encoding | Built; one message checked on a host as canonical (133 bytes) |
| Return path | `feedback_result` decoding, pending table, late/duplicate/unknown/invalid classification checked on a host; receiver ↔ simulated controller tested end to end |
| Transaction accounting and trace export | Firmware `trace.c` compiled on a host with stubs; its datagrams normalized by the collector were accepted by the unchanged debug-units auditor (400 transactions, all outcomes); ring overflow reported as incomplete evidence |
| Wi-Fi, UDP delivery, return path, LED cues, trace export | Running on one module with simulated IMU data, 10 Hz and 200 Hz; see [device measurements](#device-measurements-2026-12-01) |
| Real MPU-6050 | **Not verified on the device** |
| Control plane (TODO E13–E17) | Running on one module against `zero_blink/tools/control_stub.py`; see [control-plane device run](#control-plane-device-run-2026-12-05) |
>>>>>

## Device measurements (2026-12-01)

One ESP32-S3-Zero with simulated IMU data, Wi-Fi to a Windows laptop running `udp_receiver.py` (immediate `feedback_result` replies instead of the Pi) and `trace_collector.py`; traces checked with the debug-units auditor and plotted with `plot_trace.py`. The receiver answers without Pi queueing, fusion, ball query or commit, so these values are a lower bound for the network and controller share, not a T-01 result.

| Run | Transactions | `tr - t0` median / p95 / p99 / max | Local timeouts | Trace |
| --- | --- | --- | --- | --- |
| 10 Hz, 51 s | 509 (410 responses, 71 timeouts, 28 drops) | 5.0 / 6.9 / 7.9 / 8.6 ms | 71, mainly before the receiver ran | Complete; auditor `valid_trace: true` |
| 200 Hz, about 220 s, steady state after the receiver started | 43,314 | 6.1 / 8.2 / 9.7 / 49.9 ms (p99.9 19.0 ms, 19 above 30 ms) | 98 (0.23 %), one burst at about 108 s | Incomplete: the collector started after the controller, so event sequence 0–1159 was never received |

Eligible LED cues: 2 at 10 Hz and 18 at 200 Hz, `t1 - t0` median 6.75 and 7.2 ms. Findings and the changes made after these runs, not yet re-measured:

- **Sampling cadence:** at 200 Hz the interval between transaction starts spread from about 2.5 to 8 ms as soon as responses arrived (mean still 5.00 ms), because the feedback threads had a higher priority than the IMU thread. The IMU thread now has the highest application priority.
- **Start-up loss:** before the Wi-Fi connection the trace ring overflowed (1,701 records) and every sample was dropped as `no_network`. Sampling now starts once Wi-Fi is connected (since E16: only during a run). Start the collector and receiver before resetting the controller.
- **Time resolution:** all timestamps were multiples of 100 µs (Zephyr tick rate). Timestamps now use the 64-bit ESP32-S3 system timer with 1 µs resolution.

## Control-plane device run (2026-12-05)

One ESP32-S3-Zero with simulated IMU data at 200 Hz, Wi-Fi (RSSI −48 dBm) to a Windows laptop running
`control_stub.py --repair-at 3 --e17-negative` (TCP 41040, UDP 41000; every 20th sample answered with a
committed result). No trace collector ran. The stub answers without Pi queueing, fusion, ball query or
commit, so response times are a lower bound, not a T-01 result. Firmware console and stub output belong
to the same run (controller UDP port 53392, late v1 answer for sample 603).

| Check | Result |
| --- | --- |
| Connect and `hello` | Connected on the fourth attempt, 13 s after DHCP (three attempts timed out with `-116` before the stub listened, one every 4 s); schema `0f2b4639…` and profile `6c2ed7c2…` accepted; receive port 53392 announced and used |
| Association, `resume`, `run_start` | All accepted within 23 ms of `hello_result`; Pairing → Ready |
| Sampling | 2,000 transactions (603 with association v1, 1,397 with v2), all received by the stub; balance at sample 2,000: 99 responses + 1,891 local timeouts (unanswered by design) + 10 open, 0 drops |
| Response path | 99 cues, all `MISS` (stub picked the outcome from even sample IDs; fixed afterwards). From the 89 cue lines not lost on the console: `tr − t0` median 4.3 ms, p95 7.2 ms, max 14.3 ms; `t1 − t0` (LED write) median 5.7 ms, p95 8.0 ms, max 15.7 ms |
| Read + encode | Maximum 451 µs, 0 of 2,000 above the 0.50 ms budget (simulated data, no I²C) |
| E17 negative feedback | 4 of 4 rejected without output: writer epoch, game session, repeated event identity, commit identity on a failed outcome (`rej=4`) |
| Re-pairing | `pause` → association v2 → `resume` within 19 ms; the late answer for v1 sample 603 was discarded as sent under a retired association (`ret=1`), no cue |
| Clock exchange | 10 Pi-initiated exchanges answered; `C − B` on the ESP32 323–773 µs (median 366 µs); round-trip delay `(D − A) − (C − B)` 9.2–13.5 ms (median 9.9 ms); offset estimates within a 1.8 ms spread. The Pi side is the stub on Windows (`perf_counter`), so this is no mapping-accuracy result |
| Heartbeat | 41 heartbeats, `dropped=0`; CPU temperature 58.1–59.1 °C (internal sensor, error < 1 °C per the boot log), RSSI −48 dBm, battery not measured |
| `run_stop` and link loss | `run_stop` accepted; when the stub closed the connection 0.5 s later the node went Ready → Connecting, dropped the association and retried the connection |
| Trace | No collector; ring never lost records (`lost=0`), 582 batches sent |

Notes: the console reported a few `--- n messages dropped ---` lines; those are lost log/console lines, not
data. A first run before this one showed implausible clock-exchange times because the stub used
`time.monotonic()` (about 15.6 ms resolution on Windows); the stub now uses `time.perf_counter_ns()`.
Second run, same day, with the corrected stub (`perf_counter_ns`, `HIT`/`MISS` alternating),
same options and setup (RSSI −49 dBm, controller UDP port 36637):

| Check | Result |
| --- | --- |
| Sequence | `hello`, association v1, `resume`, `run_start`, `pause`, association v2, `resume`, `run_stop` all accepted; 41 heartbeats (58.1–59.1 °C, `dropped=0`) |
| Sampling | Stub received 1,998 of 2,000 inputs (601 v1, 1,397 v2): two `controller_input` datagrams lost on the way; last console balance (sample 1,980): 97 responses + 1,873 timeouts + 10 open, 0 drops |
| Cues | 95 of the cue lines visible: 46 `HIT` (green), 49 `MISS` (blue). `tr − t0` median 4.4 ms, p95 7.7 ms, max 13.1 ms; one status line showed `rtt = 18.3 ms` for a cue whose line was lost. `t1 − t0` median 5.8 ms, p95 8.7 ms, max 14.1 ms |
| E17 and re-pairing | The four negative answers were rejected (`rej=4`). The stub's regular answer for sample 600 arrived while the node was Suspended and was rejected as `node not ready` (`rej=5`); the deliberate late v1 answer for sample 600 after `resume` was discarded as sent under a retired association (`ret=1`). No cue for either |
| Clock exchange | 10 exchanges, `C − B` 352–499 µs (median 378 µs), delay 9.5–13.1 ms (median 10.6 ms), offset estimates within a 1.9 ms spread; `A` and `D` now have microsecond resolution |
| Link loss | After `run_stop` the stub closed the connection; Ready → Connecting 0.5 s later, association dropped, reconnect attempts every 4 s |

Third run: reconnect without reset, then abort during the run. The controller was not reset after
the second run; it kept retrying the connection every 4 s for about 110 s until the stub was started
again (same boot session, UDP port 36637, counters continuing):

| Check | Result |
| --- | --- |
| Reconnect | New `hello` accepted on the existing boot session; association v1 installed again (the old binding had been dropped at link loss), `resume` and `run_start` accepted within 19 ms of `hello_result`; heartbeat sequence continued (#44) |
| Run | Cues alternate `HIT`/`MISS`, `tr − t0` 4.1–6.8 ms; the four E17 negative answers were rejected again (`rej` 5 → 9), also with the new peer generation |
| Abort | The stub was stopped with Ctrl+C about 2 s into the run (before re-pairing). The closed socket was detected at once: Ready → Connecting, run stopped, association dropped, pending work retired, reconnect attempts every 4 s. The 1 s expiry was not exercised, because the operating system closes the connection |
| Read + encode | **Finding:** up to the reconnect the maximum was 451–452 µs with no sample above 0.50 ms; after the reconnect the maximum rose to 537–542 µs and 257 of the 420 new samples exceeded 0.50 ms. Cause not yet known; the reconnect followed about 27 failed connection attempts (see TODO E28) |

Fourth run: 1 s expiry with `zero_blink/tools/silent_peer.py`, again without a reset (same boot
session, UDP port 36637). The peer accepted `hello`, installed association v1, started the run and
went silent 2 s later while keeping the connection open:

| Check | Result |
| --- | --- |
| Expiry | The controller logged `No control frame for 1000 ms` and went Ready → Connecting; the peer measured 1,051 ms from its last frame to the closed connection (window 1,000–1,150 ms including the 50 ms poll period and network delay): **PASS** |
| While silent | The controller kept sending heartbeats (4 received) and samples (603 `controller_input` in total, none answered, so every transaction ended as a local timeout) |
| Read + encode | Still above budget in this boot: maximum 545 µs, 365 of 580 new samples above 0.50 ms (see TODO E28) |

Fifth run (trace, after a reset): controller held in reset while `trace_collector.py` and
`control_stub.py` started, then released. The control plane ran normally (hello, association v1,
`resume`, `run_start`, 10 clock exchanges, 41 heartbeats, `run_stop`; 2,001 inputs at the stub; CPU
temperature 41 → 48 °C after the cold start). **Finding:** the collector accepted only the first
batch (`link_up`, before `run_start`) and rejected 594 batches as `foreign_run`, because the firmware
then put the control-plane `run_id` into its trace batches while the collector expects its own run.
This also conflicts with trace-v1, which numbers `event_seq` from 0 per run while the ring numbers per
boot session. The firmware now keeps the trace `run_id` empty again (collector-assigned);
run-scoped trace export is left to TODO E20. The trace run has to be repeated with this firmware.

Sixth run (trace, corrected firmware): same procedure, `control_stub.py` without options,
`trace_collector.py --check` with the debug-units auditor. Files: `zero_blink/tools/traces/runE26.jsonl`
and `runE26.collector.json` (collector run `run-20261205-213123`).

| Check | Result |
| --- | --- |
| Collector | 600 batches, 6,100 events, first event sequence 0, no sequence or batch gaps, no rejected datagrams, no ring loss |
| Auditor | `valid_trace: true`, no errors; 2,000 started transactions = 99 responses (49 `hit`, 50 `miss`) + 1,901 local timeouts (unanswered by design) + 0 drops, nothing pending at the cutoff |
| `tr − t0` | 99 responses: median 4.34 ms, p95 6.86 ms, p99 8.20 ms, maximum 8.20 ms (target 30 ms, 0 exceedances) |
| `t1 − t0` (LED) | 99 eligible cues, none suppressed: median 5.68 ms, p95 7.37 ms, p99 9.08 ms (target 40 ms, 0 exceedances) |

As in all runs here, the stub answers without Pi queueing, fusion, ball query or commit; these values
are a lower bound for the network and controller share, not a T-01 result.

Read-and-encode isolation (TODO E28), three runs with `control_stub.py` without options, counter
`over` (samples above 0.50 ms) from the console:

| Run | Before the run | Samples above 0.50 ms | Maximum |
| --- | --- | --- | --- |
| A | Fresh boot, 2 failed connection attempts (`-116`) before the stub listened | 8 of 2,000 (0.4 %), roughly once per second | 677 µs |
| B | Same boot as A, 38 failed attempts over about 2.5 min, then reconnect | 1,122 of 2,000 (56 %), from the first samples on | 681 µs (boot maximum) |
| C | Fresh boot with the stub already listening (0 failed attempts), then a second run after a reconnect within 3.3 s (0 failed attempts) | 0 of 2,000 and 0 of 2,000 | 456 µs |

A reconnect by itself does not cause it; failed connection attempts do, and the effect grows with
their number and lasts until a reset (third and fourth run: about 60 % after 27 failures). Each failed
attempt is a blocking `connect()` that ends after the 3 s connect timeout without an answer from the
peer. The mechanism inside the network stack is not identified yet (see TODO E28).

Handover notes for the investigation:

- **Reproduce:** reset the controller with no control service on `APP_RECEIVER_IPV4`:41040 and wait
  for about 30 `Control connect … failed (-116)` lines (one every 4 s: 3 s connect timeout plus 1 s
  retry wait), then start `control_stub.py`. The status lines show `over=X/Y` growing in more than
  half of the samples. Control case: start the stub before releasing reset; `over` stays at 0.
- **Code:** `zero_blink/src/control.c`, `open_connection()` (blocking `zsock_connect()`, timeout from
  Zephyr `CONFIG_NET_SOCKETS_CONNECT_TIMEOUT`, default 3000 ms, then `zsock_close()`) and the retry
  loop in `control_thread()` (`APP_CONTROL_RETRY_MS`). The measurement is `read+encode` in
  `zero_blink/src/imu.c` (IMU thread, priority 2, `t0` to end of encoding).
- **Hypotheses:** TCP connections that stay alive after the connect timeout (SYN retransmissions,
  timers) and wake higher-priority network threads; or net buffers/contexts that are not released.
  The `-116` (timeout) instead of an immediate `-ECONNREFUSED` suggests that the Windows host drops
  the SYN (firewall) instead of answering with RST while nothing listens on the port.
- **Suggested diagnostics:** a build with `CONFIG_THREAD_RUNTIME_STATS`, `CONFIG_SHELL`,
  `CONFIG_NET_SHELL` and `CONFIG_KERNEL_SHELL`; compare `net conn`, `net allocs`/`net mem` and
  `kernel thread list` before and after about 30 failed attempts.
- **Possible fixes once the cause is known:** non-blocking connect with an own timeout and explicit
  teardown, and backoff of the retry interval (for example 1 s doubling to 30 s) to limit the number
  of failed attempts.

Still open: the cause and fix of the read-and-encode finding (TODO E28) and the real Pi control
service.

## Known deviations from the controller contract

These are test simplifications to be resolved in the clean firmware, not contract changes:

- Timer-driven polling instead of the MPU-6050 data-ready interrupt; `t0` is the timer wake-up. The DLPF, divider and ranges are set and read back at boot (TODO E02), but the sensor's output cadence is not measured.
- The control plane (`hello`, clock-exchange responder, association, heartbeat, `pause`/`resume`/`run_start`/`run_stop`) and the association checks of `feedback_result` are implemented (TODO E13–E17), but tested only on `native_sim` against `zero_blink/tools/control_stub.py`, not against a Pi control service or with fault injection. The heartbeat uses the proposed `Heartbeat` message of documentation ADR 0015. `battery_millivolts` is still a placeholder; calibration is only the installed `calibration_id`.
- The LED stands in for the vibration motor; `t1` is the LED write, not a measured drive onset.
- Trace export implements the proposed live wire encoding (documentation ADR 0013); no `fault_output`, no run manifest, fixed ring capacity and export delay, collector-assigned trace `run_id` (`controller_input` carries the `run_id` from `run_start`).
- Zephyr's nanopb module (1.0.0-dev) instead of the nanopb 0.4.9.1 pinned by the shared contract checks.
- No threshold marker, haptic driver or battery measurement.

## Workspace layout

The code expects a Zephyr v4.4.0 west workspace in WSL as described in the evaluation setup, with this repository cloned inside it:

```text
~/zephyrproject/
├── .venv/  .west/  zephyr/  modules/
├── motion-tennis-controller/          this repository
│   └── evaluation/esp32s3-zero/{board,zero_blink,vscode}
└── build/zero_blink/                  build output (outside the repository)
```

Clone it inside WSL rather than building from a Windows or cloud-synchronised folder (`/mnt/c`, `/mnt/d`), which is slow and would synchronise build output.

### Working in a Windows checkout

If you edit the code in a Windows checkout (for example in a synchronised folder) and build in WSL, `sync_to_wsl.sh` copies the sources into the workspace instead of cloning there:

```bash
bash /mnt/d/<path>/motion-tennis-controller/evaluation/esp32s3-zero/sync_to_wsl.sh          # zero_blink only
bash /mnt/d/<path>/motion-tennis-controller/evaluation/esp32s3-zero/sync_to_wsl.sh --board  # plus board definition
bash /mnt/d/<path>/motion-tennis-controller/evaluation/esp32s3-zero/sync_to_wsl.sh -n       # dry run
```

| Copy | Target in the workspace |
| --- | --- |
| `zero_blink/` | `apps/zero_blink/` |
| `board/` (with `--board`) | `hardware/esp32s3_zero/` |

The script uses rsync (`sudo apt install rsync` if missing) and lists every changed and deleted file; files removed in the source are also removed in the target. `build/`, `.git/` and `__pycache__/` are not copied. The target's `src/wifi_credentials.h` is never overwritten or deleted; if it is missing, it is copied from the Windows checkout or created from the template. When `CMakeLists.txt`, `prj.conf`, the overlay or board files change, or files are added or removed, it asks for a pristine build. Targets that are symbolic links into the repository are skipped, because they need no copy. `--workspace DIR` or `ZEPHYR_WORKSPACE` selects another workspace than `~/zephyrproject`.

Edit only one side: changes made directly in the workspace copy are overwritten by the next sync.
