# ESP32 controller – open implementation items

Status: 2026-12-10 (E03 data-ready INT on the WL-DEV board, E05 stage profile: I²C alone ≈ 0.45 ms, budget decision needed, E32 buzzer and live tool, E33 added; late-cue finding in the log and in `zero_blink/README.md`, Troubleshooting) · previous: 2026-12-09 (E01 progress on the ESP32 WL-DEV board, E29–E31 added) · Baseline: `motion-tennis-controller` branch `eval/esp32s3-zero` @ `3ff21fa`, firmware `evaluation/esp32s3-zero/zero_blink`, M4 report R3 (2026-12-03, chapters 5 and 8).

This file (`docs/esp32-implementation-todo.md`) is the team's shared work list for the ESP32 controller. It is maintained only here in the repository; changes go through a task branch like code.

## How to use this list

1. Whoever takes an item adds their name after its ID (for example `E28 – … (in progress: name)`), so nobody works on it twice. With Claude, for example: *"Implement E03 from docs/esp32-implementation-todo.md."*
2. Read [AGENTS.md](../AGENTS.md), this file and the affected code first. Work only on the named item, on a dedicated task branch. Code and comments are in English.
3. When done, tick the item (`- [x]`) and add date, branch/commit and evidence to the **log** at the end. New items get the next free ID.
4. IDs are never renumbered. An item that is dropped is struck through (`~~…~~`) with a reason.

Legend: **Ref.** = requirement / test ID / open point from M4 · **Done when** = acceptance criterion

---

## A. Sensor and acquisition

- [ ] **E01 – Bring up the real MPU-6050 on the device**
  `IMU_USE_SIMULATED_DATA = 0`, check WHO_AM_I, read back the ranges (±16 g / ±2000 °/s), test static orientation and saturation.
  Ref.: OP-01, CN-IO-01/02/03 · Done when: |a| = 9.81 ± 0.3 m/s² per axis, gyro at rest < 0.05 rad/s, `sensor_saturated` works.
  Status 2026-12-09 (in progress): the sensor is read on the ESP32 WL-DEV 1.0.0 board (MPU-6050 breakout, `overlays/esp32_wl_dev.overlay`), `IMU_USE_SIMULATED_DATA = 0` is the default on branch `eval/wl-dev-bringup`. Three 20 s recordings: 200 Hz without missing samples, interval median 5.00 ms, p99 ≤ 5.17 ms. **Not met yet:** z reads 10.4 m/s² lying flat (offset ≈ +0.6 m/s², outside ±0.3) while −y on edge reads 9.8 m/s²; gyro at rest y ≈ 0.07 rad/s (above 0.05). Not checked yet: WHO_AM_I value, range readback, saturation (no saturated sample recorded). Offset correction → E31.
  Device result 2026-12-09: WHO_AM_I **0x72** (clone, not 0x68), accepted only by a local, untracked Zephyr driver patch (`mpu6050.c`, `id == 0x72`), documented in `zero_blink/README.md`; ranges read back as ±2000 °/s and ±16 g (`GYRO_CONFIG` / `ACCEL_CONFIG` 0x18). 15 s at rest lying flat (`imu-20261209-233858-e02-rest`, local recording): `check_imu_static.py` +z 10.36 m/s² (tilt 5°), gyro 0.027/0.070/0.003 rad/s → FAIL as expected (E31). Still open: six-pose recording, saturation test.
  Status 2026-12-09 (tooling ready): `imu.c` reads back and logs WHO_AM_I and both ranges at boot (with E02); `tools/check_imu_static.py` evaluates a six-pose recording against the criteria above (on the two existing recordings: +z reads 10.39 m/s², gyro y 0.069–0.070 rad/s → FAIL, five poses missing); `overlays/imu_saturation_test.overlay` (±2 g / ±250 °/s) for the saturation check. How to run: `zero_blink/QUICKSTART.md`, section "IMU checks".
- [ ] **E02 – Set and read back DLPF and sample divider explicitly**
  The Zephyr driver does not set the DLPF, so the sensor currently runs at 8 kHz/(1+39). Target: DLPF on, i.e. 1 kHz base rate and divider 4, giving 200 Hz. The values are read back and logged at boot.
  Ref.: README "Responsibilities", CN-IO-01 · Done when: the readback values are correct and the cadence is measured.
  Status 2026-12-09 (implemented, device evidence pending): `smplrt-div = 4` in the overlay, `imu.c` writes `DLPF_CFG = 2` (≈ 94/98 Hz, chosen as proposal below the 100 Hz Nyquist limit; team confirmation of the bandwidth/latency trade-off open) and reads back `WHO_AM_I`, `SMPLRT_DIV`, `CONFIG`, `GYRO_CONFIG`, `ACCEL_CONFIG`; any mismatch with the devicetree stops the acquisition with an error. Builds without warnings for the WL-DEV board (Zephyr v4.4.0). **Device readback 2026-12-09:** `SMPLRT_DIV=4 CONFIG=0x02 (DLPF_CFG=2) … sensor rate 200 Hz`, no error; 15 s run with `control_stub.py`: 3,001 inputs, 0 missing, interval median 5.000 ms, p99 5.21 ms. The filter effect is not visible in the noise at these ranges (gyro spread ≈ 1 LSB with and without the DLPF), so the register readback is the evidence. Open: the sensor's output cadence (needs the data-ready INT, E03, or a logic analyzer; the polling firmware only measures its own timer).
- [ ] **E03 – Data-ready interrupt (GPIO4) as sampling boundary instead of `k_timer`**
  Note 2026-12-09: on the ESP32 WL-DEV board GPIO4 is SCL; INT is wired to IO41 there (`overlays/esp32_wl_dev.overlay`).
  `t0` is taken early in the ISR. Missed edges are counted and never invented. `IMU_SAMPLE_RATE_HZ` must also be 200.
  Ref.: F-02, T-03, CN-IO-04, CN-T-01 · Done when: one transaction per edge, period 5.000 ms, p99 deviation ≤ ±0.5 ms.
  Status 2026-12-10 (implemented, first device evidence): `imu.c` enables DATA_RDY (`INT_PIN_CFG` 0x00 = 50 µs active-high pulse, `INT_ENABLE` 0x01, read back at boot) and stamps `t0` first thing in its own GPIO ISR (`trace_start_at`); the driver trigger stays off. Edges the thread falls behind on become missed-boundary drops as before; edges the ISR never saw (interval > 1.5 periods) are only counted, no transaction is invented. Without `int-gpios` or with simulated data the `k_timer` path remains. WL-DEV, 10 s at rest over a phone hotspot: 1,948 consecutive pairs, interval median 4.966 ms, p99 deviation from the mean 23.5 µs, max. 62 µs, no missed boundaries, no unseen edges. **Finding:** the clone's own clock gives 201.36 Hz, not 200 Hz (period 4.966 ms, +0.7 %); this is within the ±0.5 ms criterion but means the stream rate follows the sensor oscillator, which the Pi clock mapping must not assume to be exactly 200 Hz. Open: longer run with the trace auditor, logic-analyzer check INT edge → `t0` (CN-T-07).
- [ ] **E04 – I²C error handling and failure records**
  Wait ≤ 2 ms, `sensor_read_failed` is traced, pause after 3 consecutive errors, no hanging in the ISR. Read errors and missed periods are reported as failure records, not only logged.
  Ref.: NF-15, F-06, CN-IO-05 · Done when: the test with disconnected SDA, NACK and a blocked bus passes.
- [ ] **E05 – Meet the read+encode budget (≤ 0.50 ms p99)**
  Profile reading and encoding separately (additional test point), use burst or FIFO reads, reduce float operations. Then agree with the network and Pi owners whether the M3 allocation changes.
  Ref.: OP-12, CN-T-02 · Done when: P1 → P2 has p99 ≤ 0.50 ms with the real MPU-6050, or there is a documented new budget decision.
  Finding 2026-12-09 (ESP32 WL-DEV, real sensor): read+encode max. 1,996 µs with every sample above 0.50 ms (3,000/3,000), the same with the firmware before E02 (max. 2,064 µs, 2,400/2,400, no failed connection attempts before the run), so it is the real I²C read, not E02 or E28. The earlier 451 µs were measured with simulated data.
  Stage profile 2026-12-10 (WL-DEV, data-ready INT, `IMU_PROFILE_SAMPLES` lines, 2 × 30 s): the Zephyr driver already reads all 14 data registers in **one** burst, so a "burst read" cannot shorten the transfer. Averages per sample, sensor API → own burst read (`IMU_DIRECT_BURST`, now default): wake (`t0` in the ISR → read start) 68 → 69 µs, I²C 465 → 451 µs, conversion 74 → **8 µs** (`float` instead of `sensor_value`/`double`, which are software arithmetic on the ESP32-S3), nanopb encoding 314 → 320 µs; sum ≈ 920 → 850 µs, still 100 % of the samples above 0.50 ms. Maxima of about 1.1 ms (wake) and 1.5 ms (I²C) are outliers, presumably Wi-Fi interrupts. **Consequence:** 14 bytes at 400 kHz (the MPU-6050 maximum) take ≈ 0.45 ms on the wire, so the M3 input allocation of 0.20 ms (and the 0.50 ms stage total) cannot be met with this sensor and bus; this needs the documented budget decision with the network and Pi owners. Remaining software lever: the encoding (≈ 0.32 ms for ≈ 140 bytes looks slow, not yet analysed).
- [ ] **E06 – Hardware threshold marker (motion detection)**
  Extend the Zephyr driver with motion detection, attribute the shared INT source, stamp `t_trigger` early, link to the first regular sample at or after the trigger. Ambiguous cases are reported as *unresolved*. The 200 Hz stream stays unchanged.
  Ref.: F-14, OP-02, CN-L-14, CN-T-10 · Done when: the marker is in the trace with its full transaction key and the INT → `t_trigger` latency distribution is measured.

## B. Feedback, actuation, safety

- [ ] **E07 – Drive the vibration motor (DFR0440)**
  PWM drive with local limits: default 100 ms, clamp at 200 ms, then ≥ 300 ms off, at most 2 s on per 10 s. Violations count as suppressions and are never executed late.
  Ref.: F-07, NF-09, CN-L-09, CN-IO-07 · Prerequisite: H01, H02 · Done when: the pulse duration is electrically correct to ±1 ms and the current stays below the limit.
- [ ] **E08 – `t1` as measured drive onset, measurement P7 → P8**
  For the motor, `t1` is the actual drive onset, not the command. Measured with the oscilloscope.
  Ref.: OP-09, OP-14, CN-T-03, CN-T-05 · Done when: P5 → P8 has p99 ≤ 1.50 ms and `t1 − t0` has p99 ≤ 40 ms (against the stub).
- [ ] **E09 – Implement `fault_output`**
  Fault indication on timeout and disconnect. Fault cues are traced as electrical output, the motor stays off. Fault and miss patterns are clearly distinguishable.
  Ref.: F-07, CN-L-08 (so far only partly) · Done when: CN-L-08 is fully E.
- [ ] **E10 – External LED (DFR0605): colours and brightness**
  Hit, miss and fault are distinguishable, brightness ≤ 25 %. The status LED shows the state and does not toggle at 200 Hz.
  Ref.: CN-IO-08 · Prerequisite: H01.
- [ ] **E11 – Watchdog and safe shutdown**
  Task-independent watchdog ≤ 250 ms, hardware gate for the motor. Outputs are off at power-up, reset, link loss and watchdog.
  Ref.: OP-06, F-21, NF-09, CN-IO-06, CN-T-12 · Done when: the motor is off ≤ 250 ms after a task stall and there is a new session after the reset.

- [ ] **E32 – Buzzer as an evaluation stand-in for the vibration motor**
  Passive 3.3 V buzzer on GPIO38 (LEDC PWM, `overlays/buzzer_gpio38.overlay` + `overlays/buzzer.conf`, `src/buzzer.c`): HIT 2.7 kHz, MISS 1.2 kHz for the cue duration (≤ 50 ms), FAULT silent. Started in the output thread before `t1`; the trace still reports the LED as output. Not a replacement for E07/E08 (motor limits, measured drive onset).
  Ref.: F-07, E07 · Done when: audible HIT/MISS tones with `tools/live_imu.py` on the device. Status 2026-12-10: built and flashed on WL-DEV, `Buzzer on ledc@60019000 channel 0` at boot, HIT/MISS cues applied (`CUE … t1-t0=6.5 ms`); audible check with a connected buzzer pending.

- [ ] **E33 – Scope the applied-cue-ID history to the peer/game session**
  `feedback.c` keeps the last 8 applied `cue_id`s across control sessions. A new Pi session (new game session, writer epoch) that starts its cue IDs at 1 again is suppressed as `cue_duplicate` (seen 2026-12-10 with `tools/live_imu.py` after a reconnect; the tool now starts its IDs at a time-based value). Check the contract's uniqueness scope of `cue_id` and clear or key the history by peer generation / game session.
  Ref.: F-07, NF-07 · Done when: a cue ID reused under a new game session actuates, a repeat within the same session is still suppressed.

## C. Energy

- [ ] **E12 – Fuel gauge and battery thresholds**
  Read the gauge at ≤ 2 Hz and fill `battery_millivolts` in the message.
  - Warning at ≤ 3.50 V for 1 s or SOC ≤ 20 %.
  - Pause at ≤ 3.30 V for 1 s, SOC ≤ 10 % or > 2 s without a reading.
  - Resume only manually, at ≥ 3.60 V and SOC > 20 %.

  Ref.: NF-09, NF-15, CN-L-13, CN-IO-10 · Prerequisite: H03.

## D. Control plane (TCP 41040) – needs the Pi counterpart or E18

- [x] **E13 – TCP control connection and `hello`/`hello_result`**
  Node state machine Boot → Connecting → Pairing → … as in M4 3.3. `Hello.receive_udp_port` replaces the fixed port 41001. The `run_id` comes from the control plane instead of zero bytes.
  Ref.: F-11, OP-07, CN-L-12. · Status: firmware implemented, tested on `native_sim` and on 2026-12-05 on the ESP32 against `tools/control_stub.py`; remaining checks in E26.
- [x] **E14 – Clock exchange (four timestamps) as responder**
  Receipt and response boundaries are stamped early. The ESP32 clock is never stepped.
  Ref.: F-15, README "Pi reference clock mapping". · Status: as E13; `C − B` on the ESP32 median 366 µs (323–773 µs).
- [x] **E15 – Install and acknowledge the association, re-pairing**
  `association_version` and `calibration_id` are filled. Re-pairing retires open pending entries and cancels cues before the ACK. A late answer for the old association must not actuate.
  Ref.: F-20, CN-L-12. · Status: as E13; re-pairing test with `--repair-at` passed (`ret=1`, no output).
- [x] **E16 – Heartbeat and `run_start`/`run_stop` instead of the BOOT button**
  Ref.: F-11, F-21, CN-IO-11 (so far only partly). · Status: as E13; heartbeat as a new message (ADR 0015, contract change → E25), link expiry measured at 1.00 s (native_sim).
- [x] **E17 – Validate `feedback_result` fully against the association**
  Checked: sender endpoint, game session, writer epoch, batch and event identity.
  Ref.: NF-07, README "Limitations" · Prerequisite: E13, E15. · Status: as E13; `--e17-negative` passed (4 of 4 rejected).

- [ ] **E25 – Review the heartbeat contract change (ADR 0015) and bring it to `main`**
  `documentation` branch `docs/controller-heartbeat-contract` @ `0465551`: `Heartbeat` message (envelope field 46), profile `control_stream_bodies`, S0 evidence regenerated (new schema hash `0f2b4639…`, profile hash `6c2ed7c2…`). Then check the copies in `zero_blink/proto/` against `main`; the Pi side must use byte-identical files.
  Ref.: NF-05, OP-07 · Done when: ADR 0015 accepted, branch merged, firmware copy identical.
- [x] **E26 – Test the control plane on the ESP32**
  Build the firmware for `esp32s3_zero` (so far only built for `native_sim`) and run it with `tools/control_stub.py` over Wi-Fi: hello with hashes, clock exchange (`C − B` on the ESP32), heartbeat with plausible CPU temperature and RSSI, `--repair-at`, `--e17-negative`, link loss (stop the stub) and reconnect, complete trace run (auditor `valid_trace: true`). The originally planned control-plane `run_id` in the trace batches moved to E20 after run 5.
  Ref.: E13–E17, CN-L-12 · Prerequisite: E25 (or the same contract version in stub and firmware) · Done when: all listed sequences pass on the device and the result is in the log.
  Status 2026-12-05: device run with `--repair-at 3 --e17-negative` passed (details in the log and in `evaluation/esp32s3-zero/README.md`, section "Control-plane device run"). Second run with the corrected stub also passed (HIT and MISS cues, clock exchange with µs resolution). Third run: reconnect without reset and abort during a run passed. Fourth run: 1 s expiry with `tools/silent_peer.py` passed (1,051 ms). Fifth run (trace): control plane fine, but the collector rejected 594 batches as `foreign_run` because the firmware wrote the control-plane `run_id` into the trace batches. Firmware corrected (trace `run_id` empty again, assigned by the collector). Sixth run (trace, corrected firmware): auditor `valid_trace: true` → **E26 done**. Follow-ups: E25 (contract), E28 (read+encode), E20 (run-scoped trace export).
- [ ] **E27 – Pi control service (TCP 41040) on the physics side**
  The counterpart to E13–E17 does not exist yet (physics engine). Until then `control_stub.py` (happy path) and E18 (fault injection) stand in.
  Ref.: F-11, F-15, F-20 · Note: outside the controller repository.

- [ ] **E28 – Investigate read+encode over budget after failed connection attempts** *(handed over to a colleague, status 2026-12-05)*
  In the third device run (2026-12-05), read+encode rose after a reconnect without reset from max. 451 µs (0 above 0.50 ms) to max. 542 µs, 257 of 420 samples above 0.50 ms (simulated data). About 27 failed connection attempts (`-116`) came before. In the fourth run (same boot session) still max. 545 µs, 365 of 580 samples above budget, so the effect lasts until a reset. Isolation on 2026-12-05 (runs A–C, see log): the cause is the **failed connection attempts** (`-116`, blocking `connect()` runs into the 3 s timeout without an answer), not the reconnect itself. The effect grows with the number of failures (2 → 0.4 %, 27 → ≈ 60 %, 38 → 56 %) and lasts until a reset. Without failed attempts 0 of 4,000 samples above budget, max. 456 µs.
  Handover – everything needed is in `evaluation/esp32s3-zero/README.md`, section "Read-and-encode isolation" with "Handover notes":
  - **Reproduce:** reset the controller with nothing listening on `APP_RECEIVER_IPV4`:41040; wait for about 30 `Control connect … failed (-116)` lines (one every 4 s), then start `tools/control_stub.py`. `over=X/Y` in the status lines rises in more than half of the samples. Control case: start the stub before releasing reset → `over` stays 0.
  - **Code:** `zero_blink/src/control.c` – `open_connection()` (blocking `zsock_connect()`, timeout from `CONFIG_NET_SOCKETS_CONNECT_TIMEOUT`, then `zsock_close()`) and the retry loop in `control_thread()` (`APP_CONTROL_RETRY_MS`); measurement in `zero_blink/src/imu.c` (IMU thread, priority 2, `t0` to end of encoding).
  - **Hypotheses:** TCP connections or timers/retransmissions that survive the connect timeout and wake higher-priority network threads; or net buffers/contexts that are not released. `-116` instead of an immediate `-ECONNREFUSED` suggests that the Windows host drops the SYN (firewall) while nothing listens.
  - **Diagnostics:** build with `CONFIG_THREAD_RUNTIME_STATS`, `CONFIG_SHELL`, `CONFIG_NET_SHELL`, `CONFIG_KERNEL_SHELL`; compare `net conn`, `net allocs`/`net mem` and `kernel thread list` before and after about 30 failed attempts.
  - **Possible fix (once the cause is known):** non-blocking `connect()` with an own timeout and explicit teardown; backoff of the retries (for example 1 s doubling to 30 s).
  Ref.: CN-T-02, OP-12, E05 · Done when: the cause is named and read+encode stays within budget after about 30 failed attempts (run B repeated: 0 of 2,000 above 0.50 ms), or there is a documented decision.

## E. Test infrastructure and measurements

- [ ] **E18 – Fault-injecting Pi stub and Pi control stub (TCP 41040)**
  The stub can delay (45–55 ms), lose and reorder packets, send a wrong session or controller, produce inconsistent commits and stay silent. It also covers hello, clock_exchange, association and heartbeat.
  Ref.: M4 chapter 6, CN-L-06, CN-L-12, CN-T-06.
- [ ] **E19 – Dedicated expiry test (CN-T-06) and pending-table-full test (CN-L-06)**
  Prerequisite: E18 · Done when: both tests have status E (executed) and pass.
- [ ] **E20 – Reliable trace export**
  When trace datagrams are lost over Wi-Fi, the losses are reported or the export is acknowledged. Ring capacity and export interval come from the run manifest. This includes run-scoped export: the trace `run_id` should be the control-plane `run_id`; trace-v1 then requires `event_seq` from 0 per run (the ring currently counts per boot session), and the collector must adopt that `run_id` as its active run (finding from E26, run 5).
  Ref.: OP-17, NF-04, NF-06.
- [ ] **E21 – Investigate and fix blocking `zsock_sendto()` (1.4–21 ms)**
  Ref.: OP-15, T-05.
- [ ] **E22 – Outstanding measurement runs**
  - CN-T-07: timestamp accuracy against the logic analyzer.
  - CN-T-08: observation overhead.
  - CN-T-11: RAM, stack (≥ 20 % headroom) and CPU.
  - OP-16: 1,000 s analyzer run together with a trace run under the same Wi-Fi conditions.

- [x] **E29 – Unit tests for the firmware modules and the tools**
  ztest suite on `native_sim` for `pending.c`, `motion_codec.c` and `control_codec.c` (`zero_blink/tests/firmware`), compiled unchanged against fakes for the ESP32 timer and the trace recorder; pytest suite for `control_stub.py --record`, `plot_imu.py` and `replay_imu.py` (`zero_blink/tools/tests`). How to run: `zero_blink/README.md`, section "Unit tests".
  Ref.: — · Done when: both suites run without hardware and pass. Not covered: `control.c`, `feedback.c`, `trace.c`, `imu.c`, `udp_sender.c` (threads, sockets, hardware).
- [x] **E30 – IMU recording and visualisation tools (evaluation only)**
  `control_stub.py --record` writes every `controller_input` to CSV; `plot_imu.py` plots a recording; `replay_imu.py` replays it as a racket moving in a 40 cm room (rest-based offset/bias calibration, zero-velocity updates). A visualisation for bring-up, not the Pi sensor fusion.
  Ref.: — · Done when: a recording of a known motion (lift, 90° pitch about x) is shown with the correct direction.
- [ ] **E31 – Decide where the static accelerometer offset and gyro bias are corrected**
  The clone reads ≈ +0.6 m/s² on z and ≈ 0.07 rad/s on gyro y at rest (E01). Options: per-device calibration on the Pi (fits the installed `calibration_id`), or a firmware offset written to the MPU-6050 offset registers at boot. The Pi owns fusion; the controller must not silently change the transmitted values without a contract decision.
  Ref.: E01, CN-IO-01/02 · Done when: the decision is documented and E01's acceptance criteria are met by the chosen path.

## F. Clean-up and pinning (S1 gate)

- [ ] **E23 – Move nanopb to the pinned contract version**
  Ref.: OP-10, NF-05.
- [ ] **E24 – Migrate the evaluation code to a clean node firmware**
  Own firmware directory in the controller repository, reproducible manifest (`west.yml`: Zephyr v4.4.0, HAL, nanopb, SDK) and build/flash instructions. This provides evidence for the open S1 checklist item in `documentation/docs/project-status.md`.
  Ref.: OP-11, S1 gate "bounded local acquisition and safe-output slice".

## Prerequisites (hardware support, no code)

- [ ] **H01** – Check the pin assignment of DFR0440, DFR0605, fuel gauge and test points on the ESP32-S3-Zero (strapping and USB pins). Ref.: OP-03
- [ ] **H02** – Measure start, running and stall current of the DFR0440, clarify PWM suitability for intensity. Ref.: OP-04
- [ ] **H03** – Check battery, regulator, charger and protection circuit for compatibility (charge tolerance 4.242 V against gauge range 4.2 V). Ref.: OP-05
- [ ] **H04** – Measure the Wi-Fi latency tail with four controllers and variant B (Pi hotspot). Ref.: OP-08

## Recommended order

E24 → E01 → E02 → E03 → E04 → E05 → E18 → E19 → E09 → E11 → (after H01–H03) E07, E08, E10, E12 → E13–E17 → E06 → E20–E23 → E22

---

## Log (completed items)

| ID | Date | Branch / commit | Evidence (test ID, run, result) |
| --- | --- | --- | --- |
| E13–E17 | 2026-12-05 | `motion-tennis-controller` branch `eval/esp32-control-plane` (worktree `motion-tennis-controller-control-plane`, base `3ff21fa`), not committed; contract: `documentation` `docs/controller-heartbeat-contract` @ `0465551` | Build `native_sim/native/64` (Zephyr v4.4.0, host sockets, stubs for Wi-Fi/LED/health) without warnings; against `tools/control_stub.py`: hello accepted (hashes match), 6 clock exchanges, 25 heartbeats, 601 inputs with `association_version` 1, 30 cues; `--e17-negative`: 4/4 rejected; `--repair-at 3`: association v2 installed, late v1 answer `ret=1` without output; silent peer: link closed after 1.00 s. `health.c` compiled separately against the Zephyr headers. Device test pending (E26). |
| E26 (part) | 2026-12-05 | Changes uncommitted in the controller checkout (`eval/esp32s3-zero`) and the documentation checkout (`task/control-plane`) | ESP32-S3-Zero, simulated IMU data, 200 Hz, Wi-Fi RSSI −48 dBm, `control_stub.py --repair-at 3 --e17-negative` on Windows: hello accepted (hashes `0f2b4639…`/`6c2ed7c2…`, UDP port 53392); association/resume/run_start within 23 ms; 2,000 transactions (603 v1, 1,397 v2), balance 99 responses + 1,891 local timeouts (unanswered by design) + 10 open, 0 drops; `tr − t0` median 4.3 ms, p95 7.2 ms, max. 14.3 ms, `t1 − t0` median 5.7 ms (89 of 99 cues evaluated, all `MISS`); read+encode max. 451 µs; E17 4/4 rejected (`rej=4`); re-pairing within 19 ms, late v1 answer (sample 603) `ret=1` without cue; 10 clock exchanges, `C − B` median 366 µs (323–773), delay median 9.9 ms, offset spread 1.8 ms; 41 heartbeats, 58–59 °C, `dropped=0`; after the stub ended Ready → Connecting with reconnect attempts. Stub fixes afterwards: `perf_counter_ns` instead of `monotonic` (Windows resolution 15.6 ms), HIT/MISS alternating. |
| E26 (part, run 2) | 2026-12-05 | as above, stub with `perf_counter_ns` and HIT/MISS alternation | Same options, RSSI −49 dBm, UDP port 36637: all 7 commands/associations acknowledged; stub received 1,998 of 2,000 inputs (2 UDP datagrams lost; 601 v1, 1,397 v2); 95 cues visible, 46 HIT / 49 MISS, `tr − t0` median 4.4 ms, p95 7.7 ms, max. 13.1 ms (one status line `rtt` 18.3 ms), `t1 − t0` median 5.8 ms; E17 4/4 rejected, regular answer for sample 600 rejected as `node not ready` while Suspended (`rej=5`), late v1 answer `ret=1`, no cue; 10 clock exchanges, `C − B` median 378 µs (352–499), delay median 10.6 ms (9.5–13.1), offset spread 1.9 ms; 41 heartbeats 58–59 °C, `dropped=0`; Ready → Connecting 0.5 s after the stub ended. |
| E26 (part, run 3) | 2026-12-05 | as above; the stub now prints statistics instead of a traceback on Ctrl+C | No reset after run 2: the controller retried every 4 s for about 110 s (≈ 27 × `-116`), then a new hello on the same boot session was accepted, association v1 installed again, resume/run_start 19 ms after hello_result, heartbeat sequence continues (#44); HIT/MISS cues `tr − t0` 4.1–6.8 ms; E17 negative test again 4/4 (`rej` 5 → 9). Stub aborted with Ctrl+C about 2 s after run_start: closed socket detected at once, Ready → Connecting, run stopped, association dropped, new connection attempts (1 s expiry not exercised). **Finding:** read+encode after the reconnect max. 537–542 µs, 257 of 420 samples above 0.50 ms (before max. 451 µs, 0 above budget) → E28. |
| E26 (part, run 4) | 2026-12-05 | as above; new tool `zero_blink/tools/silent_peer.py` (uncommitted) | 1 s expiry: no reset (boot session as run 3, UDP port 36637); peer accepts hello, association v1, resume, run_start, goes silent after 2 s with the connection open. The controller logs `No control frame for 1000 ms`, Ready → Connecting; the peer measures 1,051 ms from its last frame to the closed connection (window 1,000–1,150 ms) → PASS. While silent, 4 heartbeats and 603 inputs in total from the controller (unanswered → local timeouts). read+encode still max. 545 µs, 365 of 580 samples above 0.50 ms (E28). |
| E26 (part, run 5) | 2026-12-05 | as above | Trace run after reset (controller held in reset, then collector and stub started): control plane normal (hello, association v1, resume, run_start, 10 clock exchanges, 41 heartbeats, run_stop; stub 2,001 inputs; CPU 41 → 48 °C after cold start). **Finding:** collector `runE26` accepted only the first batch (`link_up` before run_start) and rejected 594 batches as `foreign_run`: after run_start the firmware wrote the control-plane `run_id` into the trace batches, while the collector expects its own. Firmware changed: trace `run_id` stays empty (`trace.c`), `controller_input` still carries the `run_id` from run_start; run-scoped trace export → E20. Trace run to be repeated. |
| E26 (run 6, completion) | 2026-12-05 | as above, `trace.c` with empty trace `run_id` (uncommitted) | Trace run after reset, `control_stub.py` without options, `trace_collector.py --check` (debug-units auditor); files `zero_blink/tools/traces/runE26.jsonl` and `runE26.collector.json`, collector run `run-20261205-213123`. Collector: 600 batches, 6,100 events, first sequence 0, no sequence/batch gaps, nothing rejected, no ring loss. Auditor: `valid_trace: true`, no errors; 2,000 transactions = 99 responses (49 hit, 50 miss) + 1,901 local timeouts + 0 drops, nothing pending at the end; `tr − t0` median 4.34 ms, p95 6.86 ms, p99 8.20 ms (target 30 ms, 0 exceedances); `t1 − t0` median 5.68 ms, p95 7.37 ms, p99 9.08 ms (target 40 ms, 0 exceedances), 0 suppressed cues. Stub without Pi processing → lower bound, not a T-01 result. |
| E01 (part) | 2026-12-09 | `motion-tennis-controller` branch `eval/wl-dev-bringup` @ `21c6ff2` | ESP32 WL-DEV 1.0.0, MPU-6050 breakout on I²C GPIO4/5, real sensor data, `control_stub.py --record`: three 20 s recordings, 4,001–4,005 samples each, 0 missing, 0 saturated, interval median 5.00 ms, p99 5.09–5.17 ms, max. 6.12 ms. Rest: \|a\| median 10.39–10.40 m/s² lying flat; fitted offset z +0.585/+0.601 m/s²; gyro bias y 0.069–0.070 rad/s. Acceptance criteria not met yet (see E01, E31). |
| E29 | 2026-12-09 | `eval/wl-dev-bringup` @ `2583c72` | `west twister -T zero_blink/tests/firmware -p native_sim`: 37 of 37 passed (pending 9, motion_codec 15, control_codec 13), no build warnings; `pytest zero_blink/tools/tests`: 21 passed. The tests found a too strong calibration damping in `replay_imu.py` (offset of a pose held 1 s 20 % too small), fixed. |
| E30 | 2026-12-09 | `eval/wl-dev-bringup` @ `21c6ff2`, `2583c72` | Recording `imu-20261209-223654`: board lifted (≈ +11 cm shown), turned 90° about sensor x (head up), turned back and put down; replay shows the head up and the lift upwards after the axis (`--forward -y`) and offset calibration fixes. Synthetic regression tests in `tools/tests/test_replay_imu.py`. |
| E01 (part), E02 (part) | 2026-12-09 | `eval/wl-dev-bringup` (commit after `6e220e3`) | Flashed on the ESP32 WL-DEV board, Zephyr v4.4.0 with the local 0x72 driver patch. Boot: `IMU readback: WHO_AM_I=0x72 SMPLRT_DIV=4 CONFIG=0x02 (DLPF_CFG=2) GYRO_CONFIG=0x18 (+-2000 dps) ACCEL_CONFIG=0x18 (+-16 g) -> sensor rate 200 Hz`. `control_stub.py --duration 15 --record`, board at rest: hello accepted, association v1, run_start/run_stop acknowledged, 3,001 inputs, 0 missing, 0 saturated, interval median 5.000 ms, p99 5.21 ms, max. 6.06 ms; rest mean a = (0.91, 0.04, 10.36) m/s², gyro (0.027, 0.070, 0.003) rad/s. read+encode max. 1,996 µs, 3,000/3,000 above 0.50 ms; comparison run with the previous firmware (no DLPF, divider 39): max. 2,064 µs, 2,400/2,400 → E05. |
| E28 (isolation, open) | 2026-12-05 | Firmware as E26 run 6 | Run A: fresh boot, 2 failed attempts before the stub → 8 of 2,000 samples above 0.50 ms (≈ once per second), max. 677 µs. Run B: same boot, 38 failed attempts over ≈ 2.5 min, then reconnect → 1,122 of 2,000 (56 %) from the first samples on. Run C: fresh boot with the stub already listening (0 failed attempts), then reconnect within 3.3 s (0 failed attempts) → 0 of 2,000 and 0 of 2,000, max. 456 µs. Result: failed `connect()` attempts cause the overrun, in proportion to their number and until a reset; the reconnect itself does not. Mechanism in the network stack still open. |
| E03 (part) | 2026-12-10 | `eval/buzzer-live-viewer` (base `2af69c9`, uncommitted) | ESP32 WL-DEV, INT on IO41, Zephyr v4.4.0 with the local 0x72 driver patch, phone hotspot. Boot: `IMU INT readback: INT_PIN_CFG=0x00 INT_ENABLE=0x01`. `control_stub.py --duration 10 --record` at rest: 1,948 consecutive pairs, `t0` interval median 4.966 ms, p99 deviation from the mean 23.5 µs (timer before: p99 interval 5.21 ms), max. 62 µs, 0 missed boundaries, 0 unseen edges; sensor rate 201.36 Hz (clone oscillator +0.7 %). Builds without warnings: WL-DEV + buzzer, ESP32-S3-Zero default, no `int-gpios` (timer path). |
| E32 (part), live tool | 2026-12-10 | as above | New `tools/live_imu.py` (real-time racket view, space = HIT, m = MISS). **Finding (late cues):** over the phone hotspot with the laptop on battery (Wi-Fi power saving "Medium" on DC) the PC received the samples in bursts (58 % within 0.5 ms of the previous one, gaps up to 563 ms); answers to such stale samples reached the controller after the 50 ms expiry and were discarded as `late` (`control_stub.py` run: 50 of 98 cues applied, 38 late, 8 unknown transaction). The tool now runs the network side in its own process, answers only samples at most `--fresh-ms` (20 ms) above the fastest delay of the last 10 s, reads each cue's fate from the trace stream (UDP 41030) and repeats a discarded cue on a newer sample (`--retries`, a new answer, not a retransmission). Headless run with 30 key presses: 30 of 30 applied on the first attempt. Remedy for the link itself and symptoms: `zero_blink/README.md`, Troubleshooting. Measurements with `control_stub.py` over such a link remain affected. |
| E05 (profile) | 2026-12-10 | `eval/buzzer-live-viewer` (uncommitted) | WL-DEV, INT on IO41, buzzer build, 30 s `control_stub.py` runs per variant, `Profile 1000 samples` console lines. Variant A (`-DEXTRA_CFLAGS=-DIMU_DIRECT_BURST=0`, sensor API): wake 67–70/439–1,109 µs (avg/max), I²C 462–467/784–1,475, conversion 74/82–136, encoding 313–314/366–511; read+encode max. 2,186 µs, 6,060/6,060 above 0.50 ms. Variant B (direct 14-byte burst, `float`): wake 68–74/597–1,130, I²C 449–453/861–1,538, conversion 8/14–15, encoding 318–321/373–1,203; read+encode max. 2,481 µs, 6,040/6,040 above 0.50 ms. Both builds without warnings. |
| E33 (finding) | 2026-12-10 | as above | Same live-tool run before the fix: 2 of 30 cues suppressed as `cue_duplicate` because a new stub session restarted its cue IDs at 1 while the controller kept the applied IDs of the previous session; tool-side workaround (time-based start ID), firmware item E33 open. |
