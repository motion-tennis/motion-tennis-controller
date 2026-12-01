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

## Device measurements (2026-12-01)

One ESP32-S3-Zero with simulated IMU data, Wi-Fi to a Windows laptop running `udp_receiver.py` (immediate `feedback_result` replies instead of the Pi) and `trace_collector.py`; traces checked with the debug-units auditor and plotted with `plot_trace.py`. The receiver answers without Pi queueing, fusion, ball query or commit, so these values are a lower bound for the network and controller share, not a T-01 result.

| Run | Transactions | `tr - t0` median / p95 / p99 / max | Local timeouts | Trace |
| --- | --- | --- | --- | --- |
| 10 Hz, 51 s | 509 (410 responses, 71 timeouts, 28 drops) | 5.0 / 6.9 / 7.9 / 8.6 ms | 71, mainly before the receiver ran | Complete; auditor `valid_trace: true` |
| 200 Hz, about 220 s, steady state after the receiver started | 43,314 | 6.1 / 8.2 / 9.7 / 49.9 ms (p99.9 19.0 ms, 19 above 30 ms) | 98 (0.23 %), one burst at about 108 s | Incomplete: the collector started after the controller, so event sequence 0–1159 was never received |

Eligible LED cues: 2 at 10 Hz and 18 at 200 Hz, `t1 - t0` median 6.75 and 7.2 ms. Findings and the changes made after these runs, not yet re-measured:

- **Sampling cadence:** at 200 Hz the interval between transaction starts spread from about 2.5 to 8 ms as soon as responses arrived (mean still 5.00 ms), because the feedback threads had a higher priority than the IMU thread. The IMU thread now has the highest application priority.
- **Start-up loss:** before the Wi-Fi connection the trace ring overflowed (1,701 records) and every sample was dropped as `no_network`. Sampling now starts once Wi-Fi is connected. Start the collector and receiver before resetting the controller.
- **Time resolution:** all timestamps were multiples of 100 µs (Zephyr tick rate). Timestamps now use the 64-bit ESP32-S3 system timer with 1 µs resolution.

## Known deviations from the controller contract

These are test simplifications to be resolved in the clean firmware, not contract changes:

- Timer-driven polling instead of the MPU-6050 data-ready interrupt; `t0` is the timer wake-up and the DLPF/divider are not read back.
- No `hello`, association, calibration or clock exchange; `run_id`, `association_version`, `calibration_id` and `battery_millivolts` are placeholders.
- The return path checks transaction, session, expiry and `committed`, but not the game session, writer epoch, batch or association; the controller receive port 41001 is fixed instead of being announced in `Hello.receive_udp_port`.
- The LED stands in for the vibration motor; `t1` is the LED write, not a measured drive onset.
- Trace export implements the proposed live wire encoding (documentation ADR 0013); no `fault_output`, no run manifest, fixed ring capacity and export delay, collector-assigned `run_id`. The BOOT button stands in for `run_stop`/`run_start`.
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
