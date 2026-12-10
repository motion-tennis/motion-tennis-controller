# zero_blink quickstart

Everyday commands for the controller evaluation on the ESP32 WL-DEV board. Background, build and
flash instructions are in [README.md](README.md).

Commands with relative paths (`tools/…`) are run from the `zero_blink` directory:

```bash
cd ~/dev/hgb/drs/motion-tennis-controller/evaluation/esp32s3-zero/zero_blink
```

All Python tools use the Python of the Zephyr workspace venv (`~/zephyrproject/.venv`), which has
matplotlib, numpy, protobuf and grpcio-tools installed.

## Start the tools (Pi simulation)

`control_stub.py` plays the Pi side: it accepts the controller's connection (TCP 41040), installs the
association, starts a run, receives the IMU samples (UDP 41000) and answers every 20th sample with a
fixed HIT/MISS feedback. It is a test counterpart, not the Pi physics. Start it first, then power or
reset the board.

```bash
~/zephyrproject/.venv/bin/python tools/control_stub.py --duration 10
```

## Start the Pi simulation with recording

Same as above, and every received sample is written to a CSV file in `tools/recordings/` (ignored by
git). The file name carries date and time. Keep the board still for about a second at the start and
briefly between moves; the replay uses these rest periods for calibration. At the end the stub prints
`Recorded N inputs to …`.

```bash
~/zephyrproject/.venv/bin/python ~/dev/hgb/drs/motion-tennis-controller/evaluation/esp32s3-zero/zero_blink/tools/control_stub.py --duration 20 --record ~/dev/hgb/drs/motion-tennis-controller/evaluation/esp32s3-zero/zero_blink/tools/recordings/imu-$(date +%Y%m%d-%H%M%S).csv
```

## Live view with manual HIT/MISS cues

`live_imu.py` plays the Pi side like `control_stub.py`, but shows the racket orientation and the last
5 s of sensor data in real time and sends a cue only on a key press: **space** = HIT, **m** = MISS,
**c** = recalibrate (hold the board still), **q** = quit. The plot window needs the keyboard focus.
Start it any time (it waits for the controller's next connection, also after a reset); the first
second after the stream starts calibrates the gyro bias, so keep the board still. The run does not
stop on its own.

The status shows each cue's fate from the controller trace (`applied` with `t1-t0`, or `late`,
`cue_expired`, …); a discarded cue is sent again on a newer fresh sample (`--retries`, default 2).
If many cues are `late` or `not sent`, the PC receives the samples in bursts: on a laptop running
on battery disable the Wi-Fi power saving or use mains power (see README, Troubleshooting).

```bash
~/zephyrproject/.venv/bin/python tools/live_imu.py
```

## Buzzer as motor stand-in

Passive 3.3 V buzzer: + to GPIO38 (WL-DEV header IO38), − to GND. HIT cues play 2.7 kHz, MISS cues
1.2 kHz for the cue duration (at most 50 ms). A piezo buzzer can be connected directly; a magnetic
(coil) buzzer needs a transistor and a flyback diode. Build for the WL-DEV board with both overlays
and the Kconfig fragment:

```bash
west build -p -b esp32s3_zero/esp32s3/procpu $E/zero_blink -d build/zero_blink_buzzer -- -DBOARD_ROOT=$E/board "-DEXTRA_DTC_OVERLAY_FILE=$E/zero_blink/overlays/esp32_wl_dev.overlay;$E/zero_blink/overlays/buzzer_gpio38.overlay" -DEXTRA_CONF_FILE=$E/zero_blink/overlays/buzzer.conf
west flash -d build/zero_blink_buzzer
```

The console shows `Buzzer on ledc@60019000 channel 0 …` after a reset.

## Visualise a recording (animation plus data)

Opens a window with the racket moving in a 40 cm room and the sensor data with a moving time cursor.
Replace the file name with your recording (`ls tools/recordings/`). Options: `--speed 0.5` (slower),
`--save racket.mp4` (video file instead of a window), `--forward` (racket axis, default `-y`),
`--no-translation` (rotation only).

```bash
~/zephyrproject/.venv/bin/python tools/replay_imu.py tools/recordings/imu-20261209-231440.csv
```

## Plot the IMU CSV data (image with the plots)

Specific force, angular velocity and sampling interval over time; the title shows missing and
saturated samples. Saves a PNG next to the CSV; `--show` also opens a window.

```bash
~/zephyrproject/.venv/bin/python tools/plot_imu.py tools/recordings/imu-20261209-231440.csv --show
```

## IMU checks (TODO E01 and E02)

The firmware is built in the Zephyr v4.4.0 workspace `~/zephyrproject-v4.4`. Normal build and flash
for the WL-DEV board:

```bash
source ~/zephyrproject/.venv/bin/activate
export ZEPHYR_BASE=~/zephyrproject-v4.4/zephyr
E=~/dev/hgb/drs/motion-tennis-controller/evaluation/esp32s3-zero
cd ~/zephyrproject-v4.4
west build -p -b esp32s3_zero/esp32s3/procpu $E/zero_blink -d build/zero_blink -- -DBOARD_ROOT=$E/board -DEXTRA_DTC_OVERLAY_FILE=$E/zero_blink/overlays/esp32_wl_dev.overlay
west flash -d build/zero_blink
```

1. **Register readback (E01, E02, E03):** after a reset the console shows one `IMU readback:` line with
   `WHO_AM_I`, `SMPLRT_DIV=4`, `DLPF_CFG=2`, the ranges and `sensor rate 200 Hz`, then
   `IMU INT readback: INT_PIN_CFG=0x00 INT_ENABLE=0x01` and `Sampling boundary: MPU-6050 data-ready
   INT`. An `<err>` line means the configuration was not verified and no samples are sent;
   `No data-ready edge for 50 ms` during a run means the INT line (IO41 on WL-DEV) is not connected.
2. **Static six-pose test (E01):** record (see above) and hold the board still for at least 3 s in
   each of six poses: lying flat face up and face down, and on each of its four edges. Move it
   between the poses. Then:

   ```bash
   ~/zephyrproject/.venv/bin/python tools/check_imu_static.py tools/recordings/<file>.csv
   ```

   It lists every rest period with its pose, the gravity axis reading and the gyro bias, and ends
   with `PASS`, `FAIL` or `INCOMPLETE` (missing poses).
3. **Saturation (E01):** build with the narrow test ranges, then shake the board hard: the console
   status lines must show `SAT`, a recording must contain `saturated` = 1 and `plot_imu.py` must
   count saturated samples. Flash the normal build afterwards.

   ```bash
   west build -p -b esp32s3_zero/esp32s3/procpu $E/zero_blink -d build/zero_blink_sat -- -DBOARD_ROOT=$E/board "-DEXTRA_DTC_OVERLAY_FILE=$E/zero_blink/overlays/esp32_wl_dev.overlay;$E/zero_blink/overlays/imu_saturation_test.overlay"
   west flash -d build/zero_blink_sat
   ```

## Show the ESP32 console continuously

Wi-Fi status and one status line per sample. The port may be `/dev/ttyACM0` or `/dev/ttyACM1`
(`ls /dev/ttyACM*`).

```bash
python -m serial.tools.miniterm --exit-char 24 /dev/ttyACM1 115200   # quit with Ctrl+X
```

## Run the firmware unit tests (native_sim, no ESP32 needed)

ztest suite for `pending.c`, `motion_codec.c` and `control_codec.c`, built for the host and run there.
Expected: `SUITE PASS - 100.00%` for `control_codec`, `motion_codec` and `pending`.

```bash
source ~/zephyrproject/.venv/bin/activate
export ZEPHYR_BASE=~/zephyrproject/zephyr
E=~/dev/hgb/drs/motion-tennis-controller/evaluation/esp32s3-zero
west build -p -b native_sim $E/zero_blink/tests/firmware -d ~/zephyrproject/build/zero_blink_tests
~/zephyrproject/build/zero_blink_tests/zephyr/zephyr.exe
```

## Run the unit tests for the tools

pytest suite for `control_stub.py --record`, `plot_imu.py` and `replay_imu.py`. Expected: `21 passed`.

```bash
cd ~/dev/hgb/drs/motion-tennis-controller/evaluation/esp32s3-zero/zero_blink
~/zephyrproject/.venv/bin/python -m pytest tools/tests -v
```

The same suite from any directory:

```bash
E=~/dev/hgb/drs/motion-tennis-controller/evaluation/esp32s3-zero
~/zephyrproject/.venv/bin/python -m pytest $E/zero_blink/tools/tests -v
```
