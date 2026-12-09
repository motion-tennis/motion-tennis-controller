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
