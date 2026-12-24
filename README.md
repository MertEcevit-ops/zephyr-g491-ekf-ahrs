# zephyr-g491-ekf-ahrs

Attitude estimation (roll, pitch, yaw) on an STM32 **NUCLEO-G491RE** with **Zephyr RTOS**. An extended Kalman filter
fuses the accelerometer, gyroscope and magnetometer of a SparkFun 9DoF board and streams the result over the
ST-LINK serial port.

**Status:** the filter runs on the board and estimates roll and pitch. **Yaw is not usable yet:** the magnetometer has
not been calibrated, so the firmware leaves it out on purpose and yaw drifts slowly with the gyroscope.

## What is inside

- **Sensors on one SPI bus:** ISM330DHCX (accelerometer + gyroscope, Zephyr's driver) and MMC5983MA (magnetometer, own
  driver in [`app/drivers/sensor/mmc5983ma`](app/drivers/sensor/mmc5983ma)).
- **Sampling from the sensor's own data-ready interrupt**, not from a timer. Each step uses the measured time since the
  last sample.
- **EKF** in single precision with CMSIS-DSP: quaternion and gyroscope bias, checks that reject bad accelerometer and
  magnetometer samples ([`app/src/ekf`](app/src/ekf)).
- **No heap.** Three threads (sensor, fusion, telemetry) exchange data through fixed-size queues.

```
data-ready interrupt -> sensor thread -> fusion thread (EKF) -> telemetry / shell on the serial port
```

## Wiring

The sensor board runs on **3.3 V only**; 5 V destroys it. Leave its Qwiic connectors empty.

| Signal | SparkFun pin | Nucleo pin |
|---|---|---|
| SCK | SCL | D13 (PA5) |
| MOSI | SDA | D11 (PA7) |
| MISO | POCI | D12 (PA6) |
| CS, accelerometer/gyroscope | ACS | D10 (PB6) |
| CS, magnetometer | MCS | D9 (PC7) |
| data ready | INT1 | D2 (PA10) |
| magnetometer interrupt (diagnostics only) | MINT | D7 (PA8) |
| 3V3, GND | 3V3, GND | 3V3, GND |

Jumper settings and the reasons behind the pin choice are in [`HARDWARE_MAP.md`](SPECS/DOCS/HARDWARE_MAP.md).

## Build, flash, read

Needs a Zephyr workspace (developed with commit `8076e9d493a`, version 4.4.99, SDK 1.0.1).

```sh
source ~/zephyrproject/.venv/bin/activate
export ZEPHYR_BASE=~/zephyrproject/zephyr

west build -b nucleo_g491re app
west flash
```

The image takes 92.5 KB of flash (18 %) and 23.7 KB of RAM (21 %).

The board then streams on the serial port at 115200 baud, 20 records per second. The same port has a shell:
`telemetry mode raw|sensor|fusion|off`, `telemetry rate 1..50`, `ekf stats`, `ekf align`. To record a CSV file:

```sh
python tools/capture.py --type T --duration 30 --out run.csv
```

Unit tests run on the PC, without a board:

```sh
west twister -T app/tests -p native_sim/native
```

## Test status

| Phase | State |
|---|---|
| 0: jumper and wiring measurements | not recorded yet |
| 1: SPI bus and sensor IDs | **passed**, including 100,000 bus cycles without an error |
| 2: raw data and timing | **open:** 62,400 samples without a loss; timing test to be repeated, manual motion and calibration tests not run |
| 3: EKF math, on the PC and in QEMU | **passed** |
| 4: moving tests on the board | not started |

Details and logs: [`docs/evidence`](docs/evidence/README.md).

**Something I learned here:** the sensor is set to 104 Hz but this chip really samples at about 111 Hz. Its internal
oscillator runs 6.75 % fast, and it reports that itself in a register. The timing test failed at first because it
expected the nominal rate; it now computes the expected period from that register, and has to be run again.

## Next steps

1. Repeat the timing test (T-RAW-07) and run the manual motion tests.
2. Calibrate the magnetometer away from metal and the PC, so yaw becomes usable.
3. Calibrate the accelerometer on six faces.
4. Start the moving tests of phase 4.

## Documents (in Turkish)

[`PROJECT_SPEC.md`](SPECS/PROJECT_SPEC.md) (architecture and rules) · [`MATH_SPEC.md`](SPECS/DOCS/MATH_SPEC.md)
(filter equations) · [`HARDWARE_MAP.md`](SPECS/DOCS/HARDWARE_MAP.md) ·
[`MMC5983MA_SPEC.md`](SPECS/DOCS/MMC5983MA_SPEC.md) · [`TEST_PLAN.md`](SPECS/DOCS/TEST_PLAN.md)

License: GPL-3.0, see [LICENSE](LICENSE).
