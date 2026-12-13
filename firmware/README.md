# Firmware (ESP32)

PlatformIO project for the ESP32 that drives the six ESCs through a PCA9685 PWM board, reads the depth sensor and the IMU, and in stage 6 holds depth and heading.

## Stages

The course builds the firmware up in stages; each is a complete program. `src/main.cpp` is stage 5, stage 6 has its own build target.

| File | Purpose |
|---|---|
| `0_PCA9685OutputCheck.cpp` | test one output (f/r/n) |
| `1_ThrusterTrimAdjust.cpp` | find the neutral value of an ESC in ticks (+/−/p) |
| `2_ThrusterChannelMapping.cpp` | run each thruster alone (1 to 6, 0 = stop) |
| `3_ThrusterMotionMatrix.cpp` | test whole motions (F/B/L/R/Q/E/U/D, I1 to I6 invert) |
| `4_RemoteControl.cpp` | live control `C,surge,sway,yaw,heave` (−1000 to 1000), `STOP`, 500 ms watchdog |
| `5_RemoteControlSensors.cpp` = `src/main.cpp` | stage 4 plus sensors: I²C scan at start, MS5837 depth (model picked by plausible pressure, zero at the surface), MPU6050 attitude, a `SENS` line every 200 ms, `ZERO`, `SCAN`; directions, `GAIN`, `TGAIN` changeable at runtime and stored in flash |
| `6_Autonomy.cpp` | stage 5 plus depth and heading hold (PID at 50 Hz), complementary filter at a fixed 200 Hz, non-blocking pressure reads at 20 Hz, optional raw stream in the course format (`I2CSTART`) for the SLAM lab scripts. Used in the pool from 9 December 2026 |

The control core (PID, thrust curve, deadband compensation, safety limits) is in `include/rov_control.h`. Calibration, directions and mixer of stage 6 are identical to stage 5; the host tests compare the PWM ticks of both.

## Protocol (stage 6, 115200 baud, one command per line)

| Command | Effect |
|---|---|
| `C,surge,sway,yaw,heave` | drive, each −1000 to 1000; surge + forward, sway + right, yaw + clockwise, heave + up |
| `STOP` | all neutral, holds off |
| `HOLD`, `HOLD,D,1[,m]`, `HOLD,D,0`, `HOLD,Y,1[,deg]`, `HOLD,Y,0`, `HOLD,0` | show, set and clear depth and heading hold (current value or a target) |
| `PID`, `PID,D,kp,ki,kd`, `PID,Y,kp,ki,kd` | controller gains, stored |
| `EXPO,D\|Y,value`, `DBC,D\|Y,value` | thrust curve and deadband compensation |
| `YAWCAL`, `YSIGN,1\|-1` | measure or set the sign of the yaw axis (in the water) |
| `RATE,hz` | `SENS` lines per second (1 to 50) |
| `DIRS`, `DIR,n,±1`, `GAIN[,above,below]`, `TGAIN[,n,above,below]`, `DIRRESET` | directions and thrust compensation |
| `SERVO,7,us` | gripper servo |
| `ZERO`, `SCAN`, `STATUS`, `VERSION` | zero depth and gyro, I²C scan, PWM state, firmware version |
| `I2CSTART`, `I2CSTOP`, `I2CSCAN` | raw sensor stream in the course format |

Safety: without a command for 500 ms all thrusters go neutral. Heading hold switches off when the error stays above 45° for 3 s, depth hold when it stays above 0.6 m for 8 s. The depth sensor is initialised once at power-on; if it was unplugged, power-cycle the vehicle.

## Build and flash

```bash
cd firmware
pio run                                              # stage 5 (src/main.cpp)
pio run -e stage6                                    # stage 6
pio run -e stage6 -t upload --upload-port /dev/cu.usbserial-XXX   # over USB
pio device monitor                                   # 115200 baud; close it before the next upload
```

The build and library folders are outside the repository (`~/.pio-build/ROV_ESP32`, see `platformio.ini`), because builds inside iCloud Drive take minutes. With the ESP32 in the box, flash through the Pi: `bash pi/flash_via_pi.sh --stage 6` ([docs/OPERATIONS.md](../docs/OPERATIONS.md#flashing-the-esp32-through-the-pi)). Flashing erases the stored values; the values found at the pool are the defaults in the code of both stage 5 and stage 6.

## Host tests

```bash
bash firmware/test_host/run_tests.sh
```

1. `sim_holds.cpp`: the control core against 72 simulated vehicle variants (mass, drag, thrust asymmetry, deadband, sensor noise). Reports overshoot, settling time and residual error.
2. `fw_test.cpp`: stage 5 and stage 6 against simulated hardware (stubs in `test_host/stub/` for Arduino, Wire, the PWM board and Preferences), then a line-by-line comparison: stage 6 drives the thrusters exactly like stage 5.
3. `check_raw_stream.py`: the raw stream of stage 6 decoded the way the unchanged course script expects it.

Needs `clang++` and the MS5837 library, which PlatformIO downloads on the first build.
