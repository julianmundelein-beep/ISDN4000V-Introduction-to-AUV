# Pool operation

Everything needed to set the vehicle up, drive it and fix it at the pool. Commands run from the repository root on the laptop, with `python3.13` (the Python that has `pygame`).

Contents: [Tether and network](#tether-and-network) · [Setting up the Pi](#setting-up-the-pi-once) · [At the pool](#at-the-pool) · [Calibration](#calibration) · [Fixing directions and thrust](#fixing-directions-and-thrust-at-the-pool) · [Flashing](#flashing-the-esp32-through-the-pi) · [Depth and heading hold](#depth-and-heading-hold) · [Pre-dive check](#pre-dive-check) · [Foxglove](#foxglove) · [Tag test with the display](#tag-test-with-the-display) · [Troubleshooting](#troubleshooting)

## Tether and network

The ESP32 is on USB at the Pi, the Pi on an Ethernet cable through the tether to a USB LAN adapter on the laptop. Pi user: `pi`.

| Device | Address on the tether |
|---|---|
| Raspberry Pi | **192.168.2.2**, fixed after `pi/setup_pi.sh`; also `raspberrypi.local` over IPv6 |
| Laptop | **192.168.2.10**, mask 255.255.255.0, set by hand on the USB LAN adapter (macOS: System Settings → Network → adapter → Details → TCP/IP) |

No internet is needed at the pool. A VPN that blocks IPv6 also blocks `raspberrypi.local`; the fixed IPv4 address works with it. `setup_pi.sh` itself needs `raspberrypi.local`, so run it with the VPN off.

## Setting up the Pi (once)

```bash
bash pi/setup_pi.sh               # asks twice for the Pi password
bash pi/setup_pi.sh 192.168.2.2   # later runs, once the fixed IP is set
```

Copies `pi/joystick_pi.py` to the Pi, installs the service `rov-bridge` (starts at boot, restarts when the ESP32 is missing or the bridge crashes) and gives `eth0` the fixed address 192.168.2.2 (`pi/60-rov-eth0.yaml`).

For the camera: `bash camera/run_bench_pi.sh` creates the Python environment `~/yolo-lab/venv` on the Pi without internet (packages are downloaded on the laptop and copied over). Optionally `bash camera/setup_vision_service.sh` makes the camera server a service that starts at boot. See [camera/README.md](../camera/README.md).

## At the pool

1. Laptop LAN adapter on 192.168.2.10. If nothing answers: VPN off.
2. Tether to the box, power the Pi and ESP32, wait about a minute for the Pi to boot; the bridge starts by itself.
3. `ping -c 2 192.168.2.2`
4. Camera: `bash camera/live_view.sh --vision` (asks for the Pi password, opens the live image in the browser).
5. Driving: `python3.13 laptop/joystick_pc.py --host 192.168.2.2` (gamepad, Start = arm) or `python3.13 laptop/keyboard_pi.py --host 192.168.2.2` (keyboard). The window shows "connected" and the sensor values.
6. At the surface, hold still and press **Z**: zero depth and gyro. Fixed depths in `autonomie.json` only hold with this zero.
7. Cable off or program closed: the Pi sends `STOP` after 0.3 s, the ESP32 also stops on its own after 0.5 s.

Gamepad (Logitech F310 in D mode): left stick surge and sway, right stick yaw and heave, Start arm, Back disarm, LB depth hold, RB heading hold, LT/RT open/close the gripper (hold), X depth hold at ball height of the rack. Keyboard: WASD, QE, RF, space = stop. All keys of the control program are listed at the top of `laptop/joystick_pc.py`.

The bridge accepts **one connection at a time**: close the control program before `rov_cmd.py`, `predive_check.py` or the simulator with `--rov`.

## Calibration

Neutral values from 10 October 2026; channel map and directions from the pool test on 9 December 2026, after rewiring.

| Thruster | Position | PCA9685 channel | Neutral (µs) | Direction | TGAIN above/below neutral |
|---|---|---:|---:|---:|---:|
| T1 | front left | 9 (S2) | 1646 | −1 | 100/100 |
| T2 | front right | 8 (S1) | 1650 | +1 | 100/100 |
| T3 | rear left | 11 (S4) | 1641 | +1 | 100/100 |
| T4 | rear right | 10 (S3) | 1636 | +1 | 100/100 |
| T5 | top left | 13 (S6) | 1646 | +1 | 100/100 |
| T6 | top right | 12 (S5) | 1641 | −1 | 100/100 |

GAIN 120/120. Left and right as seen from the vehicle looking forward. The neutral value and direction belong to the ESC on a channel, not to the thruster number. T5 and T6 are mounted swapped, hence the swapped channels. These values are the defaults in stage 5 and stage 6; `laptop/predive_check.py` checks that they are active in the ESP32.

**Not in the code, set again after every flash:** the yaw sign, `python3.13 laptop/rov_cmd.py YSIGN,-1` (`YAWCAL` measured +1 on 9 December, with which heading hold ran away). After flashing, switch the main power off and on once, otherwise thrusters and gripper do not respond. Gripper servo on output S7: 500 µs fully open, 1200 µs ball enclosed.

## Fixing directions and thrust at the pool

Close the control program first, then:

```bash
python3.13 laptop/rov_cmd.py DIRS          # current directions T1..T6
python3.13 laptop/rov_cmd.py DIR,6,+1      # set T6 to +1 or -1, stored in the ESP32
python3.13 laptop/rov_cmd.py GAIN          # shows the current value
python3.13 laptop/rov_cmd.py GAIN,100,120  # thrust above/below neutral in percent (50 to 200)
python3.13 laptop/rov_cmd.py TGAIN,3,100,125   # one thruster weaker on one side
```

- **Drifts sideways when driving forward** (propellers weaker in one direction): adjust `GAIN`. If it gets worse, swap the two numbers. Reference: a Blue Robotics T200 gives about 76 to 79 % of its forward thrust in reverse (3.71 vs 2.92 kgf at 12 V), so roughly 125 to 130 % on the weak side.
- **Turns when driving forward or sideways:** one thruster is weaker; adjust `TGAIN`. Diagnosis: if diagonals run straight but forward or sideways turns, T2 and T3 differ (a diagonal uses only T1 and T4).

## Flashing the ESP32 through the Pi

```bash
python3.13 laptop/predive_check.py         # are the stored values the defaults in the code?
bash pi/flash_via_pi.sh --stage 6          # or --stage 5; asks for the Pi password
python3.13 laptop/predive_check.py         # values must match again, firmware reports stage6
```

`flash_via_pi.sh` builds the firmware, copies it with esptool 4.5.1 (`pi/tools/esptool4`) and the current bridge to the Pi, stops the bridge, flashes and restarts it, also on failure. It writes a full image from 0x0 and **erases the stored values** (DIR, GAIN, TGAIN, PID): enter values found at the pool as defaults in `firmware/5_RemoteControlSensors.cpp` **and** `firmware/6_Autonomy.cpp` before flashing.

Flashing over USB from the laptop: see [firmware/README.md](../firmware/README.md).

## Depth and heading hold

Stage 6 only. Once in the water, free floating: `python3.13 laptop/rov_cmd.py YAWCAL` turns the vehicle for about a second and stores which way the IMU's yaw counts. Without it heading hold may steer the wrong way; the firmware then switches it off after 3 s.

Dive to about 0.5 m, press **H** (or LB): depth hold. Let go of the stick and it stays; moving the stick overrides, and the new depth holds when you let go. **J** (or RB): heading hold; turn it by hand and it turns back.

Tuning (values stay in the ESP32):

| Observation | Command (`python3.13 laptop/rov_cmd.py …`) |
|---|---|
| current values | `PID` |
| depth oscillates slowly | `PID,D,1800,300,3000` (smaller kp and ki) |
| depth reached slowly, stays off | `PID,D,3200,500,3000` or `DBC,D,60` (larger deadband compensation) |
| thrusters keep switching around the target depth | `DBC,D,25` |
| heading oscillates | `PID,Y,18,3,18`; too slow: `PID,Y,34,6,18` |
| heading runs away, firmware reports `HOLD Y off` | wrong sign: repeat `YAWCAL` or `YSIGN,-1` |

Starting values (depth 2600/400/3000, heading 26/5/18, EXPO 1.5, DBC 40) come from a simulation against 72 vehicle variants (`firmware/test_host/sim_holds.cpp`). Safety limits in the firmware: heading hold switches off when the error stays above 45° for 3 s (turns are therefore commanded in steps of at most 30°), depth hold when the error stays above 0.6 m for 8 s.

## Pre-dive check

```bash
python3.13 laptop/predive_check.py            # connection, stored values, sensors, camera, heading drift
python3.13 laptop/predive_check.py --hover    # plus 20 s hover measurement
python3.13 laptop/predive_check.py --motors   # plus 0.8 s per axis (vehicle in the water)
python3.13 laptop/trockentest.py              # dry test on the bench, answers saved in trockentest_ergebnis.json
```

## Foxglove

Optional dashboard in the Foxglove app.

```bash
python3.13 -m pip install foxglove-sdk                       # once
python3.13 laptop/joystick_pc.py --host 192.168.2.2 --foxglove
python3.13 laptop/simulator.py --foxglove                    # the same for the simulator
python3.13 laptop/rov_foxglove.py --demo                     # test data, no vehicle
```

In the app: Open connection → Foxglove WebSocket → `ws://localhost:8770` (other port: `--foxglove-port`). Layout: Layouts → Import from file → `laptop/foxglove/ROV-Layout.json` (regenerate with `python3.13 laptop/foxglove/make_layout.py`).

- **Shows** the camera image with detections, depth and heading with targets, the drive command, the automatic run, the tag sequence, the attitude in 3D and the log.
- **Buttons** start and stop the automatic runs, the holds, disarm, photos. **Arming stays with the gamepad** (Start), never the app.
- **Parameters** shows the values of `autonomie.json`; changing one saves the file, the next run reads it.
- **Driving from the app** (Teleop panel) only with `--foxglove-steuern`, only when armed and neither stick nor a run is driving; at most 600 of 1000, stops 0.6 s after the last message.
- `--foxglove-mcap run.mcap` records everything for replay. The server listens on 127.0.0.1 only.

## Tag test with the display

The tag display (an ESP32-S3) shows a new random sequence on the serial command `R` and reports it back. `laptop/tag_test.py` uses that as ground truth and compares what the camera reads. It drives nothing; the vehicle should hold still in front of the display.

```bash
python3.13 laptop/tag_test.py                 # start the display, watch 3 cycles, compare
python3.13 laptop/tag_test.py --zyklen 2
python3.13 laptop/tag_test.py --ohne-display --wahrheit 2,41,11,34,32,31,47,45,7,5
```

Frames from gaps and wrong reads are saved as `tagtest_*.jpg` in `camera/captures/`.

## Photos for evaluation

With the camera server running: gamepad **A** one photo, **B** series on/off (one per second), **Y** next name (`tags`, `rack`, `ziel`, `tor`, `ball`); keyboard **P**, **L**, **M**. Fetch them with `bash camera/fetch_captures.sh`.

## Troubleshooting

| Problem | Check |
|---|---|
| `ping` gets no answer | Laptop really on 192.168.2.10? VPN off? LAN lights on? Pi LED flickering (booting)? Wait a minute. The USB LAN adapter shows "inactive" when the box has no power. |
| Window stays "NOT CONNECTED" | Bridge: `ssh pi@192.168.2.2 systemctl status rov-bridge` |
| Bridge says "No serial ports" | USB cable ESP32 to Pi; the service restarts by itself |
| Depth shows nothing, `HOLD D` answers "no depth sensor" | Sensor plug. `python3.13 laptop/rov_cmd.py SCAN` must list 0x76; the firmware reads the sensor only at power-on, so power-cycle the vehicle afterwards |
| Thrusters run the wrong way | `python3.13 laptop/rov_cmd.py DIR,<n>,<±1>`; permanently: `direction` in both stage files, then flash |
| Gamepad not found | On macOS the F310 needs the switch on the back on D; replug after switching |
| Live output of the bridge | `ssh pi@192.168.2.2 journalctl -u rov-bridge -f` |
| "No route to host" from a program, but `ping` works | macOS permission "Local Network" for that app; run it from the Terminal |
