<p align="center">
  <img src="docs/figures/header.svg" width="100%" alt="Avengers ROV. ISDN 4000V, HKUST, fall 2026. A six-thruster underwater vehicle built to read ArUco tags, grab a golf ball and pass gates on its own. ESP32 holds depth and heading, Raspberry Pi 5 sees, laptop decides. Next to the text: the vehicle from above with four corner thrusters at 45 degrees, two vertical thrusters, the watertight box, the camera and the gripper holding a golf ball.">
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ISDN%204000V-HKUST%20fall%202026-0b3954" alt="ISDN 4000V, HKUST, fall 2026">
  <img src="https://img.shields.io/badge/status-completed-2ea043" alt="Status: completed">
  <img src="https://img.shields.io/badge/firmware-ESP32%20%C2%B7%20PlatformIO-e8710a" alt="Firmware: ESP32 with PlatformIO">
  <img src="https://img.shields.io/badge/vision-Raspberry%20Pi%205%20%C2%B7%20OpenCV-c51a4a" alt="Vision: Raspberry Pi 5 with OpenCV">
  <img src="https://img.shields.io/badge/python-3.13-3776ab" alt="Python 3.13">
  <img src="https://img.shields.io/badge/host%20tests-12%20suites%20passing-2ea043" alt="Host tests: 12 suites passing">
</p>

<p align="center">
  <a href="docs/OPERATIONS.md">Pool operation</a> &nbsp;|&nbsp;
  <a href="docs/AUTONOMY.md">Autonomy</a> &nbsp;|&nbsp;
  <a href="firmware/README.md">Firmware</a> &nbsp;|&nbsp;
  <a href="camera/README.md">Camera and vision</a> &nbsp;|&nbsp;
  <a href="hardware/README.md">Printed parts</a> &nbsp;|&nbsp;
  <a href="#5-testing">Testing</a>
</p>

---

**What it is.** The remotely operated vehicle of team Avengers for ISDN 4000V, Introduction to Autonomous Underwater Vehicles, at HKUST in fall 2026: a PVC frame with a watertight box, six thrusters in the vectored layout of the BlueROV2, a camera, a depth sensor, an IMU and a servo gripper, plus every program that runs on it and around it.

**The task.** The final demo on 11 December 2026 had three tasks in a 3.7 × 1.85 m pool: read a sequence of ten ArUco tags from a display, carry a golf ball from a rack to a target disc, and pass three coloured gates in order. Each task earns a bonus if the vehicle does it on its own, with nobody touching the controller.

**How it answers it.** The work is split by what each computer does best. The ESP32 holds depth and heading with PID loops at 50 Hz, so the vehicle stays steady even when the network stutters. The Raspberry Pi 5 runs the camera and reads tags, balls, the disc and the gates in every frame. The laptop drives: by gamepad, or by short automatic runs started with one key, which switch the holds on and steer on what the camera sees.

**Where it stands.** Completed. Manual driving, depth and heading hold, and the automatic run "approach the display and read all ten tags" were tested in the pool and read the full sequence correctly several times. The vision-based runs for the disc and the gates, and the chain of all tasks, were tested in the simulator and on pool photos only. [What is and is not verified](#7-known-limitations).

<p align="center">
  <img src="docs/figures/camera-views.jpg" width="100%" alt="Four frames from the ROV camera in the pool, each with what the vision code found. Top left: the tag display with ArUco tag 14 framed in green. Top right: the rack with four golf balls, each circled in yellow. Bottom left: the target disc, red, yellow and blue rings, outlined by a green ellipse, with the golf ball in the gripper at the bottom of the image. Bottom right: the orange gate framed in cyan, with the red post on the left.">
</p>
<p align="center"><sub>Frames from the ROV camera in the pool, with the detections the camera server reports to the laptop.</sub></p>

## 1. How it works

```mermaid
flowchart LR
  PAD[Gamepad] --> LAP
  subgraph LAPTOP[Laptop]
    LAP[joystick_pc.py<br>driving, automatic runs,<br>status window]
    FOX[Foxglove app<br>optional dashboard]
    LAP <-->|WebSocket 8770| FOX
  end
  subgraph BOX[Watertight box]
    BR[pi/joystick_pi.py<br>bridge, stops on silence]
    CAM[camera/camera_stream.py<br>tags, balls, disc, gates]
    ESP[ESP32, firmware stage 6<br>depth and heading hold, mixer]
    PCA[PCA9685<br>16-channel PWM]
  end
  LAP -->|TCP 5005, tether LAN| BR
  CAM -->|HTTP 8081, /detections| LAP
  BR -->|USB serial| ESP
  USB[USB camera] --> CAM
  ESP -->|I2C| PCA
  PCA --> ESC[6 ESCs and thrusters]
  PCA --> SERVO[Gripper servo]
  MS[MS5837 depth] -->|I2C| ESP
  IMU[MPU6050 IMU] -->|I2C| ESP
```

Three decisions shape the rest:

1. **The loops that need a fixed rate run on the ESP32.** Depth and heading hold, the attitude filter (200 Hz) and the thruster mixer do not depend on the tether. If the laptop goes quiet, the Pi bridge sends `STOP` after 0.3 s and the ESP32 stops on its own after 0.5 s.
2. **Vision is classical and fast.** Tags are read with OpenCV's ArUco detector, balls, disc and gates by colour and shape, in about 2 ms per frame on a laptop. A YOLO golf-ball model exists ([camera/README.md](camera/README.md)) but is paused by default to keep heat in the box down.
3. **Automation is short runs, not a map.** Each run starts from a pose the pilot sets up by hand, switches the holds on and steers on the object in view: centred on the tag, on the disc, between the gate posts. Distances between tasks are timed runs whose errors the next object in view corrects. Any stick movement aborts.

## 2. The vehicle

| Part | What we used |
|---|---|
| Frame and hull | PVC pipe frame, one watertight box for all electronics, trimmed slightly positive |
| Propulsion | 6 thrusters with ESCs: 4 horizontal at 45° in the corners, 2 vertical side by side in the middle (BlueROV2 "vectored" layout), so it can move sideways with the camera looking ahead |
| Control | ESP32 with a PCA9685 PWM board; per-thruster neutral value, direction and thrust compensation stored in firmware |
| Sensors | MS5837 pressure sensor (depth), MPU6050 IMU (roll, pitch, yaw) |
| Vision | USB camera, 640 × 480, on a Raspberry Pi 5 |
| Gripper | Hobby servo gripper with 3D-printed jaws that enclose the golf ball ([hardware/](hardware/README.md)) |
| Link | Tether with Ethernet: laptop 192.168.2.10, Pi 192.168.2.2 |

Thruster map, calibration and how to fix a wrong direction at the pool: [docs/OPERATIONS.md](docs/OPERATIONS.md#calibration).

## 3. Automatic runs

One key on the laptop starts a run; the same keys work in the simulator.

| Key | Run | Tested |
|---|---|---|
| **6** | Approach and read the tags: dive, drive to the display, turn, centre on the tag, read two cycles | **pool**, full sequence read several times |
| **1** / **T** | Read the tags from in front of the display | **pool**, as the second half of key 6 |
| **2** | Grab the ball from the rack by the camera image | simulator; pool by hand with fixed depth (key X) |
| **3**, **4**, **5** | Timed runs: transit, drop over the disc, first gate | **pool**, ran to the end; transit and drop not yet on target |
| **B**, **V**, **U** | Drop on the disc, pass a gate, transit and drop, all steered by the camera | simulator 8 of 8 each, pool photos |
| **0** | Chain of all tasks from `laptop/autonomie.json` | simulator, 8 of 10 start poses to the end |

How each run works, the values in `autonomie.json` and the chain: [docs/AUTONOMY.md](docs/AUTONOMY.md).

<p align="center">
  <img src="docs/figures/simulator-tags.jpg" width="49%" alt="The driving simulator during key 6. Left the simulated camera image: the display with an ArUco tag, white stripes left and right, and the gripper jaws at the bottom. A status line reads: holding position, sideways 0 cm, height plus 3 cm, 10 of 10 tags. Right the pool map with the ROV in front of the display, a depth gauge and the score: task 1, 7 of 7 points, tags 10 of 10.">
  <img src="docs/figures/simulator-ball.jpg" width="49%" alt="The driving simulator after key 2. The camera image shows a golf ball held between the gripper jaws in front of the rack with its purple bar and two more balls. The status reads gripper 100 percent closed, ball held; the score shows task 2, grab 1.5 points.">
</p>
<p align="center"><sub>The simulator (<code>laptop/simulator.py</code>) runs the same automatic code as the real vehicle, with sensor values and detections in the real format.</sub></p>

## 4. Quick start

Requirements on the laptop: Python 3.13 with `pygame` and `pyserial` (`foxglove-sdk` optional), PlatformIO for the firmware. The Pi needs Python 3 with `pyserial` for the bridge and a virtual environment with OpenCV for the camera server, set up offline from the laptop by `camera/run_bench_pi.sh`.

```bash
python3.13 laptop/simulator.py                              # drive the simulated pool, no hardware needed
bash pi/setup_pi.sh 192.168.2.2                             # once: bridge as a service, fixed IP on the tether
bash pi/flash_via_pi.sh --stage 6                           # build and flash the ESP32 through the Pi
bash camera/live_view.sh --vision                           # camera server with tag, ball, disc and gate detection
python3.13 laptop/predive_check.py                          # connection, stored values, sensors, camera
python3.13 laptop/joystick_pc.py --host 192.168.2.2 --foxglove
```

Start arms the vehicle, Back disarms; H and J (or LB and RB) switch depth and heading hold. The full procedure at the pool, step by step, with troubleshooting: [docs/OPERATIONS.md](docs/OPERATIONS.md).

## 5. Testing

Everything below runs on a laptop without the vehicle.

| Command | What it checks | Result |
|---|---|---|
| `python3.13 laptop/tests/test_<name>.py` (8 files) | bridge, control program with a fake gamepad, ESP32 and camera, telemetry, automatic runs and the mission chain in the simulator, Foxglove link, pre-dive check | all pass |
| `bash firmware/test_host/run_tests.sh` | control core against 72 simulated vehicle variants; firmware stage 5 and 6 against simulated hardware; stage 6 drives the thrusters exactly like stage 5 | all pass |
| `python camera/tests/test_camera_stream.py` | camera server end to end: synthetic tag display over real pool backgrounds, decoded sequence over HTTP | passes |
| `python camera/tests/test_pool_detect.py` | disc, posts and gates on real pool photos against hand-checked positions | passes |
| `python camera/tests/sim_task1.py` | tag reading under blur, turbidity, noise and perspective | passes |

As of 13 December 2026. The camera tests need OpenCV. The pool photos are not in the repository (`bash camera/fetch_captures.sh` copies them from the Pi, `ROV_CAPTURES` points to another folder); without them the first and last camera test use a synthetic background and `test_pool_detect.py` has nothing to check.

Measured on the pool data: tag reading 81 correct and 0 wrong reads on 137 frames of the real display; ball detection at the rack in 289 of 390 frames; no false disc or gate on 643 pool photos, 13 of about 87 visible discs missed.

## 6. Repository map

| Path | What |
|---|---|
| [`firmware/`](firmware/README.md) | PlatformIO project for the ESP32: stages 0 to 6 from output check to depth and heading hold, the control core in `include/rov_control.h`, host tests in `test_host/` |
| [`pi/`](pi/) | the bridge `joystick_pi.py` with its systemd service and network config, `setup_pi.sh`, `flash_via_pi.sh` and the bundled esptool 4.5.1 |
| [`laptop/`](laptop/) | control program `joystick_pc.py`, keyboard control, automatic runs (`rov_autonomy.py`, `rov_objects.py`), telemetry, pre-dive check, Foxglove link and layouts, simulator (`simulator.py`, `sim_world.py`, `sim_autopilot.py`), the pool values in `autonomie.json`, tests |
| [`camera/`](camera/README.md) | camera server for the Pi, detectors in `vision/`, golf-ball model, Pi setup and benchmark scripts, tests |
| [`hardware/`](hardware/README.md) | 3D-printed gripper jaws, gripper mount and frame handles: STL files, generator scripts, previews |
| [`docs/`](docs/) | pool operation, autonomy, figures |
| `CLAUDE.md` | working notes for coding sessions (German) |

Code comments and on-screen messages are mostly in German.

## 7. Known limitations

- **The vision-based runs B, V, U and the chain 0 never ran in water.** They pass in the simulator and the detectors were checked on pool photos, but the camera geometry (focal length 736 px, tilt 14°) is an estimate and the simulator's speeds and turbidity are assumptions.
- **No position in the pool.** The vehicle knows its depth and heading, not where it is. Distances between tasks are timed runs calibrated in the pool (0.15, 0.30, 1.0 and 2.1 m after 1.5, 3, 6 and 15 s); current and tether drag move it off course.
- **The timed transit and drop missed in the pool.** They ran to the end, but the ball did not land on the disc reliably; key U was written afterwards for this and is untested.
- **The depth sensor is read only at power-on.** If it loses contact, the firmware reports no depth until the ESP32 restarts.
- **Values reset when flashing.** `flash_via_pi.sh` writes a full image; values tuned at the pool must be the defaults in both stage files first, and the yaw sign (`YSIGN,-1`) must be set again.
- **Gates seen edge-on or from behind are ignored by design,** and the yellow gate was never in the pool photos.

## 8. Team and licence

Team Avengers, ISDN 4000V at HKUST, fall 2026: Julian Mündelein, Anzila, Chun and Zivota.

Firmware stages 0 to 3 start from the course template; the course scripts for the SLAM lab are not included. Everything else (stages 4 to 6, bridge, control program, automatic runs, simulator, vision, printed parts, tests) was written by the team during the course, with Claude Code writing code under Julian's direction. `pi/tools/esptool4` is esptool 4.5.1 by Espressif, GPL-2.0 ([licence](pi/tools/esptool-LICENSE.txt)).

No licence has been chosen for the team's own code. Until one is added, all rights remain with the authors. This is a student project and is not affiliated with or endorsed by HKUST, Blue Robotics or Espressif.
