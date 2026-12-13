# Camera and vision

The camera server runs on the Raspberry Pi 5 in the box. It reads the USB camera (640 × 480), finds tags, golf balls, the target disc and the gates in every frame, and serves the image and the detections over HTTP. It only reads the camera; it never talks to the ESP32.

```bash
bash camera/live_view.sh --vision          # copy the scripts to the Pi, start the server, open the browser
bash camera/live_view.sh --vision --detect # plus the YOLO golf-ball model
bash camera/setup_vision_service.sh        # or run it as a service that starts at boot
```

`live_view.sh` and `setup_vision_service.sh` copy `camera_stream.py`, `vision/*.py` and `models/` to `~/yolo-lab` on the Pi and ask for the Pi password. They need the Python environment `~/yolo-lab/venv`, which `run_bench_pi.sh` sets up without internet on the Pi.

## Interface

| Endpoint | Content |
|---|---|
| `http://192.168.2.2:8081` | live image with detections drawn in, photo buttons, ZIP download of all photos |
| `GET /detections` | detections of the latest frame: `aruco`, `balls`, `objects` (disc, posts, gates), YOLO boxes |
| `GET /sequence`, `POST /sequence/reset` | task 1: decoded order of the ten tags, which places are certain |
| `GET /health` | frame age, frame rate, CPU temperature (pre-dive check) |
| `POST /mode?yolo=0\|1` | pause or resume YOLO at runtime |

## Detectors (`vision/`)

| File | What it finds | How |
|---|---|---|
| `aruco_detect.py` | ArUco tags on the display | OpenCV ArUco, fixed dictionary `DICT_4X4_50`; a second pass reads tags whose white margin exists only left and right; tags under 24 px and rhombi are rejected |
| `aruco_sequence.py` | the order of the ten tags | labels per frame (tag, white screen, nothing), switches on a common time grid, slot length estimated from 1.7 to 3.6 s, majority vote per slot over several cycles |
| `ball_detect.py` | yellow golf balls | HSV colour and circle fit, also the ball under the rack clip and the ball cut off at the image edge |
| `pool_detect.py` | target disc, gate posts, gates | colour and shape without training: fixed HSV limits nearby, colour relative to the blurred surroundings far away; disc as an ellipse of the red ring, posts as striped vertical runs, gates as post pairs with the red post on the left |
| `tracker.py` | smoothing | exponential smoothing with hold over a few lost frames |

About 2 ms per frame for `pool_detect.py` on a MacBook; the server runs it on every second frame. Results on the pool photos are in the [main README](../README.md#5-testing).

## YOLO

Two YOLO11n models from the object-detection lab, exported for the Pi:

- **Golf ball** (`models/golfball-fp16-320_ncnn_model`): YOLO11n trained on 160 pool photos we took and labelled (136 balls, 32 empty frames), image size 320, NCNN FP16. mAP50 0.86, mAP50-95 0.55 on two held-out time blocks; at a threshold of 0.4 it found 27 of 27 test balls with one false alarm, colour and circle alone 12 of 27 with none. The service starts it paused (`--yolo-off`) to keep the box cool; the classical detector is good enough at the rack.
- **Lab benchmark** (the lab's waste-detection model with two classes, weights not included): every export format on the Pi 5 CPU at 640 px. NCNN FP16 was fastest at 10.4 FPS with unchanged accuracy (mAP50-95 0.881), PyTorch 4.1 FPS. Table: [`results/results.md`](results/results.md); YOLO26n against YOLO11n on the golf-ball data: [`results/yolo26_vs_yolo11.md`](results/yolo26_vs_yolo11.md).

## Scripts

| Script | Purpose |
|---|---|
| `live_view.sh` | start the server on the Pi and open the browser (restarts the service instead if it is installed) |
| `setup_vision_service.sh [--remove]` | install `pi/rov-vision.service` |
| `run_bench_pi.sh` | first-time Python environment on the Pi (packages downloaded on the laptop for ARM64) and the YOLO benchmark |
| `bench.py`, `compare_yolo26.py` | benchmark on the Pi; train and compare YOLO11n and YOLO26n on the laptop |
| `fetch_captures.sh` | copy all photos from the Pi to `camera/captures/` |
| `camera_snapshot.sh` | grab one frame (USB camera or Pi camera module) |

## Tests

```bash
python camera/tests/test_camera_stream.py   # server end to end with a synthetic tag display over pool backgrounds
python camera/tests/test_pool_detect.py     # disc, posts and gates on pool photos against hand-checked positions
python camera/tests/sim_task1.py            # tag decoding under blur, turbidity, noise, perspective
```

They need OpenCV and NumPy. The pool photos are not in the repository: `bash camera/fetch_captures.sh` copies them from the Pi to `camera/captures/`, `ROV_CAPTURES=<folder>` points elsewhere. Without them `test_camera_stream.py` and `sim_task1.py` use a synthetic pool background, and `test_pool_detect.py` reports that there is nothing to check.
