# Autonomy

How the automatic runs work, which values they read and how far each one was tested. Code: `laptop/rov_autonomy.py` (tags, ball, timed runs) and `laptop/rov_objects.py` (runs steered by the disc and gate detections, mission chain).

## Rules we designed for

From the final project plan (December 2026) and what the TAs told us: in the task start area the vehicle may be aligned by hand; after announcing an autonomous run nobody touches the controller until the jury scores it. The tether may stay connected and the laptop may compute. Therefore every run is short, starts from a pose set by hand, switches depth and heading hold on itself (firmware stage 6), and aborts on any stick movement, Back, or a second press of its key.

## Runs

| Key | Run | Start pose | Bonus in the plan | Tested |
|---|---|---|---|---|
| **6** | Approach and read the tags: dive `approach_dive_m`, drive straight `approach_s` seconds (offset `approach_heading_deg` to the right), brake, turn `approach_turn_deg` in steps of 30°, centre on the tag, read | start zone, bow in driving direction, display ends up on the right | +3 | pool |
| **1** / **T** | Read the tags: hold depth and heading, centre on the tag, report `FERTIG` once all ten are certain (two cycles at the earliest) | in T1, display in view | +3 | pool |
| **2** | Grab the ball: open, approach by the camera image, close, back off | in T2A/B, rack in view, roughly at ball height | 2 instead of 1.5 | simulator |
| **3** | Transit: timed run straight to T2C | in T2A/B, bow towards T2C, above the gates | 2 instead of 1 | pool, not on target |
| **4** | Drop: forward over the disc, open, back | in T2C, bow to the disc centre | +2 | pool, not on target |
| **5** | Gate 1: timed run straight through the purple gate | in T3A, bow centred on the gate, half gate height | +1 | pool, ran to the end |
| **B** | Drop by image: go to depth, search the disc, centre on it, drive the last stretch blind, open, back | ball in the gripper, disc roughly ahead | +2 | simulator 8 of 8 |
| **V** | Gate by image: search the gate (red post on the left), centre in front of it with straight heading, drive through | gate roughly ahead, at least 0.7 m away | +1 per gate | simulator 8 of 8 |
| **U** | Transit and drop by image: sideways past the orange gate, straight until the disc is in view, centre on it, keep going until the blue centre leaves the image, release | ball in the gripper, in front of the rack, bow towards the disc side | +2 | simulator 8 of 8 |
| **0** | Chain from `autonomie.json`, section `kette` | as its first stage | all | simulator 8 of 10 |
| **7 8 9** | Calibration runs of 1.5, 3 and 6 s straight ahead | free lane | – | pool |
| **K** | Store where the ball sits in the image when it is in the gripper | ball between the open jaws | – | replaced by the median of 126 pool photos |

**Reading the tags.** The display shows a white screen and then ten tags, `DICT_4X4_50`. In the pool each tag stayed 3 s (cycle 33 s), not 2 s as in the plan, so the decoder estimates the slot length itself (1.7 to 3.6 s). The tag fills the display in height; white margins exist only left and right, and the detector reads the tag through those margins and keeps only error-free reads. On 137 frames of the real display: 81 correct reads and 0 wrong (60 and 6 before this change). The whole display must be in view; too close and nothing is read. If the tag is lost for `task1.lost_s` (12 s), the vehicle turns searching up to ±60°.

**Steering on an object.** The camera server reports the disc (ellipse of the red ring) and the gate posts with the known sizes (disc 0.48 m, gate 0.5 m). From size and position in the image follows a rough position relative to the object: distance ahead, sideways offset, height. The runs regulate on it as on the tag. The last part of a drop is blind, because the disc leaves the image at the bottom before the gripper is over it.

**Searching.** Key V looks 60° to the right and left first; if nothing is there, it turns once all the way round (20° every 1.5 s). A gate found far off the start heading becomes the new heading if it appears wide enough in the image (`gate_min_aspect`); gates seen edge-on or from behind are ignored. `search_rounds: 0` switches the full turn off (tether).

## The chain (key 0)

```mermaid
flowchart LR
  A["Tags<br>approach as key 6"] --> B["to the rack<br>3 timed legs, 0.28 m"]
  B --> C["Ball<br>search, grab"]
  C --> D["to the centre line<br>0.62 m, 0.5 m deep"]
  D --> E["Transit<br>1.5 m straight"]
  E --> F["Drop<br>by image"]
  F --> G["over the disc to T3A<br>0.55 m, 0.6 m"]
  G --> H["purple gate<br>timed"]
  H --> I["orange gate<br>by image"]
  I --> J["yellow gate<br>by image"]
```

Headings are relative to the start heading, + is to the right. Distances come from the simulator pool (built from the plan's sketch and, according to the team, close to the real pool); depths from the pool photos (floor at about 0.6 m on the gauge). The route runs along the centre line instead of through T2C, because in the shallow pool the vehicle cannot pass over the gates; the transit point is lost. If a stage fails, the chain stops there with a message. In the simulator the whole chain finishes from 8 of 10 start poses; the others fail because after a timed leg the next object is not in view.

Stage types: `tags` (with `"anfahrt": true` as key 6), `strecke` (`kurs`, `tiefe_m`, `strecke_m`, `seit_s`, all optional), `ball`, `ablegen` (`vorfahrt_m`), `tor` (by image, optional `farbe`), `tor_zeit` (timed, as key 5).

## Values in `laptop/autonomie.json`

The file is read again on every key press; missing values keep the defaults in the code (`Task1Config`, `ManoeuvreConfig`, `ObjectConfig`). Changing a value in Foxglove writes the file.

| Section | Value | Meaning | Current |
|---|---|---|---|
| `task1` | `min_cmd`, `max_cmd` | smallest and largest drive command while centring | 450, 650 |
| | `lost_s` | tag lost this long: start searching | 12 s |
| | `approach_s`, `approach_dive_m`, `approach_heading_deg`, `approach_brake_s`, `approach_turn_deg` | key 6 | 15 s, 0.15 m, 5°, 0.8 s, 90° |
| `manoever` | `cmd` | drive command of timed runs | 700 |
| | `kal` | `[seconds, metres to standstill]` per calibration run | 0.15 m/1.5 s, 0.30/3, 1.0/6, 2.1/15 |
| | `gate_m`, `transit_m`, `drop_m`, `back_m` | distances of keys 5, 3, 4 | 0.85, 3.0, 0.35, 0.3 m |
| | `ball_x`, `ball_y`, `ball_r` | ball in the gripper as fraction of image width and height (median of 126 photos) | 0.558, 0.988, 0.125 |
| | `ball_depth_m`, `drop_depth_m` | fixed depths for grabbing and dropping (gauge value, after Z at the surface) | 0.28, 0.57 m |
| `objekte` | `disc_depth_m`, `gate_depth_m` | depths for drop by image and gate by image | 0.5, 0.4 m |
| | `drop_view`, `drop_extra_m` | keep driving until the blue centre leaves the image, then this much further | on, 0 m |
| | `transit_side_s`, `transit_advance_m` | key U: seconds sideways to the right, then at most this far ahead | 6 s, 2.0 m |
| | `cam_f_px`, `cam_tilt_deg` | focal length and camera tilt, **estimates** | 736 px, 14° |
| `kette` | list of stages | the chain above | 18 stages |

The calibration point 15 s = 2.1 m comes from key 6 in the pool. Without it, extrapolating the three short runs makes legs over 1 m too fast; with it, key 3's 3.0 m takes 22 s instead of 15 s.

## Simulator

```bash
python3.13 laptop/simulator.py                    # simulation only, gamepad or keyboard
python3.13 laptop/simulator.py --rov 192.168.2.2  # the real vehicle follows (thrusters and gripper move!)
```

The pool follows the "Field Setup" sketch of the project plan: about 3.70 × 1.85 m, three gates, the display, the rack and the disc. Left the camera image with the gripper (geometry from a camera frame of 9 December), right the map, depth and score by the plan's rules. `laptop/sim_autopilot.py` feeds the automatic runs sensor values and detections in the format of the real vehicle, so the same code runs. F1 to F6 put the vehicle in the start pose of keys 1 to 6, F7 to F9 those of B, V and 0.

What the plan does not say (water depth, display and rack height, speeds, underwater field of view) is marked `ANNAHME` (assumption) in `laptop/sim_world.py`. The simulator checks the logic, not the numbers. Options: `--frei` keeps running after surfacing, `--kamera-neigung` and `--bildwinkel` set the camera.

<p align="center">
  <img src="figures/simulator-gate.jpg" width="80%" alt="The driving simulator after key V. The vehicle has passed the orange gate and now faces the rack: a purple bar with four golf balls above the yellow and white striped square T2A/B. The status says: finished, gate by image. The map on the right shows the vehicle just past the orange gate; the log lists the gate passed for one point.">
</p>
