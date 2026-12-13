"""Welt des Fahrsimulators: Becken, Aufgaben und Fahrphysik (ohne pygame).

Das Feld folgt der Skizze "Field Setup" im Project Plan (final 2026-12). Aus
der Skizze abgelesen: Die 0,5-m-Quadrate sind dort rund 81 px breit, das Becken
598 x 300 px, also etwa 3,70 x 1,85 m. Alles, was der Plan nicht nennt, ist
eine Annahme und steht unten als Konstante mit dem Wort ANNAHME.

Koordinaten in Metern: X nach rechts in der Skizze, Y nach unten in der Skizze,
Z nach unten ins Wasser (0 = Wasseroberflaeche). Kurs 0 Grad = +X, positiv im
Uhrzeigersinn von oben gesehen. Koerperachsen des ROV: x vorn, y rechts, z unten.

Dieses Modul zeichnet nichts und laesst sich deshalb ohne Fenster testen
(tests/test_sim.py). Das Fenster dazu ist simulator.py.
"""
import math
import random
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

Vec3 = Tuple[float, float, float]

# ---- Becken und Feld (aus der Skizze) ----------------------------------------
POOL_X = 3.70
POOL_Y = 1.85
POOL_DEPTH = 1.00          # ANNAHME: Wassertiefe, der Plan nennt keine (--tiefe)
SQUARE = 0.50              # Kantenlaenge aller TSA-Quadrate (Plan)

# Mittelpunkte der Quadrate und ihre zwei Streifenfarben (Plan, Prop Specification).
# Achtung: Die Skizze zeichnet T3A gruen und T3B rot, der Text sagt T3A rot/weiss
# und T3B gruen/weiss. Hier gilt der Text.
SQUARES: Dict[str, Tuple[float, float, str, str]] = {
    "T3A": (0.30, 0.33, "rot", "weiss"),
    "T1": (1.83, 0.30, "blau", "weiss"),
    "T3B": (3.43, 0.27, "gruen", "weiss"),
    "LA": (3.43, 0.93, "orange", "weiss"),
    "T2AB": (3.43, 1.58, "gelb", "weiss"),
    "T2C": (0.27, 1.58, "gelb", "schwarz"),
}


@dataclass(frozen=True)
class Gate:
    name: str                       # "lila", "orange", "gelb" = Farbe der unteren Stange
    red: Tuple[float, float]        # Pfosten rot/schwarz = links in Fahrtrichtung
    green: Tuple[float, float]      # Pfosten gruen/schwarz = rechts in Fahrtrichtung

    @property
    def right(self) -> Tuple[float, float]:
        dx, dy = self.green[0] - self.red[0], self.green[1] - self.red[1]
        n = math.hypot(dx, dy)
        return dx / n, dy / n

    @property
    def forward(self) -> Tuple[float, float]:
        rx, ry = self.right
        return ry, -rx              # rot links, gruen rechts


GATES = (
    Gate("lila", (0.73, 0.08), (0.73, 0.58)),
    Gate("orange", (1.81, 1.30), (1.81, 1.80)),
    Gate("gelb", (3.00, 0.05), (3.00, 0.55)),
)
GATE_ORDER = ["lila", "orange", "gelb"]
GATE_HEIGHT = 0.50         # Plan: U-foermig, 0,5 m breit, 0,5 m hoch
POST_RADIUS = 0.0125

# Task 1: Display an der oberen Beckenwand im Quadrat T1
DISPLAY_POS = (1.83, 0.05)
DISPLAY_HEIGHT = 0.35      # ANNAHME: Mitte des Displays ueber dem Boden
TAG_SIZE = 0.08            # Plan: Tag 8 x 8 cm auf 15 x 8 cm Anzeige
TAG_SECONDS = 2.0          # Plan: je Tag 2 s, davor 2 s weisser Schirm
TAG_COUNT = 10
TAG_MIN_PX = 40.0          # ANNAHME: Kantenlaenge im 640er-Bild, ab der ein Tag als gelesen gilt
TAG_MAX_ANGLE_DEG = 55.0   # ANNAHME: steilster Blickwinkel auf das Display
TAG_DWELL = 0.3            # so lange muss der Tag im Bild stehen

# Task 2: Zielscheibe (Plan: Durchmesser 20 / 29 / 48 cm), Rack, Ball
TARGET_POS = (0.31, 0.93)
TARGET_RADII = (("blau", 0.10), ("gelb", 0.145), ("rot", 0.24))
RACK_X = 3.58              # Ballmitten vor der rechten Wand
RACK_YS = (1.43, 1.53, 1.63, 1.73)   # Plan: 4 Baelle, 10 cm Abstand
RACK_HEIGHT = 0.25         # ANNAHME: Hoehe der Rack-Baelle ueber dem Boden
BALL_R = 0.021             # Plan: Golfball ca. 42 mm
BALL_SINK = 0.30           # ANNAHME: Sinkgeschwindigkeit ("slightly negative buoyancy")
FLOOR_BALLS = 2            # ANNAHME: Anzahl der zusaetzlichen Baelle im Quadrat

# ---- ROV (geschaetzt, nicht vermessen) ---------------------------------------
ROV_HALF_L = 0.20
ROV_HALF_W = 0.17
ROV_HALF_H = 0.15
CAM_POS: Vec3 = (0.125, 0.0, 0.05)     # Linse
# Greifer relativ zur Kamera aus dem Kamerabild vom 2026-12-09 (an Luft, Ball in den
# Backen): Ball 115 px breit, Mitte 160 px unter und 37 px rechts der Bildmitte.
# Mit ca. 60 Grad Bildwinkel an Luft liegt die Ballmitte damit rund 20 cm von der
# Linse: 17,5 cm davor und 10 cm darunter, bei etwa 14 Grad Kameraneigung.
GRAB_POINT: Vec3 = (0.30, 0.013, 0.15) # Ballmitte zwischen den Backen (liegt im Bild leicht rechts der Mitte)
JAW_HALF_H = 0.012                     # Backen 24 mm hoch
GAP_CLOSED = 0.036                     # Backenabstand zu: kleiner als der Ball
GAP_OPEN = 0.106                       # Backenabstand offen
GRIP_TIP_X = GRAB_POINT[0] + 0.035
# Greifbereich: Die offenen Backen (10 cm) fuehren den Ball beim Schliessen in die
# Mitte. Gefasst ist er, sobald die Backen bis auf Ballbreite + 12 mm zu sind.
GRAB_FWD = (-0.035, 0.045)             # Ballmitte vor (+) / hinter (-) dem Greifpunkt
GRAB_LAT = 0.040
GRAB_VER = 0.040
GRAB_GAP = 2 * 0.021 + 0.012           # ab diesem Backenabstand sitzt der Ball fest
RELEASE_GAP = 2 * 0.021 + 0.020        # weiter offen als das: Ball faellt heraus
CAM_TILT_DEG = 14.0        # Neigung nach unten, aus demselben Bild geschaetzt
CAM_HFOV_AIR_DEG = 60.0    # ANNAHME: Bildwinkel an Luft
# Unter Wasser hinter einer ebenen Scheibe wird das Bild um den Faktor 1,33 enger
# (ANNAHME: ebene Scheibe; hinter einer Kuppel bliebe es bei 60 Grad).
CAM_HFOV_DEG = 47.0

# Fahrphysik: Beschleunigung bei vollem Befehl und Endgeschwindigkeit je Achse.
# ANNAHME, am Becken noch nicht gemessen. Die Firmware begrenzt den Schub auf
# +-150 us, das ROV ist also eher gemuetlich unterwegs.
A_SURGE, V_SURGE = 0.60, 0.45
A_SWAY, V_SWAY = 0.45, 0.30
A_HEAVE, V_HEAVE = 0.50, 0.30
A_YAW, R_YAW = 4.0, math.radians(75.0)
LIN_DAMP = 0.25            # 1/s, zusaetzliche Daempfung bei kleiner Geschwindigkeit
LIN_DAMP_YAW = 0.8
BUOYANCY = 0.004           # m/s^2 nach oben: das ROV ist leicht positiv getrimmt
THRUSTER_START = 0.22      # ANNAHME: unter diesem Befehl (Anteil von 1000) laeuft ein Thruster nicht an.
                           # Trockentest 08.12.: bei 200 liefen nur einige an, bei 500 alle.
SURFACE_Z = 0.13           # Tiefe der ROV-Mitte, wenn es an der Oberflaeche schwimmt
BREACH_Z = 0.16            # flacher als das = Oberflaeche durchbrochen
DIVED_Z = 0.30             # ab hier gilt das ROV als abgetaucht
FLOOR_CLEAR = 0.17         # Abstand ROV-Mitte zum Boden, wenn der Greifer aufsetzt

HOLD_D_KP, HOLD_D_KD = 4.0, 3.0      # Tiefe halten (Befehl je m und je m/s)
HOLD_Y_KP, HOLD_Y_KD = 2.0, 0.8      # Kurs halten (Befehl je rad und je rad/s)


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class Ball:
    x: float
    y: float
    z: float
    on_rack: bool = False
    held: bool = False
    falling: bool = False
    vx: float = 0.0
    vy: float = 0.0
    scored: float = 0.0       # Dropoff-Punkte dieses Balls
    source: str = "boden"


class World:
    """Becken, ROV und Punktestand eines Task Runs."""

    def __init__(self, depth: float = POOL_DEPTH, seed: Optional[int] = None,
                 disturbance: float = 1.0, reverse_eff: float = 0.9,
                 cam_tilt_deg: float = CAM_TILT_DEG, hfov_deg: float = CAM_HFOV_DEG,
                 rules: bool = True, thruster_start: float = THRUSTER_START) -> None:
        self.depth = max(0.6, float(depth))
        self.rng = random.Random(seed)
        self.disturbance = max(0.0, disturbance)
        self.reverse_eff = clamp(reverse_eff, 0.3, 1.0)
        self.cam_tilt = math.radians(cam_tilt_deg)
        self.hfov = math.radians(hfov_deg)
        self.rules = rules
        self.thruster_start = clamp(thruster_start, 0.0, 0.6)
        self.session_time = 0.0
        self.run_number = 0
        self.best_total = 0.0
        self.best_parts = (0.0, 0.0, 0.0)
        self.events: List[Tuple[float, str]] = []
        self.reset_run()

    # ---- Task Run ------------------------------------------------------------
    def reset_run(self) -> None:
        """Neuer Task Run: ROV an die Oberflaeche in die Launch Area, Feld zuruecksetzen."""
        if self.run_number > 0:
            self._keep_best()
        self.run_number += 1
        la = SQUARES["LA"]
        self.x, self.y, self.z = la[0], la[1], SURFACE_Z
        self.yaw = math.pi                 # Blick ins Becken (nach -X)
        self.u = self.v = self.w = self.r = 0.0
        self.roll = self.pitch = 0.0
        self.cur_x = self.cur_y = 0.0      # langsame Wasserstroemung
        self.hold_depth: Optional[float] = None
        self.hold_yaw: Optional[float] = None
        self.grip_open = 1.0
        self.run_time = 0.0
        self.run_over = ""                 # Grund, warum der Run beendet ist
        self.dived = False
        # Task 1
        self.tag_sequence = self.rng.sample(range(50), TAG_COUNT)
        self.tag_phase = self.rng.uniform(0.0, (TAG_COUNT + 1) * TAG_SECONDS)
        self.tags_read: List[int] = []
        self.cycle_start_seen = False
        self.tag_in_view = False
        self.tag_px = 0.0
        self.tag_xy = (0.0, 0.0)           # Lage des Tags im 640x480-Bild
        self.tag_view_time = 0.0           # so lange stand das Display lesbar im Bild
        self._dwell = 0.0
        self._dwell_id: Optional[int] = None
        # Task 2
        self.balls: List[Ball] = [
            Ball(RACK_X, ry, self.depth - RACK_HEIGHT, on_rack=True, source="rack") for ry in RACK_YS
        ]
        sq = SQUARES["T2AB"]
        for _ in range(FLOOR_BALLS):
            self.balls.append(Ball(sq[0] + self.rng.uniform(-0.20, 0.08),
                                   sq[1] + self.rng.uniform(-0.20, 0.20),
                                   self.depth - BALL_R))
        self.held: Optional[Ball] = None
        self.pickup = 0.0
        self.transit = 0.0
        self.dropoff = 0.0
        # Task 3
        self.gate_log: List[str] = []
        self.clean_stop = False
        self._still = 0.0
        self.note(f"Task Run {self.run_number}: Start an der Oberflaeche in der Launch Area")

    def note(self, text: str) -> None:
        self.events.append((self.session_time, text))
        del self.events[:-40]

    # ---- Punkte --------------------------------------------------------------
    def points_task1(self) -> float:
        n = len(self.tags_read)
        return min(5.0, 0.5 * n) + (2.0 if n >= 5 and self.cycle_start_seen else 0.0)

    def points_task2(self) -> float:
        return self.pickup + self.transit + self.dropoff

    def points_task3(self) -> float:
        points = float(len(set(self.gate_log)))
        if self.gate_log == GATE_ORDER:
            points += 2.0
        if self.clean_stop:
            points += 1.0
        return points

    def total(self) -> float:
        return self.points_task1() + self.points_task2() + self.points_task3()

    def _keep_best(self) -> None:
        if self.total() > self.best_total:
            self.best_total = self.total()
            self.best_parts = (self.points_task1(), self.points_task2(), self.points_task3())

    # ---- Geometrie -----------------------------------------------------------
    def axes(self) -> Tuple[Vec3, Vec3, Vec3]:
        """Koerperachsen x, y, z des ROV in Weltkoordinaten."""
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        cr, sr = math.cos(self.roll), math.sin(self.roll)
        ex = (cy * cp, sy * cp, -sp)
        ey = (cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr)
        ez = (cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr)
        return ex, ey, ez

    def body_to_world(self, point: Vec3) -> Vec3:
        ex, ey, ez = self.axes()
        bx, by, bz = point
        return (self.x + bx * ex[0] + by * ey[0] + bz * ez[0],
                self.y + bx * ex[1] + by * ey[1] + bz * ez[1],
                self.z + bx * ex[2] + by * ey[2] + bz * ez[2])

    def camera_pose(self) -> Tuple[Vec3, Tuple[Vec3, Vec3, Vec3]]:
        """Ort der Linse und die Kameraachsen (rechts, unten, vorn) in Weltkoordinaten."""
        ex, ey, ez = self.axes()
        ct, st = math.cos(self.cam_tilt), math.sin(self.cam_tilt)
        forward = tuple(ct * ex[i] + st * ez[i] for i in range(3))
        down = tuple(-st * ex[i] + ct * ez[i] for i in range(3))
        return self.body_to_world(CAM_POS), (ey, down, forward)

    def jaw_gap(self) -> float:
        return GAP_CLOSED + clamp(self.grip_open, 0.0, 1.0) * (GAP_OPEN - GAP_CLOSED)

    def in_square(self, name: str, margin: float = 0.15) -> bool:
        cx, cy = SQUARES[name][0], SQUARES[name][1]
        half = SQUARE / 2.0 + margin
        return abs(self.x - cx) <= half and abs(self.y - cy) <= half

    def tag_now(self) -> Optional[int]:
        """Aktuell angezeigte Tag-ID, None = weisser Schirm (Beginn des Zyklus)."""
        t = (self.session_time + self.tag_phase) % ((TAG_COUNT + 1) * TAG_SECONDS)
        if t < TAG_SECONDS:
            return None
        return self.tag_sequence[min(TAG_COUNT - 1, int(t / TAG_SECONDS) - 1)]

    def display_center(self) -> Vec3:
        return (DISPLAY_POS[0], DISPLAY_POS[1] + 0.03, self.depth - DISPLAY_HEIGHT)

    def tag_view(self) -> Tuple[bool, float]:
        """(Display lesbar im Bild?, Kantenlaenge des Tags in Pixeln im 640er-Bild)."""
        cam, (right, down, forward) = self.camera_pose()
        tx, ty, tz = self.display_center()
        d = (tx - cam[0], ty - cam[1], tz - cam[2])
        zc = d[0] * forward[0] + d[1] * forward[1] + d[2] * forward[2]
        dist = math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
        if zc < 0.15 or dist < 1e-6:
            return False, 0.0
        cos_a = -d[1] / dist                # Display schaut nach +Y
        focal = 320.0 / math.tan(self.hfov / 2.0)
        size = focal * TAG_SIZE * max(0.0, cos_a) / dist
        px = focal * (d[0] * right[0] + d[1] * right[1] + d[2] * right[2]) / zc
        py = focal * (d[0] * down[0] + d[1] * down[1] + d[2] * down[2]) / zc
        inside = abs(px) < 320.0 - size / 2.0 and abs(py) < 240.0 - size / 2.0
        ok = (inside and size >= TAG_MIN_PX
              and cos_a >= math.cos(math.radians(TAG_MAX_ANGLE_DEG)))
        self.tag_xy = (320.0 + px, 240.0 + py)
        return ok, size

    def detections(self) -> dict:
        """Was der Kamera-Server des Pi melden wuerde (Format wie camera_stream.py /detections)."""
        info: dict = {"width": 640, "height": 480, "aruco": [], "balls": []}
        tag = self.tag_now()
        if self.tag_in_view and tag is not None:
            info["aruco"].append({"id": tag, "cx": round(self.tag_xy[0], 1), "cy": round(self.tag_xy[1], 1),
                                  "size": round(self.tag_px, 1)})
        cam, (right, down, forward) = self.camera_pose()
        focal = 320.0 / math.tan(self.hfov / 2.0)
        for ball in self.balls:
            if ball.held:
                continue
            d = (ball.x - cam[0], ball.y - cam[1], ball.z - cam[2])
            zc = d[0] * forward[0] + d[1] * forward[1] + d[2] * forward[2]
            if zc < 0.08:
                continue
            x = 320.0 + focal * (d[0] * right[0] + d[1] * right[1] + d[2] * right[2]) / zc
            y = 240.0 + focal * (d[0] * down[0] + d[1] * down[1] + d[2] * down[2]) / zc
            r = focal * BALL_R / zc
            # zu klein oder mehr als ein Viertel des Balls ausserhalb des Bildes: nicht erkannt
            if r < 5.0 or not (0.5 * r < x < 640.0 - 0.5 * r and 0.5 * r < y < 480.0 - 0.5 * r):
                continue
            info["balls"].append({"x": round(x, 1), "y": round(y, 1), "r": round(r, 1), "visible": True})
        info["balls"].sort(key=lambda b: -b["r"])
        if info["balls"]:
            info["ball"] = info["balls"][0]
        info["objects"] = self._objects(cam, right, down, forward, focal)
        return info

    def _objects(self, cam: Vec3, right: Vec3, down: Vec3, forward: Vec3, focal: float) -> List[dict]:
        """Zielscheibe, Torpfosten und Tore im Bild (Format wie YOLO-Lab/vision/pool_detect.py)."""
        def project(point: Vec3) -> Optional[Tuple[float, float, float]]:
            d = (point[0] - cam[0], point[1] - cam[1], point[2] - cam[2])
            zc = d[0] * forward[0] + d[1] * forward[1] + d[2] * forward[2]
            if zc < 0.12:
                return None
            return (320.0 + focal * (d[0] * right[0] + d[1] * right[1] + d[2] * right[2]) / zc,
                    240.0 + focal * (d[0] * down[0] + d[1] * down[1] + d[2] * down[2]) / zc, zc)

        def frame(obj: dict, cx: float, cy: float) -> dict:
            obj["dx"], obj["dy"] = round((cx - 320.0) / 320.0, 3), round((cy - 240.0) / 240.0, 3)
            return obj

        out: List[dict] = []
        # Scheibe: Mitte, dazu der naechste und der fernste Punkt des roten Rings
        radius = TARGET_RADII[-1][1]
        tx, ty = TARGET_POS
        ux, uy = tx - cam[0], ty - cam[1]
        norm = math.hypot(ux, uy) or 1.0
        ux, uy = ux / norm, uy / norm
        centre = project((tx, ty, self.depth))
        near = project((tx - radius * ux, ty - radius * uy, self.depth))
        far = project((tx + radius * ux, ty + radius * uy, self.depth))
        if centre and near and far:
            w = focal * 2.0 * radius / centre[2]
            h = abs(near[1] - far[1])
            # erkannt, solange die Mitte im Bild liegt und der Ring nicht zu klein ist
            # erkannt, solange die Mitte im Bild liegt und der Ring nicht breiter ist als das Bild
            if 24.0 <= w <= 640.0 and h >= 5.0 and 0.0 < centre[0] < 640.0 and 0.0 < centre[1] < 470.0:
                out.append(frame({"kind": "scheibe", "cx": round(centre[0], 1), "cy": round(centre[1], 1),
                                  "w": round(w, 1), "h": round(h, 1), "conf": 1.0}, centre[0], centre[1]))
        # Pfosten und Tore
        for gate in GATES:
            seen = {}
            for colour, (px, py) in (("rot", gate.red), ("gruen", gate.green)):
                top = project((px, py, self.depth - GATE_HEIGHT))
                bottom = project((px, py, self.depth))
                if not top or not bottom:
                    continue
                x = 0.5 * (top[0] + bottom[0])
                h = bottom[1] - top[1]
                if h < 25.0 or not 0.0 < x < 640.0 or bottom[1] < 0.0 or top[1] > 480.0:
                    continue
                y0, y1 = max(0.0, top[1]), min(480.0, bottom[1])
                post = {"kind": "pfosten", "farbe": colour, "x": round(x, 1), "y_top": round(y0, 1),
                        "y_bottom": round(y1, 1), "h": round(h, 1), "conf": 1.0}
                if top[1] < 0.0 or bottom[1] > 480.0:
                    post["cut"] = True
                seen[colour] = post
                out.append(frame(post, x, 0.5 * (y0 + y1)))
            if len(seen) == 2:
                red, green = seen["rot"], seen["gruen"]
                cx = 0.5 * (red["x"] + green["x"])
                cy = 0.25 * (red["y_top"] + red["y_bottom"] + green["y_top"] + green["y_bottom"])
                out.append(frame({"kind": "tor", "cx": round(cx, 1), "cy": round(cy, 1),
                                  "w": round(abs(green["x"] - red["x"]), 1), "h": round(0.5 * (red["h"] + green["h"]), 1),
                                  "rot_links": red["x"] < green["x"], "farbe": gate.name, "conf": 1.0}, cx, cy))
        return out

    def sequence_info(self) -> dict:
        """Stand der Tag-Reihenfolge im Format des Kamera-Servers (/sequence)."""
        sequence = [t if t in self.tags_read else None for t in self.tag_sequence]
        return {"sequence": sequence, "confident": [t is not None for t in sequence],
                "start_known": self.cycle_start_seen,
                "complete": self.cycle_start_seen and all(t is not None for t in sequence),
                "cycles": round(self.tag_view_time / ((TAG_COUNT + 1) * TAG_SECONDS), 2)}

    # ---- Bedienung -----------------------------------------------------------
    def toggle_depth_hold(self) -> None:
        self.hold_depth = None if self.hold_depth is not None else self.z
        self.note("Tiefe halten " + ("aus" if self.hold_depth is None else f"an bei {self.z:.2f} m"))

    def toggle_yaw_hold(self) -> None:
        self.hold_yaw = None if self.hold_yaw is not None else self.yaw
        self.note("Kurs halten " + ("aus" if self.hold_yaw is None
                                    else f"an bei {math.degrees(self.yaw) % 360:.0f} Grad"))

    def holds_off(self) -> None:
        self.hold_depth = self.hold_yaw = None

    # ---- Zeitschritt ---------------------------------------------------------
    def step(self, dt: float, control: Tuple[float, float, float, float],
             grip_open: float = 1.0) -> None:
        """Ein Schritt. control = surge, sway, yaw, heave in -1000..1000 wie im C-Befehl."""
        self.session_time += dt
        self.run_time += dt
        surge, sway, yaw, heave = (clamp(c, -1000.0, 1000.0) / 1000.0 for c in control)
        if self.run_over:
            surge = sway = yaw = heave = 0.0
        self._drive(dt, surge, sway, yaw, heave)
        self._gripper(dt, grip_open)
        self._balls(dt)
        if not self.run_over:
            self._task1(dt)
            self._task3(dt)
            if self.held is not None and self.transit == 0.0 and self.in_square("T2C"):
                self.transit = 1.0
                self.note("Transit: mit Ball im Zielbereich T2C  +1")
            if self.z > DIVED_Z:
                self.dived = True
            if self.rules and self.dived and self.z < BREACH_Z:
                self.run_over = "Oberflaeche durchbrochen"
                self.holds_off()
                self._keep_best()
                self.note(f"Task Run beendet: Oberflaeche durchbrochen ({self.total():.1f} Punkte). N = neuer Run")

    def _drive(self, dt: float, surge: float, sway: float, yaw: float, heave: float) -> None:
        # Halte-Regler wie Stage 6: Stick fuehrt, beim Loslassen gilt der neue Wert.
        # Die Firmware gleicht die Anlaufschwelle der Thruster aus (DBC); hier ebenso.
        start = self.thruster_start

        def lifted(value: float) -> float:
            if abs(value) < 0.01:
                return 0.0
            return math.copysign(start + (1.0 - start) * abs(value), value)

        hold_heave = hold_yaw = False
        if self.hold_depth is not None:
            if abs(heave) > 0.02:
                self.hold_depth = self.z
            else:
                heave = lifted(clamp(HOLD_D_KP * (self.z - self.hold_depth) + HOLD_D_KD * self.w, -1.0, 1.0))
                hold_heave = True
        if self.hold_yaw is not None:
            if abs(yaw) > 0.02:
                self.hold_yaw = self.yaw
            else:
                yaw = clamp(HOLD_Y_KP * wrap_pi(self.hold_yaw - self.yaw) - HOLD_Y_KD * self.r, -1.0, 1.0)
                hold_yaw = True

        # Mischer wie in der Firmware (T1 vorn links, T2 vorn rechts, T3 hinten links,
        # T4 hinten rechts), danach Rueckwaertsschub etwas schwaecher als vorwaerts.
        eff = self.reverse_eff
        if hold_yaw:
            # Kursregler: Anteil je Thruster ueber die Anlaufschwelle heben, wenn sonst nichts anliegt
            base = max(abs(surge) + abs(sway), 0.0)
            yaw = lifted(yaw) if base < start else yaw
        thrust = [clamp(t, -1.0, 1.0) for t in (surge + sway + yaw, surge - sway - yaw,
                                                surge - sway + yaw, surge + sway - yaw)]
        thrust = [0.0 if abs(t) < start else t for t in thrust]
        if not hold_heave and abs(heave) < start:
            heave = 0.0
        t1, t2, t3, t4 = (t if t >= 0.0 else t * eff for t in thrust)
        f_surge = (t1 + t2 + t3 + t4) / 4.0
        f_sway = (t1 - t2 - t3 + t4) / 4.0
        m_yaw = (t1 - t2 + t3 - t4) / 4.0
        f_up = heave if heave >= 0.0 else heave * eff

        k = self.disturbance
        du = A_SURGE * (f_surge - self.u * abs(self.u) / V_SURGE ** 2) - LIN_DAMP * self.u + self.r * self.v
        dv = A_SWAY * (f_sway - self.v * abs(self.v) / V_SWAY ** 2) - LIN_DAMP * self.v - self.r * self.u
        dw = A_HEAVE * (-f_up - self.w * abs(self.w) / V_HEAVE ** 2) - LIN_DAMP * self.w - BUOYANCY
        dr = (A_YAW * (m_yaw - self.r * abs(self.r) / R_YAW ** 2) - LIN_DAMP_YAW * self.r
              + k * self.rng.gauss(0.0, 0.25))
        self.u += du * dt
        self.v += dv * dt
        self.w += dw * dt
        self.r += dr * dt
        self.yaw = wrap_pi(self.yaw + self.r * dt)

        # langsame Stroemung (Ornstein-Uhlenbeck), ein bis zwei cm/s
        self.cur_x += (-self.cur_x / 6.0) * dt + k * self.rng.gauss(0.0, 0.006) * math.sqrt(dt)
        self.cur_y += (-self.cur_y / 6.0) * dt + k * self.rng.gauss(0.0, 0.006) * math.sqrt(dt)

        c, s = math.cos(self.yaw), math.sin(self.yaw)
        vx = self.u * c - self.v * s
        vy = self.u * s + self.v * c
        self.x += (vx + self.cur_x) * dt
        self.y += (vy + self.cur_y) * dt
        self.z += self.w * dt

        # Lage nur zur Anschauung: nickt beim Beschleunigen, rollt beim Querfahren
        self.pitch += (clamp(0.10 * du, -0.12, 0.12) - self.pitch) * min(1.0, dt / 0.35)
        self.roll += (clamp(0.12 * dv, -0.12, 0.12) - self.roll) * min(1.0, dt / 0.35)

        # Oberflaeche und Boden
        if self.z < SURFACE_Z - 0.01:
            self.z, self.w = SURFACE_Z - 0.01, max(self.w, 0.0)
        floor = self.depth - FLOOR_CLEAR
        if self.z > floor:
            self.z, self.w = floor, min(self.w, 0.0)

        # Waende: Ecken des Rahmens und die Greiferspitze duerfen nicht hinaus
        for bx, by in ((ROV_HALF_L, ROV_HALF_W), (ROV_HALF_L, -ROV_HALF_W), (-ROV_HALF_L, ROV_HALF_W),
                       (-ROV_HALF_L, -ROV_HALF_W), (GRIP_TIP_X, 0.0)):
            wx = self.x + bx * c - by * s
            wy = self.y + bx * s + by * c
            if wx < 0.0:
                self.x -= wx
                vx = max(vx, 0.0)
            elif wx > POOL_X:
                self.x -= wx - POOL_X
                vx = min(vx, 0.0)
            if wy < 0.0:
                self.y -= wy
                vy = max(vy, 0.0)
            elif wy > POOL_Y:
                self.y -= wy - POOL_Y
                vy = min(vy, 0.0)

        # Torpfosten (nur wenn das ROV tief genug ist, um sie zu beruehren)
        if self.z + ROV_HALF_H > self.depth - GATE_HEIGHT:
            reach = ROV_HALF_W + POST_RADIUS
            for gate in GATES:
                for px, py in (gate.red, gate.green):
                    ox, oy = self.x - px, self.y - py
                    dist = math.hypot(ox, oy)
                    if 1e-6 < dist < reach:
                        nx, ny = ox / dist, oy / dist
                        self.x, self.y = px + nx * reach, py + ny * reach
                        inward = vx * nx + vy * ny
                        if inward < 0.0:
                            vx -= inward * nx
                            vy -= inward * ny
        self.u = vx * c + vy * s
        self.v = -vx * s + vy * c

    def _gripper(self, dt: float, grip_open: float) -> None:
        closing = grip_open < self.grip_open - 1e-6
        self.grip_open = clamp(grip_open, 0.0, 1.0)
        gap = self.jaw_gap()
        if self.held is not None:
            if gap > RELEASE_GAP:                    # Backen weiter offen als der Ball: faellt
                ball = self.held
                ball.held, ball.falling = False, True
                c, s = math.cos(self.yaw), math.sin(self.yaw)
                ball.vx = self.u * c - self.v * s
                ball.vy = self.u * s + self.v * c
                self.held = None
                self.note("Ball losgelassen")
            return
        if not closing or gap > GRAB_GAP:
            return
        ex, ey, ez = self.axes()
        gx, gy, gz = self.body_to_world(GRAB_POINT)
        for ball in self.balls:
            if ball.falling:
                continue
            d = (ball.x - gx, ball.y - gy, ball.z - gz)
            fwd = d[0] * ex[0] + d[1] * ex[1] + d[2] * ex[2]
            lat = d[0] * ey[0] + d[1] * ey[1] + d[2] * ey[2]
            ver = d[0] * ez[0] + d[1] * ez[1] + d[2] * ez[2]
            if self.in_grab_zone((fwd, lat, ver)):
                self.held = ball
                ball.held = True
                if not self.run_over:
                    gained = 1.5 if ball.on_rack else 1.0
                    if gained > self.pickup:
                        self.pickup = gained
                    self.note(("Ball vom Rack gegriffen  +1,5" if ball.on_rack
                               else "Ball vom Boden gegriffen  +1"))
                ball.on_rack = False
                return

    @staticmethod
    def in_grab_zone(offset: Vec3) -> bool:
        fwd, lat, ver = offset
        return GRAB_FWD[0] <= fwd <= GRAB_FWD[1] and abs(lat) <= GRAB_LAT and abs(ver) <= GRAB_VER

    def guide(self) -> List[str]:
        """Naechster Schritt je Aufgabe, in der Reihenfolge des Project Plan."""
        n = len(self.tags_read)
        if n >= TAG_COUNT and self.cycle_start_seen:
            t1 = "T1 fertig: alle 10 Tags und die Reihenfolge, 7 Punkte"
        elif self.tag_in_view:
            t1 = f"T1: stillhalten (LB und RB), Tags {n}/10" + ("" if self.cycle_start_seen else ", auf weissen Schirm warten")
        elif self.in_square("T1", 0.5):
            t1 = "T1: Display ins Bild bringen, Tiefe ca. 0,5 m, naeher als 1,4 m"
        else:
            t1 = "T1: vor das Display fahren (obere Wand, Mitte), ca. 60 cm Abstand"
        if self.held is not None and self.transit == 0.0:
            t2 = "T2: mit dem Ball nach links unten ins Quadrat T2C fahren (+1)"
        elif self.held is not None:
            t2 = "T2: ueber die Scheibe, absinken, LT/G oeffnet: Blau 4, Gelb 3, Rot 2"
        elif self.dropoff >= 4.0:
            t2 = "T2 fertig: Ball im blauen Korb"
        elif self.dropoff > 0.0:
            t2 = "T2: Ball liegt in der Scheibe. Mehr Punkte: neuen Ball in Blau legen"
        elif self.pickup > 0.0:
            t2 = "T2: Ball verloren. Neuen holen (Rack oder Boden) und zur Scheibe"
        else:
            t2 = "T2: Ball holen, Rack rechts unten (+1,5) oder Boden (+1): RT/T"
        missing = [name for name in GATE_ORDER if name not in self.gate_log]
        if self.clean_stop:
            t3 = "T3 fertig"
        elif not missing:
            t3 = "T3: in T3B (rechts oben) anhalten und still stehen (+1)"
        elif missing[0] == "lila":
            t3 = "T3: Start in T3A (links oben), lila Tor nach rechts, tief bleiben"
        elif missing[0] == "orange":
            t3 = "T3: weiter zum orangen Tor (unten Mitte), von links nach rechts"
        else:
            t3 = "T3: weiter zum gelben Tor (rechts oben), von links nach rechts"
        return [t1, t2, t3]

    def grab_offset(self) -> Optional[Vec3]:
        """Lage des naechsten freien Balls zum Greifpunkt (vor, rechts, unter), in Metern."""
        ex, ey, ez = self.axes()
        gx, gy, gz = self.body_to_world(GRAB_POINT)
        best: Optional[Vec3] = None
        best_d = 0.6
        for ball in self.balls:
            if ball.held or ball.falling:
                continue
            d = (ball.x - gx, ball.y - gy, ball.z - gz)
            dist = math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2)
            if dist < best_d:
                best_d = dist
                best = (d[0] * ex[0] + d[1] * ex[1] + d[2] * ex[2],
                        d[0] * ey[0] + d[1] * ey[1] + d[2] * ey[2],
                        d[0] * ez[0] + d[1] * ez[1] + d[2] * ez[2])
        return best

    def _balls(self, dt: float) -> None:
        if self.held is not None:
            self.held.x, self.held.y, self.held.z = self.body_to_world(GRAB_POINT)
        for ball in self.balls:
            if not ball.falling:
                continue
            ball.x = clamp(ball.x + ball.vx * dt, BALL_R, POOL_X - BALL_R)
            ball.y = clamp(ball.y + ball.vy * dt, BALL_R, POOL_Y - BALL_R)
            decay = math.exp(-dt / 0.5)
            ball.vx *= decay
            ball.vy *= decay
            ball.z += BALL_SINK * dt
            if ball.z >= self.depth - BALL_R:
                ball.z = self.depth - BALL_R
                ball.falling = False
                self._landed(ball)

    def _landed(self, ball: Ball) -> None:
        dist = math.hypot(ball.x - TARGET_POS[0], ball.y - TARGET_POS[1])
        # Dropoff ist im Plan mit AND bewertet. Gelesen wie die Koerbe stehen
        # (ineinander): Blau liegt auch im gelben und roten Korb = 1 + 1 + 2.
        value, where = 0.0, ""
        if dist < TARGET_RADII[0][1] - 0.01:
            value, where = 4.0, "im blauen Korb (Bullseye)"
        elif dist < TARGET_RADII[1][1] - 0.01:
            value, where = 3.0, "im gelben Korb"
        elif dist < TARGET_RADII[2][1] - 0.01:
            value, where = 2.0, "im roten Korb"
        if self.run_over:
            return
        if value > 0.0:
            ball.scored = value
            self.dropoff = max(self.dropoff, value)
            self.note(f"Ball liegt {where}  +{value:.0f}")
        else:
            self.note(f"Ball liegt am Boden, {dist * 100:.0f} cm neben der Scheibenmitte")

    def _task1(self, dt: float) -> None:
        self.tag_in_view, self.tag_px = self.tag_view()
        tag = self.tag_now()
        if not self.tag_in_view:
            self._dwell, self._dwell_id = 0.0, None
            return
        self.tag_view_time += dt
        if tag != self._dwell_id:
            self._dwell, self._dwell_id = 0.0, tag
        self._dwell += dt
        if self._dwell < TAG_DWELL:
            return
        if tag is None:
            if not self.cycle_start_seen:
                self.cycle_start_seen = True
                self.note("Weisser Schirm gesehen: Beginn der Reihenfolge bekannt")
        elif tag not in self.tags_read:
            self.tags_read.append(tag)
            self.note(f"Tag {tag} gelesen ({len(self.tags_read)} von {TAG_COUNT})")

    def tags_in_order(self) -> List[int]:
        """Gelesene Tags in der Reihenfolge der Anzeige."""
        return [t for t in self.tag_sequence if t in self.tags_read]

    def _task3(self, dt: float) -> None:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        vx = self.u * c - self.v * s + self.cur_x
        vy = self.u * s + self.v * c + self.cur_y
        px, py = self.x - vx * dt, self.y - vy * dt       # Ort vor diesem Schritt
        for gate in GATES:
            fx, fy = gate.forward
            rx, ry = gate.right
            before = (px - gate.red[0]) * fx + (py - gate.red[1]) * fy
            after = (self.x - gate.red[0]) * fx + (self.y - gate.red[1]) * fy
            if (before < 0.0) == (after < 0.0):
                continue
            lateral = (self.x - gate.red[0]) * rx + (self.y - gate.red[1]) * ry
            if not 0.0 < lateral < SQUARE:
                continue
            if self.z < self.depth - GATE_HEIGHT:
                self.note(f"Ueber das Tor {gate.name} hinweg gefahren: zaehlt nicht (zu flach)")
            elif after < 0.0:
                self.note(f"Tor {gate.name} von der falschen Seite: Rot muss links sein")
            else:
                first = gate.name not in self.gate_log
                self.gate_log.append(gate.name)
                text = f"Tor {gate.name} durchfahren" + ("  +1" if first else " (schon gezaehlt)")
                if self.gate_log == GATE_ORDER:
                    text += ", Reihenfolge stimmt  +2"
                self.note(text)
        # Clean Stop: nach mindestens einem Tor in T3B zur Ruhe kommen
        if self.clean_stop or not self.gate_log:
            return
        speed = math.hypot(self.u, self.v)
        if self.in_square("T3B", 0.0) and speed < 0.04 and abs(self.r) < 0.12 and abs(self.w) < 0.04:
            self._still += dt
            if self._still >= 1.5:
                self.clean_stop = True
                self.note("Clean Stop in T3B  +1")
        else:
            self._still = 0.0


# ---- ArUco DICT_4X4_50 ---------------------------------------------------------
# Die 16 Datenbits jeder ID, zeilenweise von oben links, 1 = weiss. Einmal mit
# OpenCV erzeugt (cv2.aruco.generateImageMarker), damit der Simulator ohne OpenCV laeuft.
ARUCO_4X4_50 = (
    46386, 3994, 13101, 39238, 21662, 31181, 40494, 50418, 65242, 53078,
    63889, 4519, 3767, 10767, 9393, 9790, 18021, 26112, 27742, 30383,
    34443, 45099, 52437, 56706, 65095, 38001, 44260, 42324, 8483, 13423,
    17429, 22450, 40655, 61643, 2222, 2345, 6261, 1279, 3574, 7258,
    5912, 10792, 12940, 14514, 9448, 12011, 11583, 19300, 20526, 20499,
)


def aruco_cells(tag_id: int) -> List[List[int]]:
    """4 x 4 Datenzellen eines Tags (1 = weiss); der schwarze Rand kommt aussen herum."""
    bits = ARUCO_4X4_50[tag_id]
    return [[(bits >> (15 - (row * 4 + col))) & 1 for col in range(4)] for row in range(4)]
