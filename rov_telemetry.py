"""Sensorzeilen der ESP32-Firmware auswerten und die Lage als 3D-Quader zeichnen.

Die Firmware (Stage 5 und 6) rechnet Roll/Pitch/Yaw selbst (Komplementaerfilter
im ESP32, feste Abtastrate) und schickt sie in der SENS-Zeile:

    SENS depth=0.412m p=1053.4mbar T=27.1C | roll=1.0 pitch=-2.0 yaw=33.0 deg
         | acc=..,..,.. m/s2 | gyro=..,..,.. dps | hold=D:0.80,Y:off | u=12,0

Der Teil ab "hold=" kommt nur von Stage 6. Dieses Modul braucht kein pygame und
laesst sich deshalb ohne Fenster testen (tests/test_pc_side.py).
"""
import math
import re
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

_FLOAT = r"[+-]?\d+(?:\.\d+)?"
_RE = {
    "depth": re.compile(rf"depth=({_FLOAT})m"),
    "pressure": re.compile(rf"p=({_FLOAT})mbar"),
    "temp": re.compile(rf"T=({_FLOAT})C"),
    "roll": re.compile(rf"roll=({_FLOAT})"),
    "pitch": re.compile(rf"pitch=({_FLOAT})"),
    "yaw": re.compile(rf"yaw=({_FLOAT})"),
}
_RE_VEC = {
    "acc": re.compile(rf"acc=({_FLOAT}),({_FLOAT}),({_FLOAT})"),
    "gyro": re.compile(rf"gyro=({_FLOAT}),({_FLOAT}),({_FLOAT})"),
}
_RE_HOLD = re.compile(rf"hold=D:(off|{_FLOAT}),Y:(off|{_FLOAT})")
_RE_U = re.compile(r"u=(-?\d+),(-?\d+)")


@dataclass
class Sens:
    """Eine SENS-Zeile. None = Wert fehlt (Sensor nicht da)."""
    depth: Optional[float] = None
    pressure: Optional[float] = None
    temp: Optional[float] = None
    roll: Optional[float] = None
    pitch: Optional[float] = None
    yaw: Optional[float] = None
    acc: Optional[Tuple[float, float, float]] = None
    gyro: Optional[Tuple[float, float, float]] = None
    stage6: bool = False                 # Firmware kann Tiefe/Kurs halten
    hold_depth: Optional[float] = None   # Zieltiefe in m, None = aus
    hold_yaw: Optional[float] = None     # Zielkurs in Grad, None = aus
    u_heave: int = 0                     # Stellgroessen der Regler, -1000..1000
    u_yaw: int = 0
    rx_time: float = field(default_factory=time.monotonic)
    raw: str = ""

    def age(self, now: Optional[float] = None) -> float:
        return (time.monotonic() if now is None else now) - self.rx_time


def parse_sens(line: str) -> Optional[Sens]:
    """SENS-Zeile -> Sens, sonst None. Unbekannte Teile werden ignoriert."""
    if not line.startswith("SENS"):
        return None
    sens = Sens(raw=line)
    for key, pattern in _RE.items():
        match = pattern.search(line)
        if match:
            setattr(sens, key, float(match.group(1)))
    for key, pattern in _RE_VEC.items():
        match = pattern.search(line)
        if match:
            setattr(sens, key, tuple(float(g) for g in match.groups()))
    hold = _RE_HOLD.search(line)
    if hold:
        sens.stage6 = True
        sens.hold_depth = None if hold.group(1) == "off" else float(hold.group(1))
        sens.hold_yaw = None if hold.group(2) == "off" else float(hold.group(2))
    u = _RE_U.search(line)
    if u:
        sens.u_heave, sens.u_yaw = int(u.group(1)), int(u.group(2))
    return sens


# ---- 3D-Quader ---------------------------------------------------------------
# Koerperachsen: +X nach vorn, +Y nach rechts, +Z nach unten.
Vec3 = Tuple[float, float, float]
BOX = (1.0, 0.7, 0.35)   # halbe Laenge, Breite, Hoehe (Form des ROV, nur zur Anzeige)


def rotate(point: Vec3, roll_deg: float, pitch_deg: float, yaw_deg: float) -> Vec3:
    """Koerper -> Welt: erst Roll (um X), dann Pitch (um Y), dann Yaw (um Z)."""
    x, y, z = point
    r, p, w = math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg)
    y, z = y * math.cos(r) - z * math.sin(r), y * math.sin(r) + z * math.cos(r)
    x, z = x * math.cos(p) + z * math.sin(p), -x * math.sin(p) + z * math.cos(p)
    x, y = x * math.cos(w) - y * math.sin(w), x * math.sin(w) + y * math.cos(w)
    return x, y, z


def _project(point: Vec3, center: Tuple[int, int], scale: float) -> Tuple[Tuple[int, int], float]:
    """Blick von schraeg hinten oben (Kamera hinter dem ROV). Gibt Bildpunkt und Tiefe."""
    x, y, z = point
    elev = math.radians(28.0)
    # Bild rechts = Welt +Y, Bild oben = Welt -Z und etwas +X (nach vorn = nach hinten ins Bild)
    sx = y
    sy = -(-z) * math.cos(elev) - x * math.sin(elev)
    depth = x * math.cos(elev) - (-z) * math.sin(elev)   # groesser = weiter weg
    return (int(center[0] + scale * sx), int(center[1] + scale * sy)), depth


def cuboid_faces(roll: float, pitch: float, yaw: float, center: Tuple[int, int], scale: float):
    """Flaechen des Quaders, von hinten nach vorn sortiert: [(Punkte, Farbe), ...]."""
    a, b, c = BOX
    corners = [(sx * a, sy * b, sz * c) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    index = {corner: i for i, corner in enumerate(corners)}
    world = [rotate(corner, roll, pitch, yaw) for corner in corners]
    screen = [_project(p, center, scale) for p in world]

    def face(axis: int, sign: int, color):
        pts = [corner for corner in corners if (corner[axis] > 0) == (sign > 0)]
        # Reihenfolge rund um die Flaeche
        other = [i for i in range(3) if i != axis]
        pts.sort(key=lambda q: math.atan2(q[other[1]], q[other[0]]))
        ids = [index[q] for q in pts]
        depth = sum(screen[i][1] for i in ids) / 4.0
        return depth, [screen[i][0] for i in ids], color

    faces = [
        face(0, +1, (255, 170, 60)),    # vorn: orange
        face(0, -1, (70, 80, 95)),      # hinten
        face(1, +1, (60, 190, 110)),    # rechts: gruen (Steuerbord)
        face(1, -1, (210, 70, 70)),     # links: rot (Backbord)
        face(2, -1, (110, 160, 230)),   # oben: blau
        face(2, +1, (45, 55, 70)),      # unten
    ]
    faces.sort(key=lambda f: f[0], reverse=True)   # weit weg zuerst zeichnen
    return [(pts, color) for _, pts, color in faces]


def nose_line(roll: float, pitch: float, yaw: float, center: Tuple[int, int], scale: float):
    """Linie von der Mitte nach vorn (zeigt die Fahrtrichtung)."""
    tip = rotate((1.7 * BOX[0], 0.0, 0.0), roll, pitch, yaw)
    return center, _project(tip, center, scale)[0]


def wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0
