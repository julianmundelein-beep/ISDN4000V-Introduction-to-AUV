"""Die Automatik aus rov_autonomy.py in der Simulation laufen lassen (ohne pygame).

Die Automatik bekommt hier dasselbe wie am echten ROV: eine SENS-Zeile (Tiefe,
Kurs, Halte-Zustand), die Erkennungsdaten des Kamera-Servers und den Stand der
Tag-Reihenfolge. Ihre Befehle (Fahrbefehl, HOLD, SERVO) wirken auf die
simulierte Welt. So laeuft im Simulator genau der Code, der spaeter das ROV faehrt.
"""
import math
from typing import List, Optional, Tuple

import sim_world as sw
from rov_autonomy import (BallPickup, ManoeuvreConfig, Task1Autonomy, Task1Config,
                          calibration_run, drop_run, gate_run, transit_run)
from rov_objects import DiscDrop, GatePass, ObjectConfig, build_mission, transit_drop
from rov_telemetry import Sens

Control = Tuple[int, int, int, int]

# Startlage je Automatik (x, y, Tiefe, Kurs in Grad): so stellt der Pilot das ROV in die Task Start Area
START_POSES = {
    "1": (1.83, 0.55, 0.50, -90.0),    # in T1, Bug zum Display
    "2": (3.05, 1.56, 0.60, 0.0),      # Bug in T2A/B, vor dem Rack
    "3": (3.43, 1.58, 0.30, 180.0),    # in T2A/B, Bug Richtung T2C, ueber Torhoehe
    "4": (0.31, 1.58, 0.55, -90.0),    # in T2C, Bug zur Zielscheibe
    "5": (0.30, 0.33, 0.72, 0.0),      # in T3A, Bug zum lila Tor, unter der Tor-Oberkante
    "6": (3.40, 0.60, 0.30, 180.0),    # Startzone: nach 4 s Fahrt und Ausrollen liegt das Display rechts vom ROV
    "b": (0.50, 1.60, 0.72, -80.0),    # in T2C, Scheibe schraeg voraus, tief genug, dass sie im Bild liegt
    "u": (3.05, 1.58, 0.72, 180.0),    # vor dem Rack, Bug zur Scheibenseite, Ball im Greifer
    "v": (0.70, 1.42, 0.72, 6.0),      # 1,1 m vor dem orangen Tor, seitlich versetzt und leicht schraeg
    "0": (3.40, 0.60, 0.30, 180.0),    # Kette: Startzone wie bei 6
}

# Taste -> Name (gleiche Tasten wie in joystick_pc.py)
AUTO_KEYS = {
    "1": "Task 1: Tags lesen",
    "2": "Task 2: Ball greifen",
    "3": "Task 2: Transit nach T2C",
    "4": "Task 2: Ablegen",
    "5": "Task 3: Tor 1",
    "6": "Task 1: Anfahrt und Tags lesen",
    "b": "Task 2: Ablegen nach Kamerabild",
    "v": "Task 3: Tor nach Kamerabild",
    "u": "Task 2: Transit und Ablegen nach Kamerabild",
    "0": "Kette: Tags, Ball, Ablegen, Tore",
    "7": "Kalibrierfahrt 1,5 s",
    "8": "Kalibrierfahrt 3 s",
    "9": "Kalibrierfahrt 6 s",
}


def ball_target(world: sw.World) -> Tuple[float, float, float, float]:
    """Soll-Lage des Balls im Bild (x, y, Radius als Anteile) und die Steigung ball_slope.

    Am echten ROV misst man das mit der Taste K. Hier folgt es aus der Geometrie.
    """
    dx = sw.GRAB_POINT[0] - sw.CAM_POS[0]
    dy = sw.GRAB_POINT[1] - sw.CAM_POS[1]
    dz = sw.GRAB_POINT[2] - sw.CAM_POS[2]
    ct, st = math.cos(world.cam_tilt), math.sin(world.cam_tilt)
    yc = dz * ct - dx * st
    zc = dx * ct + dz * st
    focal = 320.0 / math.tan(world.hfov / 2.0)
    radius = focal * sw.BALL_R / zc
    x = (320.0 + focal * dy / zc) / 640.0
    y = (240.0 + focal * yc / zc) / 480.0
    slope = (focal / radius) * math.tan(world.cam_tilt)
    return x, y, radius / 640.0, slope


def sim_config(world: sw.World, gripper=None) -> ManoeuvreConfig:
    cfg = ManoeuvreConfig()
    cfg.ball_x, cfg.ball_y, cfg.ball_r, cfg.ball_slope = ball_target(world)
    if gripper is not None:
        cfg.grip_output = gripper.output or cfg.grip_output
        cfg.grip_open_us, cfg.grip_closed_us = gripper.open_us, gripper.closed_us
    return cfg


def sim_object_config(world: sw.World) -> ObjectConfig:
    cfg = ObjectConfig()
    cfg.cam_f_px = 320.0 / math.tan(world.hfov / 2.0)
    cfg.cam_tilt_deg = math.degrees(world.cam_tilt)
    cfg.center_x = ball_target(world)[0]
    cfg.gate_depth_m = world.depth - 0.28        # Mitte der Toroeffnung
    return cfg


# Kette fuer das Becken der Skizze (Kurse relativ zum Startkurs, Startzone mit Bug nach links):
# Tags lesen, zum Rack, Ball greifen, ueber die Tore hinweg nach T2C, ablegen, die drei Tore.
SIM_PLAN = [
    {"aufgabe": "tags", "anfahrt": True},
    {"aufgabe": "strecke", "name": "zum Rack 1", "kurs": 180.0, "strecke_m": 0.95, "tiefe_m": 0.45},
    {"aufgabe": "strecke", "name": "zum Rack 2", "kurs": -90.0, "strecke_m": 0.95},
    {"aufgabe": "strecke", "name": "zum Rack 3", "kurs": 180.0, "tiefe_m": 0.72},
    {"aufgabe": "ball"},
    # Transit auf der Mittellinie des Beckens (y = 0,93): frei zwischen dem orangen Tor unten und den
    # Toren oben, und die Scheibe liegt genau voraus. Ueber die Tore hinweg geht es im flachen Becken nicht.
    {"aufgabe": "strecke", "name": "zur Mittellinie", "kurs": 90.0, "strecke_m": 0.62, "tiefe_m": 0.72},
    {"aufgabe": "strecke", "name": "Transit", "kurs": 0.0, "strecke_m": 1.50},
    {"aufgabe": "ablegen"},
    {"aufgabe": "strecke", "name": "ueber die Scheibe", "strecke_m": 0.55, "tiefe_m": 0.45},
    {"aufgabe": "strecke", "name": "nach T3A", "kurs": 90.0, "strecke_m": 0.60},
    {"aufgabe": "strecke", "name": "zum lila Tor", "kurs": 180.0, "tiefe_m": 0.72},
    {"aufgabe": "tor_zeit"},
    {"aufgabe": "strecke", "name": "zum orangen Tor", "kurs": -60.0, "strecke_m": 1.35},
    {"aufgabe": "strecke", "name": "vor das orange Tor", "kurs": 180.0},
    {"aufgabe": "tor", "farbe": "orange"},
    {"aufgabe": "strecke", "name": "zum gelben Tor", "kurs": 70.0, "strecke_m": 1.30},
    {"aufgabe": "strecke", "name": "vor das gelbe Tor", "kurs": 180.0},
    {"aufgabe": "tor", "farbe": "gelb"},
]


class SimAutopilot:
    def __init__(self, world: sw.World, gripper=None) -> None:
        self.world = world
        self.gripper = gripper
        self.task1_config = Task1Config()
        self.plan = SIM_PLAN
        self.auto = None
        self.name = ""
        self.servo_us: Optional[int] = None      # letzter SERVO-Befehl der Automatik
        self.key = ""
        self._start = (world.x, world.y)
        self._dropoff = 0.0

    @property
    def active(self) -> bool:
        return self.auto is not None and self.auto.active

    def status(self) -> str:
        if self.auto is None or not (self.auto.active or self.auto.status):
            return ""
        return f"Automatik [{self.auto.state}] {self.auto.status}"

    def sens(self, now: float) -> Sens:
        world = self.world
        return Sens(depth=world.z, yaw=math.degrees(world.yaw), roll=math.degrees(world.roll),
                    pitch=math.degrees(world.pitch), stage6=True, hold_depth=world.hold_depth,
                    hold_yaw=None if world.hold_yaw is None else math.degrees(world.hold_yaw), rx_time=now)

    def make(self, key: str):
        cfg = sim_config(self.world, self.gripper)
        if key == "1":
            return Task1Autonomy(self.task1_config)
        if key == "6":
            return Task1Autonomy(self.task1_config, approach=True)
        if key == "2":
            return BallPickup(cfg)
        if key == "3":
            return transit_run(cfg)
        if key == "4":
            return drop_run(cfg)
        if key == "5":
            return gate_run(cfg)
        if key == "b":
            return DiscDrop(sim_object_config(self.world), cfg)
        if key == "v":
            return GatePass(sim_object_config(self.world), cfg)
        if key == "u":
            return transit_drop(cfg, sim_object_config(self.world))
        if key == "0":
            return build_mission(self.plan, self.task1_config, cfg, sim_object_config(self.world))
        return calibration_run(cfg, {"7": 1.5, "8": 3.0, "9": 6.0}[key])

    def toggle(self, key: str, now: float, armed: bool = True) -> str:
        """Automatik starten oder die laufende abbrechen. Liefert eine Meldung."""
        if self.active:
            self.auto.stop("Automatik aus (Taste)")
            return self.auto.status
        if not armed:
            return "Automatik geht nur ARMED"
        self.auto = self.make(key)
        self.key, self.name = key, AUTO_KEYS[key]
        self._start = (self.world.x, self.world.y)
        self._dropoff = self.world.dropoff
        self.apply(self.auto.start(now, self.sens(now)))
        return f"Automatik gestartet: {self.name}" if self.auto.active else f"Automatik {self.name}: {self.auto.status}"

    def place(self, key: str) -> str:
        """ROV in die Startlage der Automatik setzen (zum Ueben ohne Anfahrt)."""
        if self.active:
            self.auto.stop("Automatik aus (Startlage)")
        world = self.world
        world.x, world.y, world.z, yaw = START_POSES[key]
        world.yaw = math.radians(yaw)
        world.u = world.v = world.w = world.r = 0.0
        if world.hold_depth is not None:
            world.hold_depth = world.z
        if world.hold_yaw is not None:
            world.hold_yaw = world.yaw
        return f"Startlage fuer {AUTO_KEYS[key]} (Taste {key} startet die Automatik)"

    def result(self) -> str:
        """Was die letzte Automatik in der Simulation erreicht hat."""
        world = self.world
        if self.key in ("1", "6"):
            return f"{len(world.tags_read)} von {sw.TAG_COUNT} Tags gelesen"
        if self.key == "2":
            return "Ball im Greifer" if world.held is not None else "kein Ball im Greifer"
        if self.key == "3":
            return "steht in T2C" if world.in_square("T2C") else "steht NICHT in T2C"
        if self.key == "0":
            return (f"{len(world.tags_read)} von {sw.TAG_COUNT} Tags, "
                    + ("Ball abgelegt" if world.dropoff > self._dropoff else "Ball NICHT abgelegt")
                    + f", Tore: {' '.join(world.gate_log) or 'keins'}, Punkte {world.total():.1f}")
        if self.key == "v":
            return f"Tor durchfahren: {world.gate_log[-1]}" if world.gate_log else "Tor NICHT gewertet"
        if self.key in ("4", "b", "u"):
            return "Ball liegt im Korb" if world.dropoff > self._dropoff else "Ball liegt NICHT im Korb"
        if self.key == "5":
            return "lila Tor durchfahren" if "lila" in world.gate_log else "Tor NICHT gewertet"
        return f"Strecke {self.distance():.2f} m"

    def distance(self) -> float:
        """Strecke seit dem Start der Automatik (fuer die Kalibrierfahrten)."""
        return math.hypot(self.world.x - self._start[0], self.world.y - self._start[1])

    def apply(self, lines: List[str]) -> None:
        world = self.world
        for line in lines:
            parts = line.split(",")
            if parts[0] == "HOLD":
                if parts[1] == "0":
                    world.holds_off()
                elif parts[1] == "D":
                    world.hold_depth = None if parts[2] == "0" else (float(parts[3]) if len(parts) > 3 else world.z)
                elif parts[1] == "Y":
                    world.hold_yaw = None if parts[2] == "0" else (
                        math.radians(float(parts[3])) if len(parts) > 3 else world.yaw)
            elif parts[0] == "SERVO":
                self.servo_us = int(parts[2])
                if self.gripper is not None:
                    self.gripper.us = float(self.servo_us)
                    self.gripper._sent = self.servo_us

    def step(self, now: float, pilot: Control, armed: bool = True) -> Tuple[Control, str]:
        """Fahrbefehl fuer diesen Schritt und eine Meldung, falls sich der Zustand aendert."""
        if not self.active:
            return pilot, ""
        if not armed or any(value != 0 for value in pilot):
            self.auto.stop("Automatik abgebrochen (Pilot hat eingegriffen)")
            return pilot, self.auto.status
        before = self.auto.state
        command, lines = self.auto.step(now, self.sens(now), self.world.detections(), now,
                                        self.world.sequence_info())
        self.apply(lines)
        message = f"Automatik [{self.auto.state}] {self.auto.status}" if self.auto.state != before else ""
        if self.auto.state == "FERTIG" and before != "FERTIG":
            message = f"Automatik fertig ({self.name}): {self.result()}"
        return command, message
