"""Task 1 (Dynamic Inspection) ohne Handsteuerung: vor dem Display stehen
bleiben, bis die Reihenfolge der 10 Tags sicher gelesen ist.

Aufteilung:
- ESP32 (Firmware Stage 6): haelt Tiefe und Kurs (Regler mit 50 Hz).
- Pi (camera_stream.py --vision): findet den Tag und zaehlt die Reihenfolge mit.
- Laptop (dieses Modul): schiebt das ROV so, dass der Tag in der Bildmitte und
  in der gewuenschten Groesse bleibt (seitlich, vor/zurueck, Zieltiefe).

Die Tag-Kante ist 8 cm lang. Daraus folgt aus der Pixelgroesse des Tags direkt,
wie viele Meter eine Ablage in Pixeln bedeutet - ohne Kamerakalibrierung.

Alle Zahlen in Task1Config sind Startwerte aus der Simulation
(tests/test_pc_side.py) und muessen am Becken eingestellt werden.
"""
import http.client
import json
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

Control = Tuple[int, int, int, int]   # surge, sway, yaw, heave


class VisionClient(threading.Thread):
    """Fragt den Kamera-Server des Pi im Hintergrund ab (blockiert die Steuerung nie)."""

    def __init__(self, host: str, port: int = 8081, rate_hz: float = 15.0) -> None:
        super().__init__(daemon=True)
        self.host, self.port, self.period = host, port, 1.0 / rate_hz
        self._lock = threading.Lock()
        self._posts: List[str] = []
        self.det: dict = {}
        self.det_time = 0.0       # Empfangszeit des letzten NEUEN Bildes (monotonic)
        self._det_seq = None
        self.sequence: dict = {}
        self.health: dict = {}
        self.ok = False
        self.error = "noch keine Verbindung"
        self._stop = threading.Event()

    def post(self, path: str) -> None:
        with self._lock:
            self._posts.append(path)

    def stop(self) -> None:
        self._stop.set()

    def snapshot(self):
        with self._lock:
            return dict(self.det), self.det_time, dict(self.sequence), dict(self.health), self.ok

    def _request(self, conn, method: str, path: str) -> dict:
        conn.request(method, path)
        response = conn.getresponse()
        body = response.read()
        if response.status != 200:
            raise OSError(f"HTTP {response.status} bei {path}")
        return json.loads(body) if body else {}

    def run(self) -> None:
        conn = None
        n = 0
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                if conn is None:
                    conn = http.client.HTTPConnection(self.host, self.port, timeout=0.6)
                with self._lock:
                    posts, self._posts = self._posts, []
                for path in posts:
                    self._request(conn, "POST", path)
                det = self._request(conn, "GET", "/detections")
                seq = self._request(conn, "GET", "/sequence") if n % 5 == 0 else None
                health = self._request(conn, "GET", "/health") if n % 30 == 0 else None
                with self._lock:
                    if det.get("seq") != self._det_seq:   # nur neue Bilder zaehlen als frisch
                        self._det_seq = det.get("seq")
                        self.det_time = time.monotonic()
                    self.det = det
                    if seq is not None:
                        self.sequence = seq
                    if health is not None:
                        self.health = health
                    self.ok, self.error = True, ""
                n += 1
            except (OSError, ValueError, http.client.HTTPException) as error:
                with self._lock:
                    self.ok, self.error = False, str(error)
                if conn is not None:
                    conn.close()
                conn = None
                time.sleep(0.5)
            time.sleep(max(0.0, self.period - (time.monotonic() - started)))


@dataclass
class Task1Config:
    tag_size_m: float = 0.08        # Kantenlaenge des Tags laut Project Plan
    target_rel_size: float = 0.14   # Tag-Kante / Bildbreite im Sollabstand (640 px -> ca. 90 px)
    size_tol: float = 0.20          # +-20 % Groesse gelten als "Abstand passt"
    xy_deadband_m: float = 0.04     # seitliche Ablage, die nicht korrigiert wird
    min_cmd: int = 170              # kleinster Fahrbefehl, bei dem die Thruster sicher anlaufen
    max_cmd: int = 300              # groesster Fahrbefehl im Automatikmodus (von 1000)
    k_sway: float = 700.0           # Befehl je Meter seitlicher Ablage (zusaetzlich zu min_cmd)
    k_surge: float = 260.0          # Befehl je 100 % Groessenfehler
    depth_deadband_m: float = 0.03
    depth_step_m: float = 0.08      # groesste Aenderung der Zieltiefe pro Schritt
    depth_period_s: float = 0.8     # Abstand der Zieltiefen-Schritte
    depth_min_m: float = 0.10
    depth_max_m: float = 2.50
    stale_s: float = 0.45           # aelter als das: Bild gilt als veraltet
    lost_s: float = 6.0             # so lange ohne Tag: Suchen (das weisse Bild dauert nur 2 s)
    search_step_deg: float = 20.0   # Kursschritt beim Suchen
    search_range_deg: float = 60.0  # hoechstens so weit vom Startkurs wegdrehen
    search_period_s: float = 2.5
    min_cycles: float = 2.0         # mindestens so viele Zyklen mitlesen (ein Zyklus = 22 s)
    timeout_s: float = 240.0        # danach aufhoeren (Ergebnis bleibt stehen)


class Task1Autonomy:
    """Zustaende: AUS -> SUCHEN <-> HALTEN -> FERTIG."""

    def __init__(self, config: Optional[Task1Config] = None) -> None:
        self.cfg = config or Task1Config()
        self.state = "AUS"
        self.status = ""
        self.result: List[Optional[int]] = []
        self._t_start = 0.0
        self._t_seen = 0.0
        self._t_depth = 0.0
        self._t_search = 0.0
        self._search_dir = 1.0
        self._search_off = 0.0
        self._yaw0: Optional[float] = None

    @property
    def active(self) -> bool:
        return self.state in ("SUCHEN", "HALTEN")

    def start(self, now: float, sens) -> List[str]:
        """Befehle, die beim Einschalten einmal zu senden sind. sens = letzte SENS-Zeile."""
        if sens is None or not sens.stage6:
            self.status = "Automatik braucht Firmware Stage 6 (Tiefe/Kurs halten)"
            return []
        if sens.depth is None or sens.yaw is None:
            self.status = "Automatik braucht Tiefensensor und IMU"
            return []
        self.state = "SUCHEN"
        self.status = "suche das Display"
        self.result = []
        self._t_start = self._t_seen = self._t_search = now
        self._t_depth = now
        self._search_off = 0.0
        self._yaw0 = sens.yaw
        commands = []
        if sens.hold_depth is None:
            commands.append("HOLD,D,1")
        if sens.hold_yaw is None:
            commands.append("HOLD,Y,1")
        return commands

    def stop(self, reason: str = "") -> None:
        if self.state != "AUS":
            self.state = "AUS"
            self.status = reason or "Automatik aus"

    def _push(self, error: float, deadband: float, gain: float) -> int:
        """Fahrbefehl: Null in der Totzone, sonst Mindestbefehl plus Anteil je Fehler."""
        if abs(error) <= deadband:
            return 0
        value = self.cfg.min_cmd + gain * (abs(error) - deadband)
        value = min(value, self.cfg.max_cmd)
        return int(value if error > 0 else -value)

    def step(self, now: float, sens, det: dict, det_time: float,
             sequence: dict) -> Tuple[Control, List[str]]:
        """Ein Regelschritt. Gibt (Fahrbefehl, zusaetzliche Befehle) zurueck."""
        zero: Control = (0, 0, 0, 0)
        if not self.active:
            return zero, []
        cfg = self.cfg
        if sens is None or sens.age(now) > 1.0 or sens.depth is None or sens.yaw is None:
            self.stop("Automatik aus: keine Sensordaten")
            return zero, []
        if sens.hold_depth is None and now - self._t_start > 2.0:
            self.stop("Automatik aus: Tiefe-Halten wurde von der Firmware abgeschaltet")
            return zero, []

        # fertig, sobald die Reihenfolge vollstaendig und sicher ist
        if sequence.get("complete") and all(sequence.get("confident", [False])) \
                and sequence.get("cycles", 0.0) >= cfg.min_cycles:
            self.state = "FERTIG"
            self.result = list(sequence.get("sequence", []))
            self.status = "FERTIG: " + " ".join(str(v) for v in self.result)
            return zero, []
        if now - self._t_start > cfg.timeout_s:
            self.state = "FERTIG"
            self.result = list(sequence.get("sequence", []))
            self.status = "Zeit abgelaufen, Stand: " + " ".join("__" if v is None else str(v) for v in self.result)
            return zero, []

        fresh = det_time > 0 and now - det_time <= cfg.stale_s
        tags = (det.get("aruco") or []) if fresh else []
        commands: List[str] = []
        if not tags:
            lost = now - self._t_seen
            if lost < cfg.lost_s:
                self.status = f"Tag kurz nicht sichtbar ({lost:.1f} s), halte Position"
                return zero, []
            # Suchen: Kurs schrittweise hin- und herdrehen, Tiefe bleibt
            self.state = "SUCHEN"
            if now - self._t_search >= cfg.search_period_s and self._yaw0 is not None:
                self._t_search = now
                nxt = self._search_off + self._search_dir * cfg.search_step_deg
                if abs(nxt) > cfg.search_range_deg:
                    self._search_dir = -self._search_dir
                    nxt = self._search_off + self._search_dir * cfg.search_step_deg
                self._search_off = nxt
                target = (self._yaw0 + nxt + 180.0) % 360.0 - 180.0
                commands.append(f"HOLD,Y,1,{target:.1f}")
            self.status = f"suche das Display (Kurs {self._search_off:+.0f} Grad)"
            return zero, commands

        tag = max(tags, key=lambda t: t.get("size", 0.0))
        width = float(det.get("width") or 640)
        height = float(det.get("height") or 480)
        size = max(float(tag["size"]), 1.0)
        if self.state == "SUCHEN":
            # Display gefunden: ab hier gilt der aktuelle Kurs
            self._yaw0 = sens.yaw
            self._search_off = 0.0
            commands.append("HOLD,Y,1")
        self.state = "HALTEN"
        self._t_seen = now
        m_per_px = cfg.tag_size_m / size
        off_x = (float(tag["cx"]) - width / 2.0) * m_per_px    # + = Tag rechts von der Mitte
        off_y = (float(tag["cy"]) - height / 2.0) * m_per_px   # + = Tag unterhalb der Mitte
        size_err = cfg.target_rel_size / (size / width) - 1.0   # + = zu weit weg

        sway = self._push(off_x, cfg.xy_deadband_m, cfg.k_sway)
        surge = self._push(size_err, cfg.size_tol, cfg.k_surge)
        # erst grob mittig, dann annaehern (sonst wandert der Tag aus dem Bild)
        if abs(off_x) > 3.0 * cfg.xy_deadband_m or abs(off_y) > 0.25:
            surge = min(surge, 0)

        if abs(off_y) > cfg.depth_deadband_m and now - self._t_depth >= cfg.depth_period_s:
            self._t_depth = now
            step = max(-cfg.depth_step_m, min(cfg.depth_step_m, off_y))
            target = max(cfg.depth_min_m, min(cfg.depth_max_m, sens.depth + step))
            commands.append(f"HOLD,D,1,{target:.2f}")

        cycles = sequence.get("cycles", 0.0)
        known = sum(1 for v in sequence.get("sequence", []) if v is not None)
        self.status = (f"halte Position: seitlich {off_x * 100:+.0f} cm, Hoehe {off_y * 100:+.0f} cm, "
                       f"Abstand {size_err * 100:+.0f} % | {known}/10 Tags, {cycles:.1f} Zyklen")
        return (surge, sway, 0, 0), commands
