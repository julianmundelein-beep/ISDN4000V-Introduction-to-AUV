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
    min_cmd: int = 250              # kleinster Fahrbefehl, bei dem die Thruster sicher anlaufen (Trockentest 08.12.:
                                    # bei 200 liefen nicht alle an). Am Becken pruefen, Wert in autonomie.json.
    max_cmd: int = 360              # groesster Fahrbefehl im Automatikmodus (von 1000)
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
    # Anfahrt aus der Startzone (Taste 6): geradeaus, dabei abtauchen, dann drehen, danach wie Taste 1.
    approach_m: float = 0.0         # Strecke geradeaus in m; > 0: die Fahrzeit kommt aus den Kalibrierfahrten
                                    # (manoever.kal und manoever.cmd) und ersetzt approach_s
    approach_s: float = 4.0         # so viele Sekunden geradeaus (0 = nicht vorfahren)
    approach_cmd: int = 700         # Fahrbefehl dabei (von 1000)
    approach_dive_m: float = 0.20   # so viel tiefer als beim Start (+ = tiefer)
    approach_heading_deg: float = 0.0   # Geradeausfahrt um so viel Grad schraeg zum Startkurs (+ = nach rechts),
                                        # z. B. um an einem Tor vorbeizukommen; die Drehung danach endet trotzdem
                                        # bei Startkurs + approach_turn_deg
    approach_turn_deg: float = 90.0     # danach so weit drehen (+ = nach rechts)
    approach_turn_step_deg: float = 30.0    # in Schritten: die Firmware schaltet Kurs-Halten ab,
    approach_turn_period_s: float = 1.5     # wenn der Kursfehler 3 s lang ueber 45 Grad liegt
    approach_brake_s: float = 0.5   # am Ende der Geradeausfahrt so lange Gegenschub zum Bremsen (0 = aus)
    approach_brake_cmd: int = 1000  # Staerke des Gegenschubs (von 1000)
    approach_settle_s: float = 1.5  # ausrollen nach der Geradeausfahrt
    approach_yaw_tol_deg: float = 10.0
    approach_search_s: float = 3.0  # so lange nach der Anfahrt auf den Tag warten, dann suchen
    approach_depth_tol_m: float = 0.04  # Anfahrt: erst abtauchen; so genau muss die Tiefe stimmen, bevor es losgeht
    approach_depth_wait_s: float = 8.0  # laenger wird auf die Tiefe nicht gewartet
    # Tag aus der Ferne (viel kleiner als die Sollgroesse): dort liest die Kamera nur ab und zu.
    far_err: float = 0.5            # ab diesem Groessenfehler gilt "weit weg" (0.5 = 1,5-facher Sollabstand)
    far_x_rel: float = 0.25         # weit weg: annaehern, solange der Tag so nah an der Bildmitte liegt
    far_y_rel: float = 0.30         # (Anteil der Bildbreite bzw. -hoehe)
    far_creep_s: float = 3.0        # weit weg gesehen, dann verloren: so lange noch langsam weiter darauf zu
    # Nach der Anfahrt ist der Sollkurs bekannt (Startkurs + Drehung = senkrecht aufs Display). Wird das Display
    # bei einem deutlich anderen Kurs gesehen, steht das ROV seitlich versetzt: zurueck auf den Sollkurs und
    # seitlich in Richtung Display schieben, bis es von vorn im Bild ist.
    square_tol_deg: float = 15.0    # bis zu diesem Kursfehler gilt "von vorn gesehen"
    side_push_deg: float = 30.0     # erst schieben, wenn der Kurs so nah am Sollkurs ist
    side_max_s: float = 6.0         # so lange hoechstens seitlich schieben, dann suchen
    confirm_frames: int = 3         # Drehung abbrechen / seitlich schieben nur, wenn dieselbe Nummer in so vielen
                                    # Bildern hintereinander gelesen wurde (ein einzelnes Bild kann ein Fehlalarm sein)


class Task1Autonomy:
    """Zustaende: AUS -> [ANFAHRT ->] SUCHEN <-> HALTEN -> FERTIG; nach einer Anfahrt auch SEITLICH.

    approach=True (Taste 6): Start in der Startzone. Erst geradeaus und abtauchen, dann drehen
    (Werte approach_* in Task1Config), danach das Display suchen und davor halten wie sonst.
    """

    def __init__(self, config: Optional[Task1Config] = None, approach: bool = False) -> None:
        self.cfg = config or Task1Config()
        self.approach = approach
        self._turned = 0.0
        self._t_turn = 0.0
        self._yaw_start = 0.0
        self._phase, self._t_phase = "", 0.0
        self._depth_goal: Optional[float] = None
        self._creep = False             # Tag zuletzt weit weg und mittig gesehen: bei Verlust weiter darauf zu
        self._goal: Optional[float] = None  # Sollkurs senkrecht aufs Display (nur nach einer Anfahrt bekannt)
        self._side = 0
        self._t_side = 0.0
        self._conf_time = -1.0
        self._conf_id: Optional[int] = None
        self._conf_n = 0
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
        return self.state in ("ANFAHRT", "SEITLICH", "SUCHEN", "HALTEN")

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
        self._creep = False
        self._goal = None
        self._t_start = self._t_seen = self._t_search = now
        self._t_depth = now
        self._search_off = 0.0
        self._yaw0 = sens.yaw
        commands = []
        if sens.hold_depth is None:
            commands.append("HOLD,D,1")
        if sens.hold_yaw is None:
            commands.append("HOLD,Y,1")
        if self.approach:
            cfg = self.cfg
            self.state = "ANFAHRT"
            self.status = "Anfahrt: abtauchen, Kurs halten"
            self._yaw_start = sens.yaw
            self._turned = float(cfg.approach_heading_deg)     # so weit ist der Kurs schon vor der Fahrt gedreht
            self._t_turn = now
            if abs(self._turned) > 0.5:
                slant = (sens.yaw + self._turned + 180.0) % 360.0 - 180.0
                commands.append(f"HOLD,Y,1,{slant:.1f}")
            self._phase, self._t_phase = "TIEFE", now
            self._depth_goal = None
            self._goal = (sens.yaw + cfg.approach_turn_deg + 180.0) % 360.0 - 180.0
            if abs(cfg.approach_dive_m) > 0.005:
                self._depth_goal = max(cfg.depth_min_m, min(cfg.depth_max_m, sens.depth + cfg.approach_dive_m))
                commands.append(f"HOLD,D,1,{self._depth_goal:.2f}")
        return commands

    def _approach(self, now: float, sens, tag_seen: bool) -> Optional[Tuple[Control, List[str]]]:
        """Anfahrt aus der Startzone: abtauchen, geradeaus, ausrollen, in Schritten drehen.

        Rueckgabe None = Anfahrt ist zu Ende, der normale Ablauf uebernimmt in diesem Schritt.
        """
        cfg = self.cfg
        zero: Control = (0, 0, 0, 0)
        dt = now - self._t_phase
        if self._phase == "TIEFE":
            reached = self._depth_goal is None or abs(sens.depth - self._depth_goal) <= cfg.approach_depth_tol_m
            slant = (self._yaw_start + cfg.approach_heading_deg + 180.0) % 360.0 - 180.0
            if abs((sens.yaw - slant + 180.0) % 360.0 - 180.0) > cfg.approach_yaw_tol_deg:
                reached = False                 # erst auf den (schraegen) Fahrkurs drehen
            if (dt >= 1.0 and reached) or dt >= cfg.approach_depth_wait_s:
                self._phase, self._t_phase, dt = "FAHRT", now, 0.0
            else:
                goal = sens.depth if self._depth_goal is None else self._depth_goal
                self.status = f"Anfahrt: abtauchen auf {goal:.2f} m (jetzt {sens.depth:.2f} m)"
                return zero, []
        if self._phase == "FAHRT":
            if dt < cfg.approach_s:
                self.status = f"Anfahrt: geradeaus (noch {cfg.approach_s - dt:.1f} s)"
                return (int(cfg.approach_cmd), 0, 0, 0), []
            self._phase, self._t_phase, dt = "BREMSEN", now, 0.0
        if self._phase == "BREMSEN":
            if cfg.approach_s > 0 and dt < cfg.approach_brake_s:
                self.status = "Anfahrt: bremsen (Gegenschub)"
                return (-int(abs(cfg.approach_brake_cmd)), 0, 0, 0), []
            self._phase, self._t_phase, dt = "ROLLEN", now, 0.0
        if self._phase == "ROLLEN":
            if cfg.approach_s > 0 and dt < cfg.approach_settle_s:
                self.status = "Anfahrt: ausrollen"
                return zero, []
            self._phase, self._t_phase = "DREHEN", now
            self._t_turn = now - cfg.approach_turn_period_s     # der erste Drehschritt folgt sofort
        # DREHEN
        if tag_seen:
            # Display schon waehrend der Drehung im Bild: nicht weiterdrehen, sofort darauf ausrichten
            self._finish_approach(now, sens.yaw, seen=True)
            return None
        total = cfg.approach_turn_deg
        commands: List[str] = []
        commanded = abs(total - self._turned) < 0.01
        if not commanded and now - self._t_turn >= cfg.approach_turn_period_s:
            limit = max(abs(cfg.approach_turn_step_deg), 1.0)
            self._turned += max(-limit, min(limit, total - self._turned))
            self._t_turn = now
            target = (self._yaw_start + self._turned + 180.0) % 360.0 - 180.0
            commands.append(f"HOLD,Y,1,{target:.1f}")
            commanded = abs(total - self._turned) < 0.01
        goal = (self._yaw_start + total + 180.0) % 360.0 - 180.0
        error = abs((sens.yaw - goal + 180.0) % 360.0 - 180.0)
        if commanded and (error <= cfg.approach_yaw_tol_deg or now - self._t_turn > 6.0):
            self._finish_approach(now, goal, seen=False)
            self.status = "Anfahrt fertig, suche das Display"
        else:
            self.status = f"Anfahrt: drehen ({self._turned:+.0f} von {total:+.0f} Grad, Rest {error:.0f} Grad)"
        return zero, commands

    def _finish_approach(self, now: float, yaw: float, seen: bool) -> None:
        """Ab hier der normale Ablauf; die Uhren laufen neu."""
        cfg = self.cfg
        self.state = "SUCHEN"
        self._t_start = self._t_search = self._t_depth = now
        self._t_seen = now if seen else now - max(cfg.lost_s - cfg.approach_search_s, 0.0)
        self._search_off = 0.0
        self._yaw0 = yaw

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

        # Bestaetigung: dieselbe Nummer in mehreren Bildern hintereinander
        fresh = det_time > 0 and now - det_time <= cfg.stale_s
        tags = (det.get("aruco") or []) if fresh else []
        if det_time != self._conf_time:
            self._conf_time = det_time
            seen_id = max(tags, key=lambda t: t.get("size", 0.0)).get("id") if tags else None
            if seen_id is None:
                self._conf_id, self._conf_n = None, 0
            elif seen_id == self._conf_id:
                self._conf_n += 1
            else:
                self._conf_id, self._conf_n = seen_id, 1
        confirmed = bool(tags) and self._conf_n >= cfg.confirm_frames

        if self.state == "ANFAHRT":
            result = self._approach(now, sens, confirmed)
            if result is not None:
                return result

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

        commands: List[str] = []
        skew = 0.0 if self._goal is None else (sens.yaw - self._goal + 180.0) % 360.0 - 180.0
        if tags and not confirmed and self._goal is not None and abs(skew) > cfg.square_tol_deg:
            tags = []       # schraeg und noch nicht bestaetigt: so behandeln, als waere nichts im Bild
        if self.state == "SEITLICH":
            if tags and abs(skew) <= cfg.square_tol_deg:
                self.state = "HALTEN"           # Display von vorn im Bild: normal weiter, Kurs bleibt der Sollkurs
            elif now - self._t_side > cfg.side_max_s:
                self.state = "SUCHEN"
                self._t_search = now
                self._t_seen = now - cfg.lost_s
                self._search_off = 0.0
                self._yaw0 = self._goal
                self.status = "seitlich nichts gefunden, suche das Display"
                return zero, []
            else:
                push = int(self._side * cfg.min_cmd) if abs(skew) <= cfg.side_push_deg else 0
                where = "links" if self._side < 0 else "rechts"
                self.status = (f"Display liegt {where}: schiebe seitlich ({now - self._t_side:.1f} s)" if push
                               else f"Display liegt {where}: drehe auf den Sollkurs (Rest {abs(skew):.0f} Grad)")
                return (0, push, 0, 0), []
        elif tags and self._goal is not None and abs(skew) > cfg.square_tol_deg:
            # Display schraeg gesehen (waehrend der Drehung oder beim Suchen): Kurs zurueck, seitlich darauf zu
            self._side = -1 if skew < 0 else 1
            self.state = "SEITLICH"
            self._t_side = self._t_seen = now
            self._yaw0 = self._goal
            self._search_off = 0.0
            self._creep = False
            self.status = "Display schraeg gesehen: zurueck auf den Sollkurs"
            return zero, [f"HOLD,Y,1,{self._goal:.1f}"]
        if not tags:
            lost = now - self._t_seen
            if lost < cfg.lost_s:
                if self._creep and lost <= cfg.far_creep_s and abs(skew) <= cfg.square_tol_deg:
                    self.status = f"Tag aus der Ferne gesehen, fahre naeher ({lost:.1f} s ohne Bild)"
                    return (int(cfg.min_cmd), 0, 0, 0), []
                self.status = f"Tag kurz nicht sichtbar ({lost:.1f} s), halte Position"
                return zero, []
            self._creep = False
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
        far = size_err > cfg.far_err
        if far:
            # weit weg zaehlt die Lage im Bild, nicht die in Metern: ein kleiner Winkel ist dort viel Strecke
            centred = (abs(float(tag["cx"]) - width / 2.0) <= cfg.far_x_rel * width
                       and abs(float(tag["cy"]) - height / 2.0) <= cfg.far_y_rel * height)
        else:
            centred = not (abs(off_x) > 3.0 * cfg.xy_deadband_m or abs(off_y) > 0.25)
        if not centred:
            surge = min(surge, 0)
        self._creep = far and centred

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


# ==============================================================================
# Kurze autonome Ablaeufe fuer den Autonomie-Bonus (Task 2 und Task 3)
# ==============================================================================
# Regel im Project Plan: In der Task Start Area darf das ROV von Hand
# ausgerichtet werden. Danach sagt das Team die Automatik an, und bis der
# Schiedsrichter wertet, fasst niemand die Steuerung an. Die Ablaeufe hier sind
# deshalb kurz: Der Pilot stellt das ROV hin, ein Tastendruck faehrt den Rest.
#
# Alle Strecken werden ueber die Zeit gefahren. Wie weit das ROV in welcher Zeit
# kommt, steht in ManoeuvreConfig.kal und MUSS am Becken gemessen werden
# (Kalibrierfahrten, Tasten 7/8/9). Die Vorgabewerte stammen aus simulator.py.
BALL_R_M = 0.021


@dataclass
class ManoeuvreConfig:
    cmd: int = 350                  # Fahrbefehl auf den Strecken (von 1000)
    # Kalibrierung: (Sekunden Fahrt mit cmd, Strecke in m bis zum Stillstand)
    kal: Tuple[Tuple[float, float], ...] = ((1.5, 0.58), (3.0, 0.93), (6.0, 1.61))
    gate_m: float = 0.85            # Mitte T3A bis 40 cm hinter das lila Tor
    transit_m: float = 3.00         # Mitte T2A/B bis kurz vor die Mitte von T2C (nicht an die Wand fahren)
    drop_m: float = 0.35            # Mitte T2C (Bug zur Scheibe) bis der Greifer ueber der Scheibenmitte steht
    back_m: float = 0.30            # nach dem Greifen/Ablegen zurueck
    settle_s: float = 3.0           # ausrollen lassen
    grip_output: int = 7
    grip_open_us: int = 500
    grip_closed_us: int = 1200
    # Ball greifen. Soll-Lage des Balls im Bild, wenn er zwischen den Backen liegt,
    # als Anteil der Bildbreite bzw. -hoehe (Taste K im Steuerprogramm misst sie).
    ball_x: float = 0.567
    ball_y: float = 0.935
    ball_r: float = 0.125
    ball_slope: float = 2.3         # um so viele Ballradien wandert ein Ball auf Greifhoehe im Bild nach oben,
                                    # wenn er doppelt so weit weg ist (folgt aus der Kameraneigung; 0 = aus)
    ball_dist_m: float = 0.20       # Abstand Linse - Ball, wenn er zwischen den Backen liegt
    # Feste Tiefen (m, wie in der Anzeige; gelten nur mit demselben Nullpunkt, also Z an der Oberflaeche).
    # 0 = aus: die Automatik haelt die Tiefe, auf der sie gestartet wird.
    ball_depth_m: float = 0.0       # Tiefe, auf der der Greifer den Ball aus der Halterung nimmt
    drop_depth_m: float = 0.0       # Tiefe, aus der der Ball ueber der Scheibe faellt
    depth_tol_m: float = 0.03       # so genau muss die Tiefe stimmen, bevor es weitergeht
    depth_wait_s: float = 8.0       # laenger wird auf die Tiefe nicht gewartet
    ball_close_m: float = 0.02      # so nah am Ziel wird zugegriffen
    ball_lookahead_s: float = 1.2   # so weit rollt das ROV nach: Fehler um diese Zeit vorausrechnen
    ball_creep_s: float = 0.3       # letztes Stueck blind vorwaerts, wenn der Ball am Bildrand verschwindet
    ball_min_cmd: int = 300         # kleinster Befehl, bei dem die Thruster sicher anlaufen
    ball_max_cmd: int = 420
    ball_k: float = 2500.0          # Befehl je Meter Ablage (zusaetzlich zu ball_min_cmd)
    ball_deadband_m: float = 0.012
    ball_lost_s: float = 2.5
    ball_timeout_s: float = 90.0

    def seconds(self, metres: float) -> float:
        """Fahrzeit fuer eine Strecke, aus den Kalibrierfahrten interpoliert."""
        points = [(0.0, 0.0)] + sorted((float(d), float(s)) for s, d in self.kal)
        for (d0, s0), (d1, s1) in zip(points, points[1:]):
            if metres <= d1:
                return max(0.2, s0 + (s1 - s0) * (metres - d0) / max(d1 - d0, 1e-6))
        (d0, s0), (d1, s1) = points[-2], points[-1]
        return min(60.0, s1 + (s1 - s0) * (metres - d1) / max(d1 - d0, 1e-6))


def apply_approach(task1: "Task1Config", man: "ManoeuvreConfig") -> None:
    """Anfahrt in Metern angegeben: Fahrzeit und Fahrbefehl aus den Kalibrierfahrten uebernehmen."""
    if task1.approach_m > 0:
        task1.approach_s = man.seconds(task1.approach_m)
        task1.approach_cmd = man.cmd


def load_configs(path: str) -> Tuple[Task1Config, ManoeuvreConfig, List[str]]:
    """Werte aus autonomie.json lesen. Fehlt die Datei, gelten die Vorgaben.

    Aufbau: {"task1": {"min_cmd": 300, ...}, "manoever": {"gate_m": 0.9, ...}}
    Dritter Rueckgabewert: Hinweise (unbekannte Namen, Lesefehler).
    """
    task1, man, notes = Task1Config(), ManoeuvreConfig(), []
    try:
        with open(path, "r", encoding="utf-8") as fh:
            data = json.load(fh)
    except FileNotFoundError:
        return task1, man, [f"{path} fehlt: Vorgabewerte aus der Simulation"]
    except (OSError, ValueError) as error:
        return task1, man, [f"{path} nicht lesbar ({error}): Vorgabewerte"]
    for section, target in (("task1", task1), ("manoever", man)):
        for key, value in (data.get(section) or {}).items():
            if not hasattr(target, key):
                notes.append(f"{path}: unbekannter Wert {section}.{key}")
            elif key == "kal":
                target.kal = tuple((float(s), float(d)) for s, d in value)
            else:
                setattr(target, key, type(getattr(target, key))(value))
    return task1, man, notes


def save_values(path: str, section: str, values: dict) -> None:
    """Einzelne Werte in autonomie.json eintragen, der Rest bleibt stehen."""
    try:
        with open(path, "r", encoding="utf-8") as fh:
            data = json.load(fh)
    except (OSError, ValueError):
        data = {}
    data.setdefault(section, {}).update(values)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=2)
        fh.write("\n")


def _ready(sens) -> str:
    """Leerer Text = Automatik darf starten."""
    if sens is None or not sens.stage6:
        return "Automatik braucht Firmware Stage 6 (Tiefe/Kurs halten)"
    if sens.depth is None or sens.yaw is None:
        return "Automatik braucht Tiefensensor und IMU"
    return ""


def _hold_commands(sens) -> List[str]:
    commands = []
    if sens.hold_depth is None:
        commands.append("HOLD,D,1")
    if sens.hold_yaw is None:
        commands.append("HOLD,Y,1")
    return commands


@dataclass
class Step:
    text: str
    seconds: float
    control: Control = (0, 0, 0, 0)
    lines: Tuple[str, ...] = ()
    depth: float = 0.0              # > 0: Schritt endet vorzeitig, sobald diese Tiefe erreicht ist
    depth_tol: float = 0.03


class Manoeuvre:
    """Feste Folge kurzer Schritte bei gehaltener Tiefe und gehaltenem Kurs.

    Zustaende: AUS -> LAEUFT -> FERTIG. Gleiche Schnittstelle wie Task1Autonomy.
    """

    def __init__(self, name: str, steps: List[Step]) -> None:
        self.name = name
        self.steps = steps
        self.state = "AUS"
        self.status = ""
        self._index = 0
        self._t_step = 0.0
        self._t_start = 0.0

    @property
    def active(self) -> bool:
        return self.state == "LAEUFT"

    def start(self, now: float, sens) -> List[str]:
        problem = _ready(sens)
        if problem:
            self.status = problem
            return []
        self.state = "LAEUFT"
        self._index = 0
        self._t_step = self._t_start = now
        self.status = f"{self.name}: {self.steps[0].text}"
        return _hold_commands(sens) + list(self.steps[0].lines)

    def stop(self, reason: str = "") -> None:
        if self.state != "AUS":
            self.state = "AUS"
            self.status = reason or "Automatik aus"

    def step(self, now: float, sens, det: dict, det_time: float,
             sequence: dict) -> Tuple[Control, List[str]]:
        zero: Control = (0, 0, 0, 0)
        if not self.active:
            return zero, []
        if sens is None or sens.age(now) > 1.0:
            self.stop("Automatik aus: keine Sensordaten")
            return zero, []
        if sens.hold_depth is None and now - self._t_start > 2.0:
            self.stop("Automatik aus: Tiefe-Halten wurde von der Firmware abgeschaltet")
            return zero, []
        lines: List[str] = []
        waiting = self.steps[self._index]
        if (waiting.depth > 0 and now - self._t_step >= 1.0
                and abs(sens.depth - waiting.depth) <= waiting.depth_tol):
            self._t_step = now - waiting.seconds        # Tiefe erreicht: nicht die volle Wartezeit absitzen
        while now - self._t_step >= self.steps[self._index].seconds:
            self._t_step += self.steps[self._index].seconds
            self._index += 1
            if self._index >= len(self.steps):
                self.state = "FERTIG"
                self.status = f"FERTIG: {self.name}"
                return zero, lines
            lines.extend(self.steps[self._index].lines)
        current = self.steps[self._index]
        left = current.seconds - (now - self._t_step)
        self.status = f"{self.name}: {current.text} (noch {left:.1f} s)"
        return current.control, lines


def gate_run(cfg: ManoeuvreConfig) -> Manoeuvre:
    """Task 3, erstes Tor: aus T3A geradeaus durch das lila Tor."""
    return Manoeuvre("Tor 1", [
        Step("Tiefe und Kurs halten", 1.0),
        Step("geradeaus durch das Tor", cfg.seconds(cfg.gate_m), (cfg.cmd, 0, 0, 0)),
        Step("ausrollen", cfg.settle_s),
    ])


def transit_run(cfg: ManoeuvreConfig) -> Manoeuvre:
    """Task 2, Transit: aus T2A/B geradeaus nach T2C (ueber die Tore hinweg oder daran vorbei)."""
    return Manoeuvre("Transit", [
        Step("Tiefe und Kurs halten", 1.0),
        Step("geradeaus nach T2C", cfg.seconds(cfg.transit_m), (cfg.cmd, 0, 0, 0)),
        Step("ausrollen", cfg.settle_s),
    ])


def _depth_step(cfg: ManoeuvreConfig, depth: float) -> Step:
    """Erster Schritt eines Ablaufs: Tiefe und Kurs halten, bei fester Tiefe erst dorthin fahren."""
    if depth <= 0:
        return Step("Tiefe und Kurs halten", 1.0)
    return Step(f"auf {depth:.2f} m gehen, Kurs halten", cfg.depth_wait_s, (0, 0, 0, 0),
                (f"HOLD,D,1,{depth:.2f}",), depth, cfg.depth_tol_m)


def drop_run(cfg: ManoeuvreConfig) -> Manoeuvre:
    """Task 2, Ablegen: aus T2C vor bis ueber die Scheibe, Greifer oeffnen, zurueck."""
    servo = f"SERVO,{cfg.grip_output},{cfg.grip_open_us}"
    return Manoeuvre("Ablegen", [
        _depth_step(cfg, cfg.drop_depth_m),
        Step("vor bis ueber die Scheibe", cfg.seconds(cfg.drop_m), (cfg.cmd, 0, 0, 0)),
        Step("ausrollen", cfg.settle_s),
        Step("Greifer oeffnen, Ball faellt", 3.0, (0, 0, 0, 0), (servo,)),
        Step("zurueck", cfg.seconds(cfg.back_m), (-cfg.cmd, 0, 0, 0)),
        Step("ausrollen", 1.5),
    ])


def calibration_run(cfg: ManoeuvreConfig, seconds: float) -> Manoeuvre:
    """Kalibrierfahrt: so viele Sekunden geradeaus, dann die Strecke bis zum Stillstand messen."""
    return Manoeuvre(f"Kalibrierfahrt {seconds:g} s", [
        Step("Tiefe und Kurs halten", 1.0),
        Step("geradeaus", seconds, (cfg.cmd, 0, 0, 0)),
        Step("ausrollen, dann Strecke messen", 5.0),
    ])


def pick_ball(det: dict, cfg: ManoeuvreConfig, avoid: int = 0) -> Optional[dict]:
    """Den Ball waehlen, der am naechsten vor dem Greifer liegt (am Rack haengen vier nebeneinander).

    avoid = +1 / -1: Baelle rechts / links vom Greifer meiden (dort ging es nicht weiter, z. B. Wand).
    """
    balls = list(det.get("balls") or ([det["ball"]] if det.get("ball") else []))
    balls = [b for b in balls if float(b.get("r", 0.0)) >= 3.0]
    if not balls:
        return None
    width = float(det.get("width") or 640)
    biggest = max(float(b["r"]) for b in balls)
    near = [b for b in balls if float(b["r"]) >= 0.6 * biggest]
    side = (cfg.ball_x - 0.5) / cfg.ball_r      # Soll-Lage seitlich, in Ballradien

    def lateral(ball: dict) -> float:
        return (float(ball["x"]) - width / 2.0) / float(ball["r"]) - side
    if avoid:
        free = [b for b in near if lateral(b) * avoid < 1.0]
        near = free or near
    return min(near, key=lambda b: abs(lateral(b)))


class _Rate:
    """Geglaettete Aenderungsrate eines Messwerts (fuer das Vorausrechnen)."""

    def __init__(self, tau: float = 0.4, limit: float = 0.5) -> None:
        self.tau, self.limit = tau, limit
        self.value = 0.0
        self._last: Optional[float] = None
        self._t = 0.0

    def update(self, now: float, measurement: float) -> float:
        if self._last is None or now - self._t > 1.0:
            self.value = 0.0
        elif now - self._t > 1e-3:
            raw = max(-self.limit, min(self.limit, (measurement - self._last) / (now - self._t)))
            self.value += min(1.0, (now - self._t) / self.tau) * (raw - self.value)
        self._last, self._t = measurement, now
        return self.value


class BallPickup:
    """Task 2, Greifen: den Ball mit der Kamera anfahren, zugreifen, zurueckziehen.

    Zustaende: AUS -> OEFFNEN -> ANFAHREN -> (BLIND) -> ZU -> ZURUECK -> FERTIG.
    Gemessen wird in Ballradien: Der Ball ist 42 mm gross, deshalb sagt seine
    Groesse im Bild, wie viele Meter eine Ablage in Pixeln bedeutet.
    """

    def __init__(self, config: Optional[ManoeuvreConfig] = None) -> None:
        self.cfg = config or ManoeuvreConfig()
        self.name = "Ball greifen"
        self.state = "AUS"
        self.status = ""
        self._t_start = self._t_state = self._t_seen = self._t_depth = 0.0
        self._dist = 9.0
        self._aligned_since: Optional[float] = None
        self._rate_x, self._rate_d = _Rate(), _Rate()
        self._avoid = 0
        self._stall_t = 0.0
        self._stall_x = 0.0

    @property
    def active(self) -> bool:
        return self.state in ("OEFFNEN", "ANFAHREN", "BLIND", "ZU", "ZURUECK")

    def start(self, now: float, sens) -> List[str]:
        problem = _ready(sens)
        if problem:
            self.status = problem
            return []
        self.state = "OEFFNEN"
        self.status = "Ball greifen: Greifer oeffnen"
        self._t_start = self._t_state = self._t_seen = self._t_depth = now
        self._dist = 9.0
        self._aligned_since = None
        self._rate_x, self._rate_d = _Rate(), _Rate()
        self._avoid = 0
        self._stall_t, self._stall_x = now, 0.0
        depth = ([f"HOLD,D,1,{self.cfg.ball_depth_m:.2f}"] if self.cfg.ball_depth_m > 0 else [])
        return _hold_commands(sens) + depth + [f"SERVO,{self.cfg.grip_output},{self.cfg.grip_open_us}"]

    def stop(self, reason: str = "") -> None:
        if self.state != "AUS":
            self.state = "AUS"
            self.status = reason or "Automatik aus"

    def _push(self, error: float) -> int:
        cfg = self.cfg
        if abs(error) <= cfg.ball_deadband_m:
            return 0
        value = min(cfg.ball_max_cmd, cfg.ball_min_cmd + cfg.ball_k * (abs(error) - cfg.ball_deadband_m))
        return int(value if error > 0 else -value)

    def _enter(self, state: str, now: float) -> None:
        self.state = state
        self._t_state = now

    def step(self, now: float, sens, det: dict, det_time: float,
             sequence: dict) -> Tuple[Control, List[str]]:
        zero: Control = (0, 0, 0, 0)
        cfg = self.cfg
        if not self.active:
            return zero, []
        if sens is None or sens.age(now) > 1.0 or sens.depth is None:
            self.stop("Automatik aus: keine Sensordaten")
            return zero, []
        if sens.hold_depth is None and now - self._t_start > 2.0:
            self.stop("Automatik aus: Tiefe-Halten wurde von der Firmware abgeschaltet")
            return zero, []
        since = now - self._t_state
        close = f"SERVO,{cfg.grip_output},{cfg.grip_closed_us}"

        if self.state == "OEFFNEN":
            if since >= 1.2:
                self._enter("ANFAHREN", now)
                self._t_seen = now
            return zero, []
        if self.state == "BLIND":
            if since >= cfg.ball_creep_s:
                self._enter("ZU", now)
                self.status = "Ball greifen: zugreifen"
                return zero, [close]
            return (cfg.ball_min_cmd, 0, 0, 0), []
        if self.state == "ZU":
            if since >= 1.5:
                self._enter("ZURUECK", now)
            return zero, []
        if self.state == "ZURUECK":
            if since >= cfg.seconds(cfg.back_m):
                self.state = "FERTIG"
                self.status = "FERTIG: Ball greifen (Ball im Bild pruefen)"
                return zero, []
            self.status = "Ball greifen: zurueckziehen"
            return (-cfg.cmd, 0, 0, 0), []

        # ANFAHREN
        if now - self._t_start > cfg.ball_timeout_s:
            self.stop("Ball greifen: Zeit abgelaufen")
            return zero, []
        fresh = det_time > 0 and now - det_time <= 0.45
        ball = pick_ball(det, cfg, self._avoid) if fresh else None
        if ball is None:
            lost = now - self._t_seen
            if self._dist <= 0.06 and self._aligned_since is not None and lost > 0.3:
                # Ball war fast erreicht und mittig, jetzt am Bildrand oder von den Backen verdeckt
                self._enter("BLIND", now)
                self.status = "Ball greifen: letztes Stueck ohne Bild"
                return (cfg.ball_min_cmd, 0, 0, 0), []
            if lost > cfg.ball_lost_s:
                self.stop("Ball greifen: kein Ball im Bild")
            else:
                self.status = f"Ball greifen: Ball kurz nicht sichtbar ({lost:.1f} s)"
            return zero, []
        self._t_seen = now
        width = float(det.get("width") or 640)
        height = float(det.get("height") or 480)
        radius = max(float(ball["r"]), 1.0)
        target_r = cfg.ball_r * width
        k = target_r / radius                                  # 1 = am Ziel, 2 = doppelt so weit weg
        dist = (k - 1.0) * cfg.ball_dist_m                     # Restweg nach vorn in m (negativ = zu nah)
        side_goal = (cfg.ball_x - 0.5) * width / target_r      # Soll-Lage in Ballradien
        down_goal = (cfg.ball_y - 0.5) * height / target_r - (k - 1.0) * cfg.ball_slope
        off_x = ((float(ball["x"]) - width / 2.0) / radius - side_goal) * BALL_R_M    # + = Ball rechts vom Greifer
        off_y = ((float(ball["y"]) - height / 2.0) / radius - down_goal) * BALL_R_M   # + = Ball tiefer als der Greifer
        self._dist = dist
        # Das ROV rollt nach: mit der Lage rechnen, die es in ball_lookahead_s haben wird.
        ahead = cfg.ball_lookahead_s
        speed_x = self._rate_x.update(now, off_x)
        speed_d = self._rate_d.update(now, dist)
        pred_x = off_x + ahead * speed_x
        pred_d = dist + ahead * speed_d
        commands: List[str] = []
        if abs(off_y) > cfg.ball_deadband_m and now - self._t_depth >= 0.8:
            self._t_depth = now
            target = max(0.10, min(2.50, sens.depth + max(-0.05, min(0.05, off_y))))
            commands.append(f"HOLD,D,1,{target:.2f}")
        sway = self._push(pred_x)
        # Seitlich blockiert (Wand, Rahmen des Racks)? Dann den Nachbarball auf der anderen Seite nehmen.
        if sway == 0 or abs(off_x - self._stall_x) > 0.01:
            self._stall_t, self._stall_x = now, off_x
        elif now - self._stall_t > 3.5 and not self._avoid:
            self._avoid = 1 if off_x > 0 else -1
            self._rate_x, self._rate_d = _Rate(), _Rate()
            self.status = "Ball greifen: seitlich blockiert, nehme den Nachbarball"
            return zero, commands
        band = 2.0 * cfg.ball_deadband_m
        lined_up = abs(off_x) <= band and abs(off_y) <= band
        self._aligned_since = (self._aligned_since or now) if lined_up else None
        on_course = abs(off_x) <= max(band, 0.3 * dist) and abs(off_y) <= max(band, 0.3 * dist)
        surge = 0
        if pred_d < -0.02:
            surge = -cfg.ball_min_cmd                           # zu nah: Ball laege hinter den Backen
        elif on_course and pred_d > cfg.ball_close_m / 2.0:
            surge = cfg.ball_min_cmd
        if (lined_up and -0.02 <= dist <= cfg.ball_close_m and abs(speed_d) < 0.05
                and now - self._aligned_since >= 0.3):
            self._enter("ZU", now)
            self.status = "Ball greifen: zugreifen"
            return zero, commands + [close]
        self.status = (f"Ball greifen: seitlich {off_x * 100:+.0f} cm, Hoehe {off_y * 100:+.0f} cm, "
                       f"noch {dist * 100:.0f} cm")
        return (surge, sway, 0, 0), commands
