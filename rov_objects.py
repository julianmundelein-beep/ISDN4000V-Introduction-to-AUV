"""Automatik nach Kamerabild: Zielscheibe und Tore anfahren, Kette ueber alle Aufgaben.

Idee wie vor dem Tag-Display: Ein Objekt bekannter Groesse (Scheibe 0,48 m, Tor
0,5 m hoch und breit) verraet ueber seine Groesse im Bild den Abstand und ueber
seine Lage im Bild den Seitenversatz und die Hoehe. Daraus entsteht eine grobe
3D-Lage RELATIV ZUM OBJEKT, auf die geregelt wird. Eine Beckenkarte braucht es
dafuer nicht; die Strecken zwischen den Aufgaben (Kette) bleiben Zeitfahrten,
deren Fehler die Regelung am naechsten Objekt ausgleicht.

Die Objekte liefert der Kamera-Server in /detections unter "objects"
(YOLO-Lab/vision/pool_detect.py), der Simulator rechnet sie aus der Geometrie.

Stand 11.12.: im Simulator und an Beckenfotos geprueft, im Wasser noch nicht.
Alle Klassen haben dieselbe Schnittstelle wie Task1Autonomy.
"""
import math
from dataclasses import dataclass, fields
from typing import Callable, List, Optional, Tuple

from rov_autonomy import (BallPickup, Control, ManoeuvreConfig, Task1Autonomy, Task1Config,
                          _hold_commands, _ready, apply_approach, gate_run)


def wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


@dataclass
class ObjectConfig:
    # Kamera (nur fuer die Meter-Angaben; geregelt wird ueber Groessenverhaeltnisse)
    cam_f_px: float = 736.0         # Brennweite in Pixeln bei 640 px Bildbreite. ANNAHME (Simulator: 47 Grad Bildwinkel)
    cam_tilt_deg: float = 14.0      # Kamera schaut so viel nach unten (aus einem Bild geschaetzt)
    disc_m: float = 0.48            # Aussendurchmesser der Zielscheibe (roter Ring)
    gate_m: float = 0.50            # Tor: Pfostenhoehe und Pfostenabstand
    center_x: float = 0.558         # hier im Bild (Anteil der Breite) liegt die Greifermitte (wie manoever.ball_x)
    # Regelung
    min_cmd: int = 450              # kleinster Fahrbefehl, bei dem das ROV sicher anfaehrt (wie task1.min_cmd)
    max_cmd: int = 650
    k_sway: float = 700.0           # Befehl je Meter Seitenversatz
    x_deadband_m: float = 0.05      # Seitenversatz, der nicht korrigiert wird
    stale_s: float = 0.45           # aelter als das zaehlt eine Erkennung nicht
    confirm_frames: int = 3         # ein Objekt gilt erst nach so vielen Bildern hintereinander
    lost_s: float = 5.0             # so lange ohne Objekt warten, dann suchen
    search_step_deg: float = 20.0
    search_period_s: float = 1.5
    search_range_deg: float = 60.0
    square_tol_deg: float = 10.0    # Objekt beim Suchen schraeg gesehen: zurueck auf den Sollkurs und seitlich
    side_max_s: float = 8.0         # hinschieben, hoechstens so lange
    timeout_s: float = 90.0         # danach gibt die Aufgabe auf
    brake_s: float = 0.0            # Gegenschub am Ende einer Geradeausfahrt (0 = nur ausrollen). Die Strecken in
                                    # manoever.kal sind MIT Ausrollen gemessen: mit Gegenschub werden sie kuerzer.
    brake_cmd: int = 1000
    turn_step_deg: float = 30.0     # Drehungen in Schritten (Firmware schaltet Kurs-Halten ab, wenn der
    turn_period_s: float = 1.5      # Fehler 3 s ueber 45 Grad liegt)
    turn_tol_deg: float = 10.0
    depth_tol_m: float = 0.04
    depth_wait_s: float = 8.0
    # Ablegen ueber der Scheibe
    drop_near_y: float = 0.80       # Scheibenmitte so weit unten im Bild (Anteil der Hoehe): ab hier ohne Bild weiter
    grip_ahead_m: float = 0.175     # so weit liegt der Ball im Greifer vor der Kamera (aus dem Kamerabild vom 09.12.)
    drop_extra_m: float = 0.0       # Zuschlag auf das letzte Stueck ohne Bild (+ = weiter vor); am Becken einstellen
    drop_blind_max_m: float = 1.2   # laenger als das faehrt es nie ohne Bild
    back_off_s: float = 2.5         # Scheibe nicht im Bild (zu nah): so lange zuruecksetzen und wieder schauen
    back_off_tries: int = 3
    # Tor
    gate_depth_m: float = 0.0       # feste Tiefe fuer die Durchfahrt (0 = Tiefe beim Start behalten)
    gate_near_w: float = 0.70       # Pfostenabstand / Bildbreite: ab hier ohne Bild durchfahren
    gate_blind_m: float = 1.30      # so weit geradeaus durch das Tor
    disc_depth_m: float = 0.0       # Tiefe fuer "Ablegen nach Bild" (0 = manoever.drop_depth_m). Im flachen Becken
                                    # sieht die Kamera die Scheibe nur von weiter oben; der Ball faellt dann das Stueck
    drop_view: bool = False         # True: geradeaus, bis die blaue Mitte der Scheibe unten aus dem Bild ist, dann
                                    # (nach drop_extra_m) loslassen. False: letztes Stueck aus der gemessenen Lage
    drop_gone_y: float = 1.0        # "aus dem Bild": Oberkante der blauen Mitte unter diesem Anteil der Bildhoehe
    side_cmd: int = 650             # Schub fuer das seitliche Versetzen (Strecke mit "seit_s")
    transit_side_s: float = 6.0     # Taste U: so lange nach rechts versetzen, um am Tor vorbeizukommen
    transit_advance_m: float = 2.0  # Taste U: so weit hoechstens geradeaus, bis die Scheibe im Bild ist
    gate_min_aspect: float = 0.7    # Rundumsuche: Tor muss mindestens 0,7 x so breit wie hoch im Bild stehen
    search_rounds: int = 1          # so oft dreht die Tor-Suche ganz herum (0 = nur links/rechts)


def load_object_config(path: str) -> ObjectConfig:
    """Abschnitt "objekte" aus autonomie.json; fehlende Werte bleiben beim Vorgabewert."""
    import json
    cfg = ObjectConfig()
    try:
        with open(path, encoding="utf-8") as handle:
            data = json.load(handle).get("objekte", {})
    except (OSError, ValueError):
        return cfg
    for field in fields(ObjectConfig):
        if field.name in data:
            setattr(cfg, field.name, type(getattr(cfg, field.name))(data[field.name]))
    return cfg


def rel_position(obj: dict, cfg: ObjectConfig, width: float = 640.0, height: float = 480.0) -> Optional[dict]:
    """Grobe 3D-Lage eines Objekts relativ zur Kamera aus seiner bekannten Groesse.

    Ergebnis in Metern: "dist" (Sichtlinie), "vor" (waagerecht nach vorn), "rechts",
    "unten" (+ = Objekt tiefer als die Kamera). None, wenn die Groesse fehlt.
    """
    kind = obj.get("kind")
    if kind == "scheibe":
        real, px = cfg.disc_m, float(obj.get("w") or 0.0)       # die Breite wird durch die Schraegsicht nicht kuerzer
        cx, cy = float(obj["cx"]), float(obj["cy"])
    elif kind == "tor":
        real, px = cfg.gate_m, float(obj.get("h") or 0.0)       # die Hoehe bleibt auch bei schraegem Blick
        cx, cy = float(obj["cx"]), float(obj["cy"])
    elif kind == "pfosten":
        real, px = cfg.gate_m, float(obj.get("h") or 0.0)
        cx, cy = float(obj["x"]), 0.5 * (float(obj["y_top"]) + float(obj["y_bottom"]))
    else:
        return None
    if px < 4.0:
        return None
    f = cfg.cam_f_px * width / 640.0
    z = f * real / px                           # Abstand entlang der Blickachse
    y = z * (cy - height / 2.0) / f             # im Kamerabild nach unten
    tilt = math.radians(cfg.cam_tilt_deg)
    vor = z * math.cos(tilt) - y * math.sin(tilt)
    unten = z * math.sin(tilt) + y * math.cos(tilt)
    return {"dist": math.hypot(vor, unten), "vor": vor, "rechts": z * (cx - width / 2.0) / f, "unten": unten}


class _ObjectTask:
    """Gemeinsames Geruest: Sensorpruefung, Bestaetigung ueber mehrere Bilder, Suchen durch Drehen."""

    name = "Objekt"
    ACTIVE: Tuple[str, ...] = ()

    def __init__(self, config: Optional[ObjectConfig], man: Optional[ManoeuvreConfig]) -> None:
        self.cfg = config or ObjectConfig()
        self.man = man or ManoeuvreConfig()
        self.state = "AUS"
        self.status = ""
        self.rel: Optional[dict] = None         # letzte grobe 3D-Lage zum Objekt (Anzeige)
        self._t_start = self._t_state = self._t_seen = self._t_search = 0.0
        self._yaw0: Optional[float] = None
        self._search_off = 0.0
        self._search_dir = 1
        self._conf_time = -1.0
        self._conf_n = 0
        self._sweeps = 0                        # so oft hat die Suche die Richtung gewechselt
        self._round = False                     # Rundumsuche laeuft
        self._rounds = 0
        self._side = 0
        self._depth_goal: Optional[float] = None

    @property
    def active(self) -> bool:
        return self.state in self.ACTIVE

    def stop(self, reason: str = "") -> None:
        if self.state != "AUS":
            self.state = "AUS"
            self.status = reason or "Automatik aus"

    def _enter(self, state: str, now: float) -> None:
        self.state = state
        self._t_state = now

    def _begin(self, now: float, sens, depth: float) -> Optional[List[str]]:
        problem = _ready(sens)
        if problem:
            self.status = problem
            return None
        self._t_start = self._t_state = self._t_seen = self._t_search = now
        self._yaw0 = sens.yaw
        self._search_off, self._search_dir = 0.0, 1
        self._conf_time, self._conf_n = -1.0, 0
        self._sweeps = 0
        self._round, self._rounds = False, 0
        self.rel = None
        commands = _hold_commands(sens)
        self._depth_goal = depth if depth > 0 else None
        if self._depth_goal is not None:
            commands.append(f"HOLD,D,1,{self._depth_goal:.2f}")
        self._enter("TIEFE", now)
        return commands

    ROUND = False                               # True: nach dem Schwenk links/rechts einmal ganz herum suchen

    def _bearing(self, x_px: float, width: float) -> float:
        """Winkel zur Bildspalte in Grad, + = rechts von der Blickrichtung."""
        return math.degrees(math.atan2(x_px - 0.5 * width, self.cfg.cam_f_px * width / 640.0))

    def _guard(self, now: float, sens) -> bool:
        """False = Aufgabe wurde beendet (keine Sensoren, Halten aus, Zeit um)."""
        if sens is None or sens.age(now) > 1.0 or sens.depth is None or sens.yaw is None:
            self.stop(f"{self.name}: keine Sensordaten")
            return False
        if sens.hold_depth is None and now - self._t_start > 2.0:
            self.stop(f"{self.name}: Tiefe-Halten wurde von der Firmware abgeschaltet")
            return False
        if now - self._t_start > self.cfg.timeout_s:
            self.stop(f"{self.name}: Zeit abgelaufen")
            return False
        return True

    def _depth_reached(self, now: float, sens) -> bool:
        since = now - self._t_state
        if self._depth_goal is None:
            return since >= 1.0
        self.status = f"{self.name}: auf {self._depth_goal:.2f} m gehen (jetzt {sens.depth:.2f} m)"
        return ((since >= 1.0 and abs(sens.depth - self._depth_goal) <= self.cfg.depth_tol_m)
                or since >= self.cfg.depth_wait_s)

    def _objects(self, now: float, det: dict, det_time: float, pick: Callable[[List[dict]], Optional[dict]]):
        """(Objekt oder None, bestaetigt?). Bestaetigt = in confirm_frames Bildern hintereinander gefunden."""
        fresh = det_time > 0 and now - det_time <= self.cfg.stale_s
        obj = pick(det) if fresh else None
        if det_time != self._conf_time:
            self._conf_time = det_time
            self._conf_n = self._conf_n + 1 if obj is not None else 0
        return obj, obj is not None and self._conf_n >= self.cfg.confirm_frames

    def _search(self, now: float, what: str) -> List[str]:
        cfg = self.cfg
        commands: List[str] = []
        if now - self._t_search >= cfg.search_period_s and self._yaw0 is not None:
            self._t_search = now
            nxt = self._search_off + self._search_dir * cfg.search_step_deg
            if self._round:
                # Rundumsuche: in derselben Richtung weiter, bis der Bereich des ersten Schwenks wieder erreicht ist
                if abs(nxt) > 360.0 - cfg.search_range_deg:
                    self._round = False
                    self._rounds += 1
                    self._sweeps += 1
                    self._search_dir, nxt = 1, 0.0
            elif abs(nxt) > cfg.search_range_deg:
                self._sweeps += 1
                if self.ROUND and self._sweeps % 2 == 0 and self._rounds < cfg.search_rounds:
                    self._round = True                  # links und rechts nichts: einmal ganz herum
                else:
                    self._search_dir = -self._search_dir
                    nxt = self._search_off + self._search_dir * cfg.search_step_deg
            self._search_off = nxt
            commands.append(f"HOLD,Y,1,{wrap(self._yaw0 + nxt):.1f}")
        self.status = (f"{self.name}: suche {what} {'rundum ' if self._round else ''}"
                       f"(Kurs {self._search_off:+.0f} Grad)")
        return commands

    def _side_start(self, now: float, sens) -> List[str]:
        """Objekt beim Suchen schraeg gesehen: Seite merken, zurueck auf den Sollkurs."""
        skew = wrap(sens.yaw - self._yaw0)
        self._side = 1 if skew > 0 else -1
        self._search_off = 0.0
        self._enter("SEITLICH", now)
        return [f"HOLD,Y,1,{wrap(self._yaw0):.1f}"]

    def _side_step(self, now: float, sens, seen: bool, what: str) -> Optional[Tuple[Control, List[str]]]:
        """Seitlich schieben, bis das Objekt bei geradem Kurs im Bild ist. None = jetzt anfahren."""
        cfg = self.cfg
        skew = wrap(sens.yaw - self._yaw0)
        if seen and abs(skew) <= cfg.square_tol_deg:
            return None
        if now - self._t_state > cfg.side_max_s:
            self._enter("SUCHEN", now)
            self._t_seen = now - cfg.lost_s
            self.status = f"{self.name}: seitlich nichts gefunden, suche {what}"
            return (0, 0, 0, 0), []
        if abs(skew) > 25.0:
            self.status = f"{self.name}: {what} schraeg gesehen, drehe auf den Sollkurs"
            return (0, 0, 0, 0), []
        self.status = f"{self.name}: {what} liegt {'rechts' if self._side > 0 else 'links'}, schiebe seitlich"
        return (0, self._side * cfg.min_cmd, 0, 0), []

    def _push(self, error_m: float) -> int:
        cfg = self.cfg
        if abs(error_m) <= cfg.x_deadband_m:
            return 0
        value = min(cfg.max_cmd, cfg.min_cmd + cfg.k_sway * (abs(error_m) - cfg.x_deadband_m))
        return int(value if error_m > 0 else -value)


class DiscDrop(_ObjectTask):
    """Task 2, Ablegen nach Kamerabild: Scheibe suchen, mittig anfahren, Ball ueber der Mitte loslassen.

    Zustaende: AUS -> TIEFE -> SUCHEN <-> ANFAHREN -> BLIND -> BREMSEN -> OEFFNEN -> ZURUECK -> FERTIG,
    dazu ABSTAND (zuruecksetzen, wenn die Scheibe zu nah ist und deshalb nicht im Bild liegt).
    Start: Ball im Greifer, Scheibe grob voraus (z. B. in T2C mit dem Bug zur Scheibe).
    Das letzte Stueck faehrt es ohne Bild: Die Kamera schaut nach vorn, die Scheibe wandert vor dem
    Ziel unten aus dem Bild. Wie weit es dann noch ist, folgt aus der zuletzt gemessenen 3D-Lage.
    """

    name = "Ablegen nach Bild"
    ACTIVE = ("TIEFE", "VORFAHRT", "SUCHEN", "ABSTAND", "RUHE", "ANFAHREN", "BLIND", "BREMSEN", "OEFFNEN",
              "ZURUECK")

    def __init__(self, config: Optional[ObjectConfig] = None, man: Optional[ManoeuvreConfig] = None,
                 advance_m: float = 0.0) -> None:
        super().__init__(config, man)
        self.advance_m = advance_m              # vor dem Suchen so weit geradeaus, bis die Scheibe im Bild ist
        self._near = False
        self._ahead: List[float] = []           # letzte Messungen "Scheibe so weit voraus"
        self._blind_s = 0.0
        self._backs = 0

    def _go_blind(self, now: float) -> None:
        cfg = self.cfg
        ahead = sorted(self._ahead)[len(self._ahead) // 2] if self._ahead else 0.4
        metres = max(0.0, min(cfg.drop_blind_max_m, ahead - cfg.grip_ahead_m + cfg.drop_extra_m))
        if cfg.drop_view:                       # blaue Mitte ist aus dem Bild: nur noch das eingestellte Stueck
            metres = max(0.0, min(cfg.drop_blind_max_m, cfg.drop_extra_m))
        self._blind_s = self.man.seconds(metres) if metres > 0.02 else 0.0
        self._enter("BLIND", now)
        self.status = f"{self.name}: letztes Stueck ohne Bild ({metres * 100:.0f} cm)"

    def start(self, now: float, sens) -> List[str]:
        commands = self._begin(now, sens, self.cfg.disc_depth_m or self.man.drop_depth_m)
        if commands is None:
            return []
        self._near = False
        self._ahead = []
        self._backs = 0
        self.status = f"{self.name}: Tiefe und Kurs halten"
        return commands

    @staticmethod
    def _pick(objects: List[dict]) -> Optional[dict]:
        discs = [o for o in objects if o.get("kind") == "scheibe"]
        whole = [o for o in discs if not o.get("cut")]      # angeschnitten: Mitte und Groesse sind nur geschaetzt
        return max(whole or discs, key=lambda o: o.get("w", 0.0)) if discs else None

    def step(self, now: float, sens, det: dict, det_time: float, sequence: dict) -> Tuple[Control, List[str]]:
        zero: Control = (0, 0, 0, 0)
        cfg, man = self.cfg, self.man
        if not self.active or not self._guard(now, sens):
            return zero, []
        since = now - self._t_state
        if self.state == "TIEFE":
            if self._depth_reached(now, sens):
                self._enter("VORFAHRT" if self.advance_m > 0 else "SUCHEN", now)
                self._t_seen = now - cfg.lost_s         # sofort suchen, wenn nichts im Bild ist
            return zero, []
        if self.state == "BLIND":
            if since >= self._blind_s:
                self._enter("BREMSEN", now)
            else:
                return (man.cmd, 0, 0, 0), []
        if self.state == "BREMSEN":
            if self._blind_s > 0 and now - self._t_state < cfg.brake_s:
                self.status = f"{self.name}: bremsen"
                return (-int(abs(cfg.brake_cmd)), 0, 0, 0), []
            if self._blind_s > 0 and now - self._t_state < cfg.brake_s + man.settle_s:
                self.status = f"{self.name}: ausrollen"
                return zero, []
            self._enter("OEFFNEN", now)
            self.status = f"{self.name}: Greifer oeffnen, Ball faellt"
            return zero, [f"SERVO,{man.grip_output},{man.grip_open_us}"]
        if self.state == "OEFFNEN":
            if since >= 3.0:
                self._enter("ZURUECK", now)
            return zero, []
        if self.state == "ZURUECK":
            if since >= man.seconds(man.back_m):
                self.state = "FERTIG"
                self.status = f"FERTIG: {self.name}"
                return zero, []
            self.status = f"{self.name}: zurueck"
            return (-man.cmd, 0, 0, 0), []

        # SUCHEN / ABSTAND / RUHE / ANFAHREN
        disc, confirmed = self._objects(now, det, det_time, lambda d: self._pick(d.get("objects") or []))
        width = float(det.get("width") or 640)
        height = float(det.get("height") or 480)
        low = max(0.0, min(1.2, float(disc["cy"]) / height)) if disc is not None else 1.0
        cut = disc is not None and bool(disc.get("cut"))
        if cut and low >= 0.6:
            low = max(low, cfg.drop_near_y)             # unten angeschnitten = so nah, dass sie aus dem Bild wandert
        if self.state == "VORFAHRT":
            # geradeaus auf die Scheibe zu, bis sie sicher im Bild ist (oder die Strecke um ist)
            if disc is not None and confirmed:
                self.state = "SUCHEN"                   # weiter unten: Kurs festhalten und anfahren
                self._backs = max(self._backs, 1)       # von weitem gesehen: nicht erst zuruecksetzen
            elif since >= man.seconds(self.advance_m):
                self._enter("RUHE", now)
                return zero, []
            else:
                self.status = f"{self.name}: geradeaus, bis die Scheibe im Bild ist ({since:.0f} s)"
                return (man.cmd, 0, 0, 0), []
        if self.state == "ABSTAND":
            # zuruecksetzen, bis die Scheibe gut im Bild liegt (nicht nur am unteren Rand)
            if (disc is not None and confirmed and low <= cfg.drop_near_y - 0.12) or since >= cfg.back_off_s:
                self._enter("RUHE", now)
                return zero, []
            self.status = f"{self.name}: Scheibe zu nah oder nicht im Bild, setze zurueck"
            return (-cfg.min_cmd, 0, 0, 0), []
        if self.state == "RUHE":
            if since < man.settle_s:
                self.status = f"{self.name}: ausrollen"
                return zero, []
            self._enter("SUCHEN", now)
            self._sweeps = 0
            self._t_seen = now
            self._ahead = []
        if disc is None or (self.state == "SUCHEN" and not confirmed):
            lost = now - self._t_seen
            if self.state == "ANFAHREN" and self._near and lost > 0.3:
                self._go_blind(now)                     # Scheibe ist unten aus dem Bild gewandert
                return ((man.cmd if self._blind_s > 0 else 0), 0, 0, 0), []
            if lost <= (1.0 if self.state == "SUCHEN" else cfg.lost_s):
                self.status = f"{self.name}: Scheibe nicht sichtbar ({lost:.1f} s)"
                return zero, []
            if self.state == "SUCHEN" and (self._sweeps >= 2 or self._backs == 0):
                # geradeaus voraus war nichts (beim Start) bzw. ein ganzer Schwenk blieb leer:
                # wahrscheinlich liegt die Scheibe zu nah, unter dem Bildrand
                if self._backs >= cfg.back_off_tries:
                    self.stop(f"{self.name}: Scheibe nicht gefunden")
                    return zero, []
                self._backs += 1
                self._enter("ABSTAND", now)
                self._search_off = 0.0
                lines = [f"HOLD,Y,1,{wrap(self._yaw0):.1f}"] if self._yaw0 is not None else []
                return (-cfg.min_cmd, 0, 0, 0), lines
            self.state = "SUCHEN"
            return zero, self._search(now, "die Scheibe")
        commands: List[str] = []
        if self.state == "SUCHEN":
            self._yaw0, self._search_off = sens.yaw, 0.0
            commands.append("HOLD,Y,1")                 # ab hier gilt der aktuelle Kurs
            self._enter("ANFAHREN", now)
            self._ahead = []
        self._t_seen = now
        if not cut:                                     # Abstand nur aus der ganz sichtbaren Scheibe messen
            self.rel = rel_position(disc, cfg, width, height)
            if self.rel:
                self._ahead = (self._ahead + [self.rel["vor"]])[-5:]
        m_per_px = cfg.disc_m / max(float(disc["w"]), 1.0)
        off_x = (float(disc["cx"]) - cfg.center_x * width) * m_per_px      # + = Scheibe rechts vom Greifer
        self._near = low >= cfg.drop_near_y - 0.15
        sway = self._push(off_x)
        dist = self.rel["vor"] if self.rel else 9.0
        on_course = abs(off_x) <= max(2.0 * cfg.x_deadband_m, 0.25 * dist)
        if low >= cfg.drop_near_y and now - self._t_state < 1.0 and self._backs < cfg.back_off_tries:
            # gleich beim ersten Blick schon am unteren Bildrand: zu nah fuer eine saubere Messung
            self._backs += 1
            self._enter("ABSTAND", now)
            return (-cfg.min_cmd, 0, 0, 0), commands
        if cfg.drop_view:
            # geradeaus mit seitlicher Korrektur, bis die blaue Mitte (0,2 von 0,48 m) unten aus dem Bild ist
            blue_top = float(disc["cy"]) - 0.5 * float(disc.get("h", 0.0)) * (0.20 / cfg.disc_m)
            if blue_top >= cfg.drop_gone_y * height:
                self._go_blind(now)
                return ((man.cmd if self._blind_s > 0 else 0), 0, 0, 0), commands
            surge = cfg.min_cmd if on_course or self._near else 0
            self.status = (f"{self.name}: Scheibe {dist:.1f} m voraus, seitlich {off_x * 100:+.0f} cm"
                           + ("" if on_course else " (erst mittig)") + ", fahre, bis die Mitte aus dem Bild ist")
            return (surge, sway, 0, 0), commands
        if low >= cfg.drop_near_y and abs(off_x) <= 2.0 * cfg.x_deadband_m and len(self._ahead) >= 3:
            self._go_blind(now)
            return (man.cmd, 0, 0, 0), commands
        surge = cfg.min_cmd if (on_course and low < cfg.drop_near_y) else 0
        self.status = (f"{self.name}: Scheibe {dist:.1f} m voraus, seitlich {off_x * 100:+.0f} cm"
                       + ("" if on_course else " (erst mittig)"))
        return (surge, sway, 0, 0), commands


class GatePass(_ObjectTask):
    """Task 3, Tor nach Kamerabild: Tor suchen, mittig davor setzen, durchfahren.

    Zustaende: AUS -> TIEFE -> SUCHEN <-> ANFAHREN -> BLIND -> BREMSEN -> FERTIG.
    Der rote Pfosten muss links stehen (sonst sieht man das Tor von hinten).
    colour: "lila" / "orange" / "gelb" = nur dieses Tor, None = das naechste.
    """

    ACTIVE = ("TIEFE", "SUCHEN", "SEITLICH", "ANFAHREN", "BLIND", "BREMSEN")
    ROUND = True

    def __init__(self, config: Optional[ObjectConfig] = None, man: Optional[ManoeuvreConfig] = None,
                 colour: Optional[str] = None) -> None:
        super().__init__(config, man)
        self.colour = colour
        self.name = f"Tor nach Bild ({colour})" if colour else "Tor nach Bild"
        self._near = False

    def start(self, now: float, sens) -> List[str]:
        commands = self._begin(now, sens, self.cfg.gate_depth_m)
        if commands is None:
            return []
        self._near = False
        self.status = f"{self.name}: Tiefe und Kurs halten"
        return commands

    def _pick(self, objects: List[dict]) -> Optional[dict]:
        """Tor als (cx, w, h): aus einem erkannten Tor, sonst aus einem einzelnen Pfosten geschaetzt."""
        # Tore fast von der Seite (schmaler als 0,35 x Hoehe) sind kein Ziel: da passt das ROV nicht durch
        gates = [o for o in objects if o.get("kind") == "tor" and o.get("rot_links", True)
                 and float(o.get("w", 0.0)) >= 0.35 * float(o.get("h", 0.0))
                 and (self.colour is None or o.get("farbe") in (None, self.colour))]
        if gates:
            exact = [g for g in gates if g.get("farbe") == self.colour] if self.colour else gates
            g = max(exact or gates, key=lambda o: o.get("h", 0.0))
            return {"kind": "tor", "cx": float(g["cx"]), "cy": float(g["cy"]), "w": float(g["w"]),
                    "h": float(g["h"]), "ganz": True}
        if any(o.get("kind") == "tor" for o in objects):
            return None                                 # nur Tore von hinten oder in der falschen Farbe
        posts = [o for o in objects if o.get("kind") == "pfosten" and not o.get("cut")]
        if not posts:
            return None
        p = max(posts, key=lambda o: o.get("h", 0.0))
        h = float(p["h"])
        side = 0.5 * h if p.get("farbe") == "rot" else -0.5 * h     # rot steht links: Mitte liegt rechts davon
        return {"kind": "tor", "cx": float(p["x"]) + side, "cy": 0.5 * (float(p["y_top"]) + float(p["y_bottom"])),
                "w": h, "h": h, "ganz": False}

    def step(self, now: float, sens, det: dict, det_time: float, sequence: dict) -> Tuple[Control, List[str]]:
        zero: Control = (0, 0, 0, 0)
        cfg, man = self.cfg, self.man
        if not self.active or not self._guard(now, sens):
            return zero, []
        since = now - self._t_state
        if self.state == "TIEFE":
            if self._depth_reached(now, sens):
                self._enter("SUCHEN", now)
                self._t_seen = now - cfg.lost_s
            return zero, []
        if self.state == "BLIND":
            if since >= man.seconds(cfg.gate_blind_m):
                self._enter("BREMSEN", now)
            else:
                self.status = f"{self.name}: durch das Tor (noch {man.seconds(cfg.gate_blind_m) - since:.1f} s)"
                return (man.cmd, 0, 0, 0), []
        if self.state == "BREMSEN":
            if now - self._t_state < cfg.brake_s:
                self.status = f"{self.name}: bremsen"
                return (-int(abs(cfg.brake_cmd)), 0, 0, 0), []
            if now - self._t_state < cfg.brake_s + man.settle_s:
                self.status = f"{self.name}: ausrollen"
                return zero, []
            self.state = "FERTIG"
            self.status = f"FERTIG: {self.name}"
            return zero, []

        gate, confirmed = self._objects(now, det, det_time, lambda d: self._pick(d.get("objects") or []))
        if self.state == "SEITLICH":
            result = self._side_step(now, sens, gate is not None and confirmed, "das Tor")
            if result is not None:
                return result
            self._enter("ANFAHREN", now)
        if gate is None or (self.state == "SUCHEN" and not confirmed):
            lost = now - self._t_seen
            if self.state == "ANFAHREN" and self._near and lost > 0.3:
                self._enter("BLIND", now)               # Pfosten sind seitlich aus dem Bild gewandert
                return (man.cmd, 0, 0, 0), []
            if lost <= cfg.lost_s:
                self.status = f"{self.name}: Tor kurz nicht sichtbar ({lost:.1f} s)"
                return zero, []
            self.state = "SUCHEN"
            return zero, self._search(now, "das Tor")
        commands: List[str] = []
        width = float(det.get("width") or 640)
        height = float(det.get("height") or 480)
        if self.state == "SUCHEN":
            skew = abs(wrap(sens.yaw - self._yaw0))
            if skew > cfg.search_range_deg + 10.0:
                # weit ab vom Startkurs gefunden (Rundumsuche): seitlich schieben hilft nicht mehr.
                # Das Tor wird zum neuen Sollkurs, aber nur, wenn es breit genug im Bild steht.
                if gate["ganz"] and gate["w"] < cfg.gate_min_aspect * gate["h"]:
                    more = self._search(now, "das Tor")
                    self.status = f"{self.name}: Tor zu schraeg im Bild, suche weiter"
                    return zero, more
                self._yaw0 = wrap(sens.yaw + self._bearing(gate["cx"], width))
                self._round = False
                commands.append(f"HOLD,Y,1,{self._yaw0:.1f}")
            elif skew > cfg.square_tol_deg:
                return zero, self._side_start(now, sens)    # gerade durchs Tor, nicht schraeg
            self._search_off = 0.0
            self._enter("ANFAHREN", now)
        self._t_seen = now
        self.rel = rel_position(gate, cfg, width, height)
        m_per_px = cfg.gate_m / max(gate["h"], 1.0)
        off_x = (gate["cx"] - 0.5 * width) * m_per_px           # + = Tormitte rechts von der Bildmitte
        fill = gate["w"] / width
        self._near = fill >= 0.6 * cfg.gate_near_w
        sway = self._push(off_x)
        dist = self.rel["vor"] if self.rel else 9.0
        on_course = abs(off_x) <= max(2.0 * cfg.x_deadband_m, 0.15 * dist)
        if fill >= cfg.gate_near_w and abs(off_x) <= 2.0 * cfg.x_deadband_m:
            self._enter("BLIND", now)
            return (man.cmd, 0, 0, 0), commands
        surge = cfg.min_cmd if (on_course and fill < cfg.gate_near_w) else 0
        self.status = (f"{self.name}: Tor {dist:.1f} m voraus, seitlich {off_x * 100:+.0f} cm"
                       + ("" if gate["ganz"] else " (ein Pfosten)") + ("" if on_course else " (erst mittig)"))
        return (surge, sway, 0, 0), commands


class BallSeek(_ObjectTask):
    """Vor dem Greifen: drehen, bis ein Ball im Bild ist, dann bei geradem Kurs seitlich davorsetzen.

    Zustaende: AUS -> TIEFE -> SUCHEN <-> SEITLICH -> FERTIG. Danach uebernimmt BallPickup.
    """

    name = "Ball suchen"
    ACTIVE = ("TIEFE", "SUCHEN", "SEITLICH", "ABSTAND")

    def __init__(self, config: Optional[ObjectConfig] = None, man: Optional[ManoeuvreConfig] = None) -> None:
        super().__init__(config, man)
        self._backs = 0

    def start(self, now: float, sens) -> List[str]:
        commands = self._begin(now, sens, self.man.ball_depth_m)
        if commands is None:
            return []
        self._backs = 0
        self.status = f"{self.name}: Tiefe und Kurs halten"
        return commands

    @staticmethod
    def _pick(det: dict) -> Optional[dict]:
        balls = [b for b in det.get("balls") or [] if b.get("visible", True)]
        return max(balls, key=lambda b: b.get("r", 0.0)) if balls else None

    def step(self, now: float, sens, det: dict, det_time: float, sequence: dict) -> Tuple[Control, List[str]]:
        zero: Control = (0, 0, 0, 0)
        cfg = self.cfg
        if not self.active or not self._guard(now, sens):
            return zero, []
        if self.state == "TIEFE":
            if self._depth_reached(now, sens):
                self._enter("SUCHEN", now)
                self._t_seen = now
            return zero, []
        ball, confirmed = self._objects(now, det, det_time, self._pick)
        seen = ball is not None and confirmed
        if self.state == "ABSTAND":
            if not seen and now - self._t_state < cfg.back_off_s:
                self.status = f"{self.name}: nichts im Bild (zu nah am Rack?), setze zurueck"
                return (-cfg.min_cmd, 0, 0, 0), []
            self._enter("SUCHEN", now)
            self._sweeps = 0
            self._t_seen = now
            return zero, []
        if self.state == "SEITLICH":
            result = self._side_step(now, sens, seen, "der Ball")
            if result is not None:
                return result
        elif not seen:
            if now - self._t_seen <= 1.5:
                self.status = f"{self.name}: schaue geradeaus"
                return zero, []
            if self._sweeps >= 2:
                if self._backs >= cfg.back_off_tries:
                    self.stop(f"{self.name}: kein Ball gefunden")
                    return zero, []
                self._backs += 1
                self._enter("ABSTAND", now)
                self._search_off = 0.0
                return (-cfg.min_cmd, 0, 0, 0), [f"HOLD,Y,1,{wrap(self._yaw0):.1f}"]
            return zero, self._search(now, "einen Ball")
        elif abs(wrap(sens.yaw - self._yaw0)) > cfg.square_tol_deg:
            return zero, self._side_start(now, sens)
        # Ball bei geradem Kurs im Bild: noch in die Bildmitte holen, am Rand verliert ihn das Greifen wieder
        width = float(det.get("width") or 640)
        off = (float(ball["x"]) - cfg.center_x * width) / width if ball is not None else 0.0
        if abs(off) > 0.18 and now - self._t_state < cfg.side_max_s + 6.0:
            if self.state != "SEITLICH":
                self._enter("SEITLICH", now)
            self.status = f"{self.name}: Ball am Bildrand, schiebe zur Mitte"
            return (0, int(cfg.min_cmd if off > 0 else -cfg.min_cmd), 0, 0), []
        self.state = "FERTIG"
        self.status = f"FERTIG: {self.name}"
        return zero, [f"HOLD,Y,1,{wrap(self._yaw0):.1f}"]


class Leg:
    """Zwischenstrecke der Kette: auf einen Kurs drehen, Tiefe einstellen, eine Strecke fahren, bremsen.

    Zustaende: AUS -> DREHEN -> TIEFE -> FAHRT -> BREMSEN -> FERTIG. heading = absoluter Kurs in Grad
    (None = Kurs bleibt), depth in m (0 = bleibt), metres = Strecke geradeaus (0 = keine).
    """

    ACTIVE = ("DREHEN", "TIEFE", "SEITE", "FAHRT", "BREMSEN")

    def __init__(self, cfg: ObjectConfig, man: ManoeuvreConfig, heading: Optional[float] = None,
                 depth: float = 0.0, metres: float = 0.0, name: str = "Strecke", side_s: float = 0.0) -> None:
        self.cfg, self.man = cfg, man
        self.heading, self.depth, self.metres = heading, depth, metres
        self.side_s = side_s                    # vor der Fahrt so viele Sekunden seitlich (+ = rechts)
        self.name = name
        self.state = "AUS"
        self.status = ""
        self._t_state = self._t_turn = self._t_start = 0.0
        self._set: Optional[float] = None

    @property
    def active(self) -> bool:
        return self.state in self.ACTIVE

    def stop(self, reason: str = "") -> None:
        if self.state != "AUS":
            self.state = "AUS"
            self.status = reason or "Automatik aus"

    def start(self, now: float, sens) -> List[str]:
        problem = _ready(sens)
        if problem:
            self.status = problem
            return []
        self._t_state = self._t_start = now
        self._t_turn = now - self.cfg.turn_period_s
        self._set = sens.yaw
        self.state = "DREHEN"
        self.status = f"{self.name}: drehen"
        return _hold_commands(sens)

    def step(self, now: float, sens, det: dict, det_time: float, sequence: dict) -> Tuple[Control, List[str]]:
        zero: Control = (0, 0, 0, 0)
        cfg, man = self.cfg, self.man
        if not self.active:
            return zero, []
        if sens is None or sens.age(now) > 1.0 or sens.depth is None or sens.yaw is None:
            self.stop(f"{self.name}: keine Sensordaten")
            return zero, []
        if sens.hold_depth is None and now - self._t_start > 2.0:
            self.stop(f"{self.name}: Tiefe-Halten wurde von der Firmware abgeschaltet")
            return zero, []
        since = now - self._t_state
        if self.state == "DREHEN":
            if self.heading is None:
                self.state, self._t_state, since = "TIEFE", now, 0.0
            else:
                rest = wrap(self.heading - self._set)
                error = wrap(self.heading - sens.yaw)
                if abs(rest) < 0.5 and (abs(error) <= cfg.turn_tol_deg or now - self._t_turn >= 6.0):
                    lines = [f"HOLD,D,1,{self.depth:.2f}"] if self.depth > 0 else []
                    self.state, self._t_state = "TIEFE", now
                    return zero, lines
                if abs(rest) >= 0.5 and now - self._t_turn >= cfg.turn_period_s:
                    self._t_turn = now
                    step = max(-cfg.turn_step_deg, min(cfg.turn_step_deg, rest))
                    self._set = wrap(self._set + step)
                    self.status = f"{self.name}: drehen (noch {abs(error):.0f} Grad)"
                    return zero, [f"HOLD,Y,1,{self._set:.1f}"]
                return zero, []
        if self.state == "TIEFE":
            if self.heading is None and self.depth > 0 and since == 0.0:
                return zero, [f"HOLD,D,1,{self.depth:.2f}"]
            reached = self.depth <= 0 or abs(sens.depth - self.depth) <= cfg.depth_tol_m
            if (since >= 0.5 and reached) or since >= cfg.depth_wait_s:
                self.state, self._t_state, since = ("SEITE" if abs(self.side_s) > 0.05 else "FAHRT"), now, 0.0
            else:
                self.status = f"{self.name}: auf {self.depth:.2f} m gehen (jetzt {sens.depth:.2f} m)"
                return zero, []
        if self.state == "SEITE":
            if since < abs(self.side_s):
                self.status = (f"{self.name}: seitlich nach {'rechts' if self.side_s > 0 else 'links'} "
                               f"(noch {abs(self.side_s) - since:.1f} s)")
                return (0, int(cfg.side_cmd if self.side_s > 0 else -cfg.side_cmd), 0, 0), []
            if since < abs(self.side_s) + man.settle_s:
                self.status = f"{self.name}: ausrollen"
                return zero, []
            self.state, self._t_state, since = "FAHRT", now, 0.0
        if self.state == "FAHRT":
            seconds = man.seconds(self.metres) if self.metres > 0 else 0.0
            if since < seconds:
                self.status = f"{self.name}: geradeaus (noch {seconds - since:.1f} s)"
                return (man.cmd, 0, 0, 0), []
            self.state, self._t_state, since = "BREMSEN", now, 0.0
        if self.state == "BREMSEN":
            if self.metres > 0 and since < cfg.brake_s:
                self.status = f"{self.name}: bremsen"
                return (-int(abs(cfg.brake_cmd)), 0, 0, 0), []
            if self.metres > 0 and since < cfg.brake_s + man.settle_s:
                self.status = f"{self.name}: ausrollen"
                return zero, []
            self.state = "FERTIG"
            self.status = f"FERTIG: {self.name}"
        return zero, []


class Mission:
    """Kette: mehrere Aufgaben nacheinander, dazwischen Zwischenstrecken (Leg).

    stages: Liste von (Name, Fabrik), die Fabrik bekommt den Startkurs der Kette und liefert eine
    Automatik mit der ueblichen Schnittstelle. Scheitert eine Stufe, endet die Kette dort.
    """

    def __init__(self, stages: List[Tuple[str, Callable[[float], object]]], name: str = "Kette") -> None:
        self.stages = stages
        self.name = name
        self.state = "AUS"
        self.status = ""
        self.current = None
        self.done: List[str] = []
        self._index = 0
        self._yaw_start = 0.0

    @property
    def active(self) -> bool:
        return self.state == "LAEUFT"

    def stop(self, reason: str = "") -> None:
        if self.current is not None:
            self.current.stop(reason)
        if self.state != "AUS":
            self.state = "AUS"
            self.status = reason or "Automatik aus"

    def _launch(self, now: float, sens) -> List[str]:
        label, factory = self.stages[self._index]
        self.current = factory(self._yaw_start)
        lines = self.current.start(now, sens)
        if not self.current.active:
            self.state = "AUS"
            self.status = f"{self.name}: Stufe {self._index + 1} ({label}) startet nicht: {self.current.status}"
        return lines

    def start(self, now: float, sens) -> List[str]:
        problem = _ready(sens)
        if not problem and not self.stages:
            problem = 'Kette: in autonomie.json fehlt der Abschnitt "kette" (Beispiel in der README)'
        if problem:
            self.status = problem
            return []
        self._yaw_start = sens.yaw
        self._index = 0
        self.done = []
        self.state = "LAEUFT"
        return self._launch(now, sens)

    def step(self, now: float, sens, det: dict, det_time: float, sequence: dict) -> Tuple[Control, List[str]]:
        zero: Control = (0, 0, 0, 0)
        if not self.active or self.current is None:
            return zero, []
        control, lines = self.current.step(now, sens, det, det_time, sequence)
        label = self.stages[self._index][0]
        prefix = f"[{self._index + 1}/{len(self.stages)} {label}] "
        if self.current.active:
            self.status = prefix + self.current.status
            return control, lines
        if self.current.state != "FERTIG":
            self.state = "AUS"
            self.status = f"{self.name} abgebrochen in Stufe {self._index + 1} ({label}): {self.current.status}"
            return zero, lines
        self.done.append(label)
        self._index += 1
        if self._index >= len(self.stages):
            self.state = "FERTIG"
            self.status = f"FERTIG: {self.name} ({', '.join(self.done)})"
            return zero, lines
        if sens is None:
            self.state = "AUS"
            self.status = f"{self.name}: keine Sensordaten"
            return zero, lines
        return zero, lines + self._launch(now, sens)


def build_mission(plan: List[dict], task1: Task1Config, man: ManoeuvreConfig, obj: ObjectConfig) -> Mission:
    """Kette aus einer Liste von Stufen (Abschnitt "kette" in autonomie.json).

    Jede Stufe ist ein dict mit "aufgabe":
      "strecke": {"kurs": Grad relativ zum Startkurs der Kette (+ = rechts, fehlt = bleibt),
                  "tiefe_m": feste Tiefe (fehlt = bleibt), "seit_s": Sekunden seitlich (+ = rechts),
                  "strecke_m": danach geradeaus}
      "tags":    Tags lesen vor dem Display ("anfahrt": true = mit der Anfahrt aus der Startzone)
      "ball":    Ball vom Rack greifen
      "ablegen": Ball ueber der Scheibe ablegen (nach Kamerabild; "vorfahrt_m": vorher so weit hoechstens
                 geradeaus, bis die Scheibe im Bild ist)
      "tor":     durch ein Tor nach Kamerabild ("farbe": "lila" / "orange" / "gelb", fehlt = das naechste)
      "tor_zeit": geradeaus durch das Tor direkt vor dem Bug (Zeitfahrt, manoever.gate_m)
    """
    stages: List[Tuple[str, Callable[[float], object]]] = []
    for item in plan:
        kind = item.get("aufgabe")
        if kind == "strecke":
            def make(yaw0, item=item):
                heading = wrap(yaw0 + float(item["kurs"])) if "kurs" in item else None
                return Leg(obj, man, heading, float(item.get("tiefe_m", 0.0)), float(item.get("strecke_m", 0.0)),
                           item.get("name", "Strecke"), float(item.get("seit_s", 0.0)))
            stages.append((item.get("name", "Strecke"), make))
        elif kind == "tags":
            def make(yaw0, item=item):
                if item.get("anfahrt"):
                    apply_approach(task1, man)
                return Task1Autonomy(task1, approach=bool(item.get("anfahrt")))
            stages.append(("Tags", make))
        elif kind == "ball":
            stages.append(("Ball suchen", lambda yaw0: BallSeek(obj, man)))
            stages.append(("Ball", lambda yaw0: BallPickup(man)))
        elif kind == "ablegen":
            stages.append(("Ablegen", lambda yaw0, item=item: DiscDrop(obj, man, float(item.get("vorfahrt_m", 0.0)))))
        elif kind == "tor_zeit":
            stages.append(("Tor (Zeitfahrt)", lambda yaw0: gate_run(man)))
        elif kind == "tor":
            stages.append((f"Tor {item.get('farbe') or ''}".strip(),
                           lambda yaw0, item=item: GatePass(obj, man, item.get("farbe"))))
        else:
            raise ValueError(f"Kette: unbekannte Aufgabe {kind!r}")
    return Mission(stages)


def transit_drop(man: ManoeuvreConfig, obj: ObjectConfig) -> Mission:
    """Taste U: mit dem Ball vom Rack zur Scheibe. Start: Bug zur Scheibenseite (wie Taste 3), Ball im Greifer.

    Erst seitlich nach rechts am Tor vorbei, dann geradeaus, bis die Scheibe im Bild ist, mittig anfahren, ablegen.
    """
    depth = obj.disc_depth_m or man.drop_depth_m
    return build_mission([
        {"aufgabe": "strecke", "name": "am Tor vorbei", "tiefe_m": depth, "seit_s": obj.transit_side_s},
        {"aufgabe": "ablegen", "vorfahrt_m": obj.transit_advance_m},
    ], Task1Config(), man, obj)


def load_plan(path: str) -> List[dict]:
    """Abschnitt "kette" aus autonomie.json (leere Liste, wenn er fehlt)."""
    import json
    try:
        with open(path, encoding="utf-8") as handle:
            plan = json.load(handle).get("kette", [])
    except (OSError, ValueError):
        return []
    return plan if isinstance(plan, list) else []
