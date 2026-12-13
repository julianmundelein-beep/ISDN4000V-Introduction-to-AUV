#!/usr/bin/env python3
"""Foxglove-Anbindung fuer Steuerprogramm und Simulator (optional, Schalter --foxglove).

Startet im Steuerprogramm einen Foxglove-WebSocket-Server (ws://localhost:8770). In
der Foxglove-App: "Open connection" -> "Foxglove WebSocket" -> ws://localhost:8770.

Was die App sieht (Topics):
    /rov/state          Tiefe, Kurs, Lage, Halten, ARMED, Verbindung
    /rov/command        gesendeter Fahrbefehl und Stick (je -1000..1000), Quelle
    /rov/auto           Automatik: Name, Zustand, Statuszeile
    /rov/gripper        Greifer in Mikrosekunden und Prozent zu
    /vision/sequence    Task-1-Reihenfolge
    /vision/detections  Ball und Tag des letzten Bildes (Zahlen fuer Plots)
    /vision/health      Bildrate, Temperatur des Pi
    /camera/image       Kamerabild als JPEG (vom Pi, im Simulator das gerenderte Bild)
    /camera/annotations Ball-Kreise und Tag-Rahmen zum Bild
    /tf, /rov/scene     Lage des ROV fuer das 3D-Panel
    /log                Meldungen (Automatik, ESP32)

Was die App ausloesen kann:
    Dienste  rov/automatik {"taste": "1".."5"}, rov/automatik_aus, rov/disarm,
             rov/tiefe_halten, rov/kurs_halten, rov/nullen, tags/neu,
             kamera/foto, kamera/serie   (Panel "Service Call")
    Parameter  die Zahlen aus autonomie.json (Panel "Parameters"); Aendern speichert
             in die Datei, die naechste Automatik liest sie neu
    Fahren   /cmd_vel (Panel "Teleop") - nur mit allow_drive=True, nur ARMED, nur
             solange weder Stick noch Automatik fahren; Schub begrenzt auf DRIVE_LIMIT

ARMED schalten kann die App nicht: das bleibt beim Controller (Start) bzw. der
Tastatur. Fehlt das Paket foxglove-sdk, laeuft alles ohne Foxglove weiter.

Allein gestartet sendet die Datei Testdaten (ohne ROV, ohne Simulator):
    python3.13 rov_foxglove.py --demo
"""
from __future__ import annotations

import json
import math
import queue
import threading
import time
import urllib.request
from dataclasses import fields
from typing import Any, Dict, List, Optional, Tuple

try:
    import foxglove
    from foxglove import Channel, Schema
    from foxglove.channels import (CompressedImageChannel, FrameTransformsChannel, ImageAnnotationsChannel,
                                   LogChannel, SceneUpdateChannel)
    from foxglove.messages import (ArrowPrimitive, CircleAnnotation, Color, CompressedImage, CubePrimitive,
                                   FrameTransform, FrameTransforms, ImageAnnotations, Log, LogLevel, Point2,
                                   PointsAnnotation, PointsAnnotationType, Pose, Quaternion,
                                   SceneEntity, SceneUpdate, TextAnnotation, Timestamp, Vector3)
    from foxglove.websocket import Capability, Parameter, ServerListener, Service, ServiceSchema
    AVAILABLE = True
    IMPORT_ERROR = ""
except Exception as exc:  # ImportError oder ein kaputtes Paket: das Steuerprogramm muss trotzdem laufen
    AVAILABLE = False
    IMPORT_ERROR = str(exc)
    ServerListener = object  # type: ignore[assignment,misc]

Control = Tuple[int, int, int, int]      # surge, sway, yaw, heave wie im C-Befehl an das ROV
PORT = 8770                # nicht 8765 (Foxglove-Standard): dort laeuft auf diesem Mac schon ein anderes Programm
DRIVE_TIMEOUT_S = 0.6      # so lange gilt ein Teleop-Befehl aus Foxglove nach der letzten Nachricht
DRIVE_LIMIT = 600          # hoechster Schub aus dem Teleop-Panel (von 1000)
AUTO_NAMES = {"1": "Tags lesen", "2": "Ball greifen", "3": "Transit", "4": "Ablegen", "5": "Tor 1",
              "6": "Anfahrt und Tags lesen",
              "b": "Ablegen nach Kamerabild", "v": "Tor nach Kamerabild", "0": "Kette",
              "u": "Transit und Ablegen nach Kamerabild",
              "7": "Kalibrierfahrt 1,5 s", "8": "Kalibrierfahrt 3 s", "9": "Kalibrierfahrt 6 s"}

_NUM = {"type": ["number", "null"]}
_BOOL = {"type": "boolean"}
_TEXT = {"type": "string"}
SCHEMAS: Dict[str, dict] = {
    "/rov/state": {"armed": _BOOL, "connected": _BOOL, "stage6": _BOOL, "depth": _NUM, "yaw": _NUM,
                   "roll": _NUM, "pitch": _NUM, "temp": _NUM, "hold_depth_on": _BOOL, "hold_depth": _NUM,
                   "hold_yaw_on": _BOOL, "hold_yaw": _NUM, "u_heave": _NUM, "u_yaw": _NUM, "sens_age": _NUM,
                   "x": _NUM, "y": _NUM},
    "/rov/command": {"surge": _NUM, "sway": _NUM, "heave": _NUM, "yaw": _NUM, "pilot_surge": _NUM,
                     "pilot_sway": _NUM, "pilot_heave": _NUM, "pilot_yaw": _NUM, "source": _TEXT},
    "/rov/auto": {"active": _BOOL, "name": _TEXT, "state": _TEXT, "status": _TEXT},
    "/rov/gripper": {"us": _NUM, "closed_percent": _NUM},
    "/vision/sequence": {"text": _TEXT, "report": _TEXT, "known": _NUM, "cycles": _NUM, "slot_s": _NUM,
                         "complete": _BOOL, "start_known": _BOOL},
    "/vision/detections": {"ok": _BOOL, "age": _NUM, "balls": _NUM, "ball_x": _NUM, "ball_y": _NUM,
                           "ball_r": _NUM, "tag_id": _NUM, "tag_size": _NUM, "tag_x": _NUM, "tag_y": _NUM},
    "/vision/health": {"fps": _NUM, "temp_c": _NUM, "throttled": _BOOL, "yolo_fps": _NUM},
}


def _schema(topic: str, props: dict) -> "Schema":
    name = "rov." + "".join(part.capitalize() for part in topic.strip("/").split("/"))
    return Schema(name=name, encoding="jsonschema",
                  data=json.dumps({"type": "object", "properties": props}).encode())


def _num(value: Any) -> Optional[float]:
    try:
        return None if value is None else round(float(value), 4)
    except (TypeError, ValueError):
        return None


def _quaternion(roll_deg: float, pitch_deg: float, yaw_deg: float) -> "Quaternion":
    """Lage -> Quaternion fuer Foxglove (x vorn, y links, z oben).

    Der Kurs des ROV zaehlt im Uhrzeigersinn (Kompass), Foxglove dreht um z gegen den
    Uhrzeigersinn: deshalb das Minus. Roll und Pitch werden uebernommen, wie die IMU sie
    liefert; ihr Vorzeichen ist am ROV nicht gegen das Bild geprueft.
    """
    r, p, y = (math.radians(roll_deg) / 2, math.radians(pitch_deg) / 2, math.radians(-yaw_deg) / 2)
    sr, cr, sp, cp, sy, cy = math.sin(r), math.cos(r), math.sin(p), math.cos(p), math.sin(y), math.cos(y)
    return Quaternion(x=sr * cp * cy - cr * sp * sy, y=cr * sp * cy + sr * cp * sy,
                      z=cr * cp * sy - sr * sp * cy, w=cr * cp * cy + sr * sp * sy)


class _Listener(ServerListener):  # type: ignore[misc]
    """Rueckrufe des Servers. Sie laufen in dessen Threads und legen nur Ereignisse ab."""

    def __init__(self, owner: "FoxgloveLink") -> None:
        self.owner = owner
        self.topics: Dict[Tuple[int, int], str] = {}

    def on_client_advertise(self, client, channel) -> None:
        self.topics[(client.id, channel.id)] = channel.topic

    def on_client_unadvertise(self, client, client_channel_id: int) -> None:
        self.topics.pop((client.id, client_channel_id), None)

    def on_message_data(self, client, client_channel_id: int, data: bytes) -> None:
        topic = self.topics.get((client.id, client_channel_id), "")
        if topic == "/cmd_vel":
            self.owner._on_twist(data)

    def on_get_parameters(self, client, param_names, request_id=None):
        return self.owner._parameters(param_names)

    def on_set_parameters(self, client, parameters, request_id=None):
        return self.owner._set_parameters(parameters)


class FoxgloveLink:
    """Verbindung zur Foxglove-App. Alle Methoden sind ohne Wirkung, wenn sie nicht laeuft."""

    def __init__(self, port: int = PORT, host: str = "127.0.0.1", config_path: str = "",
                 allow_drive: bool = False, record: str = "", name: str = "ROV Avengers") -> None:
        self.active = False
        self.error = ""
        self.allow_drive = allow_drive
        self.config_path = config_path
        self.events: "queue.Queue[Tuple[str, Any]]" = queue.Queue()
        self._drive: Optional[Control] = None
        self._drive_time = 0.0
        self._lock = threading.Lock()
        self._camera_stop = threading.Event()
        self._camera_thread: Optional[threading.Thread] = None
        self._scene_time = 0.0
        self._writer = None
        self._server = None
        if not AVAILABLE:
            self.error = ("Foxglove aus: Paket foxglove-sdk fehlt in diesem Python "
                          f"(python3.13 -m pip install foxglove-sdk). {IMPORT_ERROR}")
            return
        try:
            foxglove.set_log_level("WARNING")
            self._json = {topic: Channel(topic, message_encoding="json", schema=_schema(topic, props))
                          for topic, props in SCHEMAS.items()}
            self._image = CompressedImageChannel("/camera/image")
            self._annotations = ImageAnnotationsChannel("/camera/annotations")
            self._tf = FrameTransformsChannel("/tf")
            self._scene = SceneUpdateChannel("/rov/scene")
            self._log = LogChannel("/log")
            if record:
                self._writer = foxglove.open_mcap(record)
            capabilities = [Capability.Services, Capability.Parameters]
            if allow_drive:
                capabilities.append(Capability.ClientPublish)
            self._listener = _Listener(self)
            self._server = foxglove.start_server(
                name=name, host=host, port=port, server_listener=self._listener, capabilities=capabilities,
                supported_encodings=["json"], services=self._services())
            self.active = True
        except Exception as exc:  # z. B. Port belegt
            self.error = f"Foxglove aus: {exc}"
            self.close()

    # -- Eingang: Dienste, Parameter, Teleop -------------------------------------
    def _services(self) -> list:
        def service(name: str, kind: str, fixed: Any = None, field: str = ""):
            def handler(request) -> bytes:
                value = fixed
                if field:
                    try:
                        value = str(json.loads(request.payload or b"{}").get(field, "")).strip()
                    except (ValueError, AttributeError):
                        value = ""
                    if value not in AUTO_NAMES:
                        return json.dumps({"ok": False, "text": f'{field} fehlt oder unbekannt, z. B. {{"{field}": "5"}}'}).encode()
                self.events.put((kind, value))
                return json.dumps({"ok": True, "text": f"{name} angenommen"}).encode()
            return Service(name=name, schema=ServiceSchema(name=name), handler=handler)

        return [service("rov/automatik", "auto", field="taste"), service("rov/automatik_aus", "auto_off"),
                service("rov/disarm", "disarm"), service("rov/tiefe_halten", "hold", "D"),
                service("rov/kurs_halten", "hold", "Y"), service("rov/nullen", "zero"),
                service("tags/neu", "sequence_reset"), service("kamera/foto", "camera", "photo"),
                service("kamera/serie", "camera", "series")]

    def _config_values(self) -> Dict[str, float]:
        """Zahlen aus autonomie.json samt Vorgaben, als 'abschnitt.name' -> Wert."""
        if not self.config_path:
            return {}
        from rov_autonomy import load_configs
        task1, manoeuvre, _ = load_configs(self.config_path)
        out: Dict[str, float] = {}
        for section, cfg in (("task1", task1), ("manoever", manoeuvre)):
            for item in fields(cfg):
                value = getattr(cfg, item.name)
                if isinstance(value, (int, float)) and not isinstance(value, bool):
                    out[f"{section}.{item.name}"] = value
        return out

    def _parameters(self, names) -> list:
        try:
            values = self._config_values()
        except Exception as exc:
            self.events.put(("note", f"Foxglove: Parameter nicht lesbar ({exc})"))
            return []
        return [Parameter(name, value=float(value)) for name, value in sorted(values.items())
                if not names or name in names]

    def _set_parameters(self, parameters) -> list:
        from rov_autonomy import save_values
        known = self._config_values()
        changed = []
        for parameter in parameters:
            value = parameter.get_value()
            if parameter.name not in known or isinstance(value, bool) or not isinstance(value, (int, float)):
                self.events.put(("note", f"Foxglove: Parameter {parameter.name} abgelehnt (nur bekannte Zahlen)"))
                continue
            section, key = parameter.name.split(".", 1)
            number = int(value) if isinstance(known[parameter.name], int) and float(value).is_integer() else float(value)
            save_values(self.config_path, section, {key: number})
            self.events.put(("note", f"Foxglove: {parameter.name} = {number} gespeichert (gilt ab der naechsten Automatik)"))
            changed.append(parameter.name)
        return self._parameters(changed) if changed else []

    def _on_twist(self, data: bytes) -> None:
        """Teleop-Panel: geometry_msgs/Twist als JSON, Werte -1..1 -> Fahrbefehl, hoechstens DRIVE_LIMIT.

        Twist: x vorn, y links, z oben, Drehung um z nach links. Fahrbefehl: sway und yaw nach rechts.
        """
        if not self.allow_drive:
            return
        try:
            twist = json.loads(data)
            linear, angular = twist.get("linear", {}), twist.get("angular", {})
            values = (linear.get("x", 0.0), -linear.get("y", 0.0), -angular.get("z", 0.0), linear.get("z", 0.0))
            control = tuple(int(max(-DRIVE_LIMIT, min(DRIVE_LIMIT, round(float(v) * 1000)))) for v in values)
        except (ValueError, TypeError, AttributeError):
            return
        with self._lock:
            self._drive, self._drive_time = control, time.monotonic()  # type: ignore[assignment]

    def drive(self, now: Optional[float] = None) -> Optional[Control]:
        """Aktueller Fahrbefehl aus dem Teleop-Panel oder None (aus, veraltet oder Stopp)."""
        with self._lock:
            if self._drive is None or time.monotonic() - self._drive_time > DRIVE_TIMEOUT_S:
                return None
            return self._drive if any(self._drive) else None

    def poll(self) -> List[Tuple[str, Any]]:
        """Ereignisse aus der App seit dem letzten Aufruf: (Art, Wert)."""
        out = []
        while True:
            try:
                out.append(self.events.get_nowait())
            except queue.Empty:
                return out

    # -- Ausgang ------------------------------------------------------------------
    def log(self, text: str, level: str = "info", name: str = "rov") -> None:
        if not self.active:
            return
        levels = {"info": LogLevel.Info, "warn": LogLevel.Warning, "error": LogLevel.Error}
        self._log.log(Log(timestamp=Timestamp.now(), level=levels.get(level, LogLevel.Info), message=text, name=name))

    def publish(self, *, armed: bool, connected: bool, sens: Any, pilot: Control, command: Control,
                auto: Any = None, auto_name: str = "", gripper_us: Optional[float] = None,
                gripper_open_us: float = 500, gripper_closed_us: float = 1200,
                pose: Optional[Tuple[float, float]] = None, source: str = "") -> None:
        """Zustand des ROV: einmal pro Durchlauf der Hauptschleife aufrufen."""
        if not self.active:
            return
        now = time.monotonic()
        depth = getattr(sens, "depth", None)
        yaw = getattr(sens, "yaw", None)
        roll, pitch = getattr(sens, "roll", None), getattr(sens, "pitch", None)
        hold_depth, hold_yaw = getattr(sens, "hold_depth", None), getattr(sens, "hold_yaw", None)
        self._json["/rov/state"].log({
            "armed": bool(armed), "connected": bool(connected), "stage6": bool(getattr(sens, "stage6", False)),
            "depth": _num(depth), "yaw": _num(yaw), "roll": _num(roll), "pitch": _num(pitch),
            "temp": _num(getattr(sens, "temp", None)),
            "hold_depth_on": hold_depth is not None, "hold_depth": _num(hold_depth),
            "hold_yaw_on": hold_yaw is not None, "hold_yaw": _num(hold_yaw),
            "u_heave": _num(getattr(sens, "u_heave", None)), "u_yaw": _num(getattr(sens, "u_yaw", None)),
            "sens_age": _num(sens.age(now)) if sens is not None else None,
            "x": _num(pose[0]) if pose else None, "y": _num(pose[1]) if pose else None})
        auto_active = bool(getattr(auto, "active", False))
        if not source:
            source = "automatik" if auto_active else ("pilot" if any(pilot) else "-")
        self._json["/rov/command"].log({
            "surge": command[0], "sway": command[1], "yaw": command[2], "heave": command[3],
            "pilot_surge": pilot[0], "pilot_sway": pilot[1], "pilot_yaw": pilot[2], "pilot_heave": pilot[3],
            "source": source})
        self._json["/rov/auto"].log({
            "active": auto_active, "name": auto_name or str(getattr(auto, "name", "") or ""),
            "state": str(getattr(auto, "state", "AUS") or "AUS"), "status": str(getattr(auto, "status", "") or "")})
        closed = None
        if gripper_us is not None and gripper_closed_us != gripper_open_us:
            closed = 100.0 * (gripper_us - gripper_open_us) / (gripper_closed_us - gripper_open_us)
        self._json["/rov/gripper"].log({"us": _num(gripper_us), "closed_percent": _num(closed)})

        x, y = pose if pose else (0.0, 0.0)
        self._tf.log(FrameTransforms(transforms=[FrameTransform(
            timestamp=Timestamp.now(), parent_frame_id="welt", child_frame_id="rov",
            translation=Vector3(x=float(x), y=float(-y), z=-float(depth or 0.0)),
            rotation=_quaternion(float(roll or 0.0), float(pitch or 0.0), float(yaw or 0.0)))]))
        if now - self._scene_time >= 1.0:
            self._scene_time = now
            self._scene.log(self._rov_model(bool(armed)))

    @staticmethod
    def _rov_model(armed: bool) -> "SceneUpdate":
        """Einfaches Modell: Rumpf, zwei Auftriebskoerper, Pfeil nach vorn. Masse grob nach dem Rahmen."""
        body = Color(r=0.95, g=0.75, b=0.1, a=0.9) if armed else Color(r=0.6, g=0.6, b=0.6, a=0.9)
        tube = Color(r=0.9, g=0.9, b=0.9, a=1.0)
        flat = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

        def cube(px: float, py: float, pz: float, sx: float, sy: float, sz: float, color) -> "CubePrimitive":
            return CubePrimitive(pose=Pose(position=Vector3(x=px, y=py, z=pz), orientation=flat),
                                 size=Vector3(x=sx, y=sy, z=sz), color=color)
        return SceneUpdate(entities=[SceneEntity(
            timestamp=Timestamp.now(), frame_id="rov", id="rov", frame_locked=True,
            cubes=[cube(0.0, 0.0, 0.0, 0.40, 0.30, 0.16, body), cube(0.0, 0.14, 0.11, 0.36, 0.05, 0.05, tube),
                   cube(0.0, -0.14, 0.11, 0.36, 0.05, 0.05, tube)],
            arrows=[ArrowPrimitive(pose=Pose(position=Vector3(x=0.2, y=0.0, z=0.0), orientation=flat),
                                   shaft_length=0.18, shaft_diameter=0.03, head_length=0.08, head_diameter=0.07,
                                   color=Color(r=0.9, g=0.2, b=0.2, a=1.0))])])

    def publish_vision(self, det: dict, det_time: float, sequence: dict, health: dict, ok: bool = True) -> None:
        """Erkennungen des Kamera-Servers (oder des Simulators) samt Einzeichnungen zum Bild."""
        if not self.active:
            return
        det, sequence, health = det or {}, sequence or {}, health or {}
        balls = list(det.get("balls") or ([det["ball"]] if det.get("ball") else []))
        tags = list(det.get("aruco") or [])
        ball = max(balls, key=lambda b: float(b.get("r", 0))) if balls else None
        tag = max(tags, key=lambda t: float(t.get("size", 0))) if tags else None
        self._json["/vision/detections"].log({
            "ok": bool(ok), "age": _num(time.monotonic() - det_time) if det_time else None, "balls": len(balls),
            "ball_x": _num(ball and ball.get("x")), "ball_y": _num(ball and ball.get("y")),
            "ball_r": _num(ball and ball.get("r")), "tag_id": _num(tag and tag.get("id")),
            "tag_size": _num(tag and tag.get("size")), "tag_x": _num(tag and tag.get("cx")),
            "tag_y": _num(tag and tag.get("cy"))})
        shown = sequence.get("sequence") or []
        self._json["/vision/sequence"].log({
            "text": " ".join("__" if v is None else str(v) for v in shown),
            "report": " ".join(str(v) for v in (sequence.get("report") or [])),
            "known": sum(v is not None for v in shown), "cycles": _num(sequence.get("cycles")),
            "slot_s": _num(sequence.get("slot_s")), "complete": bool(sequence.get("complete")),
            "start_known": bool(sequence.get("start_known"))})
        self._json["/vision/health"].log({
            "fps": _num(health.get("fps")), "temp_c": _num(health.get("temp_c")),
            "throttled": bool(health.get("throttled")), "yolo_fps": _num(health.get("yolo_fps"))})
        stamp = Timestamp.now()
        yellow, pink = Color(r=1.0, g=0.9, b=0.0, a=1.0), Color(r=1.0, g=0.2, b=0.9, a=1.0)
        clear = Color(r=0.0, g=0.0, b=0.0, a=0.0)
        circles = [CircleAnnotation(timestamp=stamp, position=Point2(x=float(b["x"]), y=float(b["y"])),
                                    diameter=2.0 * float(b["r"]) + 8.0, thickness=3.0, fill_color=clear,
                                    outline_color=yellow) for b in balls[:6]]
        boxes, texts = [], []
        for t in tags[:4]:
            cx, cy, half = float(t.get("cx", 0)), float(t.get("cy", 0)), float(t.get("size", 0)) / 2.0
            boxes.append(PointsAnnotation(
                timestamp=stamp, type=PointsAnnotationType.LineLoop, thickness=3.0, outline_color=pink,
                points=[Point2(x=cx - half, y=cy - half), Point2(x=cx + half, y=cy - half),
                        Point2(x=cx + half, y=cy + half), Point2(x=cx - half, y=cy + half)]))
            texts.append(TextAnnotation(timestamp=stamp, position=Point2(x=cx - half, y=cy - half - 6.0),
                                        text=f"ID {t.get('id')}", font_size=22.0, text_color=pink,
                                        background_color=Color(r=0.0, g=0.0, b=0.0, a=0.6)))
        self._annotations.log(ImageAnnotations(circles=circles, points=boxes, texts=texts))

    def image_jpeg(self, data: bytes) -> None:
        if self.active and data:
            self._image.log(CompressedImage(timestamp=Timestamp.now(), frame_id="kamera", data=data, format="jpeg"))

    # -- Kamerabild vom Pi ------------------------------------------------------
    def start_camera(self, url: str, max_hz: float = 15.0) -> None:
        """MJPEG-Strom des Kamera-Servers (http://<pi>:8081/stream) lesen und weiterreichen."""
        if not self.active or self._camera_thread is not None:
            return
        self._camera_thread = threading.Thread(target=self._camera_loop, args=(url, max_hz), daemon=True)
        self._camera_thread.start()

    def _camera_loop(self, url: str, max_hz: float) -> None:
        last = 0.0
        while not self._camera_stop.is_set():
            try:
                with urllib.request.urlopen(url, timeout=3.0) as stream:
                    while not self._camera_stop.is_set():
                        length = 0
                        while True:                      # Kopfzeilen eines Teilbilds
                            line = stream.readline()
                            if not line:
                                raise OSError("Strom beendet")
                            if line.lower().startswith(b"content-length:"):
                                length = int(line.split(b":")[1])
                            elif line in (b"\r\n", b"\n") and length:
                                break
                        jpeg = stream.read(length)
                        now = time.monotonic()
                        if len(jpeg) == length and jpeg[:2] == b"\xff\xd8" and now - last >= 1.0 / max_hz:
                            last = now
                            self.image_jpeg(jpeg)
            except (OSError, ValueError):
                self._camera_stop.wait(1.0)              # Kamera-Server nicht da: spaeter wieder versuchen

    def close(self) -> None:
        self.active = False
        self._camera_stop.set()
        for thing, method in ((self._server, "stop"), (self._writer, "close")):
            try:
                if thing is not None:
                    getattr(thing, method)()
            except Exception:
                pass
        self._server = self._writer = None


def surface_jpeg(surface, size: Optional[Tuple[int, int]] = None) -> bytes:
    """pygame-Bild als JPEG (fuer den Simulator). size = auf diese Groesse bringen."""
    import io
    import pygame
    if size and surface.get_size() != size:
        surface = pygame.transform.smoothscale(surface, size)
    buffer = io.BytesIO()
    pygame.image.save(surface, buffer, "bild.jpg")
    return buffer.getvalue()


def from_args(enabled: bool, config_path: str = "", allow_drive: bool = False, record: str = "",
              port: int = PORT) -> Optional[FoxgloveLink]:
    """FoxgloveLink nach den Schaltern des Programms; None, wenn nicht gewuenscht. Meldet den Stand."""
    if not (enabled or allow_drive or record):
        return None
    link = FoxgloveLink(port=port, config_path=config_path, allow_drive=allow_drive, record=record)
    if link.active:
        print(f"Foxglove: ws://localhost:{port}  (App: Open connection -> Foxglove WebSocket)"
              + ("  Teleop-Panel darf fahren" if allow_drive else "") + (f"  Aufzeichnung {record}" if record else ""))
    else:
        print(link.error)
    return link


def _demo() -> None:
    """Testdaten ohne ROV: zum Ausprobieren der App und des Layouts."""
    import argparse
    import os
    from types import SimpleNamespace
    parser = argparse.ArgumentParser(description="Foxglove-Testdaten fuer das ROV-Layout")
    parser.add_argument("--demo", action="store_true")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--steuern", action="store_true", help="Teleop-Panel zulassen (bewegt nur die Testdaten)")
    args = parser.parse_args()
    here = os.path.dirname(os.path.abspath(__file__))
    link = from_args(True, os.path.join(here, "autonomie.json"), args.steuern, port=args.port)
    if link is None or not link.active:
        raise SystemExit(1)
    try:
        import pygame
        frame = pygame.Surface((640, 480))
    except ImportError:
        frame = None
        print("(ohne pygame: kein Testbild)")
    print("Testdaten laufen. Ende mit Ctrl-C.")
    t0, yaw, depth, auto_key = time.monotonic(), 0.0, 0.5, ""
    hold = {"D": False, "Y": False}
    armed = True
    try:
        while True:
            now = time.monotonic()
            t = now - t0
            for kind, value in link.poll():
                print("Foxglove:", kind, value)
                link.log(f"Ereignis aus der App: {kind} {value if value is not None else ''}")
                if kind == "auto":
                    auto_key = value
                elif kind in ("auto_off", "disarm"):
                    auto_key = ""
                    armed = kind != "disarm" and armed
                elif kind == "hold":
                    hold[value] = not hold[value]
            drive = link.drive(now) or (0, 0, 0, 0)
            yaw = (yaw + 0.02 * drive[2] / 10.0 + 0.3) % 360.0
            depth = max(0.0, depth + drive[3] / 1000.0 * -0.02 + 0.002 * math.sin(t))
            sens = SimpleNamespace(depth=depth, yaw=yaw, roll=5 * math.sin(t), pitch=3 * math.cos(0.7 * t), temp=24.5,
                                   stage6=True, hold_depth=0.5 if hold["D"] else None,
                                   hold_yaw=90.0 if hold["Y"] else None, u_heave=int(40 * math.sin(t)), u_yaw=0,
                                   age=lambda _now: 0.05)
            auto = SimpleNamespace(active=bool(auto_key), name=AUTO_NAMES.get(auto_key, ""),
                                   state="LAEUFT" if auto_key else "AUS", status=AUTO_NAMES.get(auto_key, ""))
            link.publish(armed=armed, connected=True, sens=sens, pilot=(0, 0, 0, 0), command=drive, auto=auto,
                         gripper_us=850 + 350 * math.sin(0.5 * t), source="foxglove" if any(drive) else "-")
            det = {"width": 640, "height": 480, "balls": [{"x": 320 + 100 * math.sin(t), "y": 300, "r": 40}],
                   "aruco": [{"id": 41, "cx": 200.0, "cy": 120.0, "size": 90.0}]}
            link.publish_vision(det, now, {"sequence": [41, 37, 4, None, 0, 12, None, 14, 48, 31], "report": [41, 37],
                                           "cycles": t / 33.0, "slot_s": 3.0}, {"fps": 30.0, "temp_c": 51.0})
            if frame is not None and int(t * 20) % 2 == 0:      # Testbild mit 10 Hz
                frame.fill((0, 70, int(127 + 100 * math.sin(t))))
                pygame.draw.circle(frame, (230, 230, 40), (int(320 + 100 * math.sin(t)), 300), 40)
                pygame.draw.rect(frame, (240, 240, 240), (155, 75, 90, 90))
                link.image_jpeg(surface_jpeg(frame))
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()


if __name__ == "__main__":
    _demo()
