#!/usr/bin/env python3
"""Foxglove-Anbindung pruefen (rov_foxglove.py und der Simulator mit --foxglove), ohne Fenster.

    python3.13 tests/test_foxglove.py

Ohne das Paket foxglove-sdk wird nur geprueft, dass alles ohne Foxglove weiterlaeuft.
Der Teil mit einer echten Verbindung braucht zusaetzlich das Paket websockets.
"""
import asyncio
import json
import os
import socket
import struct
import sys
import tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace

os.environ["SDL_VIDEODRIVER"] = "dummy"
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import pygame              # noqa: E402
import joystick_pc as jp   # noqa: E402
import rov_foxglove as rf  # noqa: E402
import simulator as sim    # noqa: E402
import test_joystick_pc as tj   # noqa: E402  (Schein-Controller, Schein-ROV, Schein-Kamera)
from rov_telemetry import Sens  # noqa: E402

try:
    import websockets
except ImportError:
    websockets = None

failures = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global failures
    if not ok:
        failures += 1
    print(("  ok      " if ok else "  FEHLER  ") + name + (f"  [{detail}]" if detail else ""))


def free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def call(link: "rf.FoxgloveLink", name: str, payload: dict) -> dict:
    """Dienst direkt aufrufen, wie es der Server bei einer Anfrage aus der App tut."""
    service = next(s for s in link._services() if s.name == name)
    request = SimpleNamespace(service_name=name, client_id=1, call_id=1, encoding="json",
                              payload=json.dumps(payload).encode())
    return json.loads(service.handler(request))


class Client:
    """Kleiner Foxglove-Client: abonniert alles, ruft Dienste, sendet Teleop."""

    def __init__(self, port: int) -> None:
        self.port = port
        self.topics: dict = {}        # Topic -> Liste der Nachrichten (dict bei JSON, sonst bytes)
        self.services: dict = {}
        self.replies: list = []
        self.parameters: list = []
        self.error = ""

    def run(self, script) -> None:
        try:
            asyncio.run(self._run(script))
        except Exception as error:      # noqa: BLE001
            self.error = repr(error)

    async def _run(self, script) -> None:
        deadline = time.monotonic() + 8.0
        while True:                      # der Server startet erst mit dem Simulator
            try:
                ws = await websockets.connect(f"ws://127.0.0.1:{self.port}", subprotocols=["foxglove.sdk.v1"],
                                              max_size=None)
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise
                await asyncio.sleep(0.1)
        self.ws, self.subs, self.encodings = ws, {}, {}
        reader = asyncio.ensure_future(self._read())
        await asyncio.sleep(0.5)
        await script(self)
        reader.cancel()
        await ws.close()

    async def _read(self) -> None:
        async for message in self.ws:
            if isinstance(message, str):
                data = json.loads(message)
                if data.get("op") == "advertise":
                    new = []
                    for channel in data["channels"]:
                        sub = len(self.subs) + 1
                        self.subs[sub] = channel["topic"]
                        self.encodings[channel["topic"]] = channel["encoding"]
                        new.append({"id": sub, "channelId": channel["id"]})
                    await self.ws.send(json.dumps({"op": "subscribe", "subscriptions": new}))
                elif data.get("op") == "advertiseServices":
                    self.services.update({s["name"]: s["id"] for s in data["services"]})
                elif data.get("op") == "parameterValues":
                    self.parameters = data["parameters"]
            elif message[0] == 1:
                topic = self.subs.get(struct.unpack_from("<I", message, 1)[0], "?")
                body = message[13:]
                self.topics.setdefault(topic, []).append(
                    json.loads(body) if self.encodings.get(topic) == "json" else body)
            elif message[0] == 3:
                length = struct.unpack_from("<I", message, 9)[0]
                self.replies.append(json.loads(message[13 + length:]))

    async def service(self, name: str, payload: dict) -> None:
        await self.ws.send(struct.pack("<BIII", 2, self.services[name], len(self.replies) + 1, 4) + b"json"
                           + json.dumps(payload).encode())

    async def teleop(self, seconds: float, **twist) -> None:
        await self.ws.send(json.dumps({"op": "advertise", "channels": [
            {"id": 7, "topic": "/cmd_vel", "encoding": "json", "schemaName": "geometry_msgs/Twist"}]}))
        message = {"linear": {"x": twist.get("x", 0.0), "y": twist.get("y", 0.0), "z": twist.get("z", 0.0)},
                   "angular": {"x": 0.0, "y": 0.0, "z": twist.get("turn", 0.0)}}
        for _ in range(int(seconds * 10)):
            await self.ws.send(struct.pack("<BI", 1, 7) + json.dumps(message).encode())
            await asyncio.sleep(0.1)


def test_module() -> None:
    print("Modul allein")
    with tempfile.TemporaryDirectory() as folder:
        config = os.path.join(folder, "autonomie.json")
        with open(config, "w", encoding="utf-8") as fh:
            json.dump({"task1": {"min_cmd": 450}, "manoever": {"gate_m": 0.85, "cmd": 700}}, fh)
        link = rf.FoxgloveLink(port=free_port(), config_path=config, allow_drive=True)
        check("Server startet", link.active, link.error)
        if not link.active:
            return
        try:
            link._on_twist(json.dumps({"linear": {"x": 0.5, "y": 0.25, "z": -0.2}, "angular": {"z": 1.0}}).encode())
            check("Teleop: vor 500, links = sway -250, Drehung links = yaw -600 (begrenzt), ab = heave -200",
                  link.drive() == (500, -250, -rf.DRIVE_LIMIT, -200), str(link.drive()))
            link._drive_time -= rf.DRIVE_TIMEOUT_S + 0.1
            check("Teleop-Befehl verfaellt ohne neue Nachricht", link.drive() is None)
            link._on_twist(b"kein json")
            check("kaputte Teleop-Nachricht wird ignoriert", link.drive() is None)
            link._on_twist(json.dumps({"linear": {"x": 0, "y": 0, "z": 0}, "angular": {"z": 0}}).encode())
            check("Stopp aus dem Teleop-Panel gibt keinen Befehl", link.drive() is None)

            check("Dienst rov/automatik nimmt Taste 5", call(link, "rov/automatik", {"taste": "5"})["ok"])
            check("Dienst rov/automatik lehnt Unbekanntes ab", not call(link, "rov/automatik", {"taste": "arm"})["ok"])
            call(link, "rov/tiefe_halten", {})
            call(link, "kamera/foto", {})
            check("Dienste werden zu Ereignissen", link.poll() == [("auto", "5"), ("hold", "D"), ("camera", "photo")])
            check("kein Dienst schaltet ARMED ein", not any("arm" in s.name and "disarm" not in s.name
                                                             for s in link._services()))

            names = {p.name: p.get_value() for p in link._parameters([])}
            check("Parameter zeigen autonomie.json", names.get("manoever.gate_m") == 0.85 and "task1.min_cmd" in names,
                  f"{len(names)} Werte")
            link._set_parameters([rf.Parameter("manoever.gate_m", value=0.9), rf.Parameter("manoever.cmd", value=650.0),
                                  rf.Parameter("manoever.gibtsnicht", value=1.0), rf.Parameter("task1.min_cmd", value="x")])
            with open(config, encoding="utf-8") as fh:
                saved = json.load(fh)
            check("Parameter aendern speichert in die Datei", saved["manoever"]["gate_m"] == 0.9
                  and saved["manoever"]["cmd"] == 650 and isinstance(saved["manoever"]["cmd"], int), str(saved))
            check("unbekannte Namen und Texte werden abgelehnt", "gibtsnicht" not in saved["manoever"]
                  and saved["task1"]["min_cmd"] == 450)

            try:
                link.publish(armed=True, connected=True, sens=Sens(depth=0.4, yaw=90.0, roll=1.0, pitch=2.0, stage6=True),
                             pilot=(0, 0, 0, 0), command=(100, 0, 0, 0), gripper_us=800)
                link.publish(armed=False, connected=False, sens=None, pilot=(0, 0, 0, 0), command=(0, 0, 0, 0))
                link.publish_vision({"width": 640, "balls": [{"x": 1, "y": 2, "r": 3}],
                                     "aruco": [{"id": 4, "cx": 5.0, "cy": 6.0, "size": 7.0}]}, time.monotonic(),
                                    {"sequence": [1, None]}, {"fps": 30})
                link.publish_vision({}, 0.0, {}, {}, ok=False)
                link.log("Test")
                link.image_jpeg(rf.surface_jpeg(pygame.Surface((800, 600)), (640, 480)))
                published = True
            except Exception as error:      # noqa: BLE001
                published = False
                print("   ", repr(error))
            check("Senden klappt mit vollen und mit leeren Daten", published)
        finally:
            link.close()
        check("nach close() ist alles ohne Wirkung", link.drive() is None and not link.active)

        second = rf.FoxgloveLink(port=free_port(), config_path=config)
        second._on_twist(json.dumps({"linear": {"x": 1.0}}).encode())
        check("ohne Freigabe faehrt das Teleop-Panel nicht", second.drive() is None)
        second.close()


def test_simulator() -> None:
    print("Simulator mit --foxglove")
    port = free_port()
    folder = tempfile.mkdtemp()
    record = os.path.join(folder, "fahrt.mcap")
    client = Client(port)

    async def script(c: Client) -> None:
        await asyncio.sleep(0.8)                 # bis dahin ist ARMED (Enter im Simulator)
        await c.teleop(1.0, x=0.5)
        await c.service("rov/tiefe_halten", {})
        await asyncio.sleep(0.5)
        await c.service("rov/automatik", {"taste": "8"})
        await asyncio.sleep(1.0)
        await c.service("rov/automatik_aus", {})
        await c.ws.send(json.dumps({"op": "getParameters", "parameterNames": [], "id": "a"}))
        await asyncio.sleep(0.5)
        await c.service("rov/disarm", {})
        await asyncio.sleep(0.5)

    thread = threading.Thread(target=client.run, args=(script,), daemon=True)
    real_get, start, shown = pygame.event.get, time.monotonic(), {"n": 0}

    def fake_get(*_args, **_kwargs):
        shown["n"] += 1
        if shown["n"] == 3:
            return [pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RETURN, unicode="\r")]
        if not thread.is_alive() or time.monotonic() - start > 20.0:
            return [pygame.event.Event(pygame.QUIT)]
        return []

    pygame.event.get = fake_get
    old_argv = sys.argv
    sys.argv = ["simulator.py", "--seed", "1", "--frei", "--stoerung", "0", "--foxglove-steuern",
                "--foxglove-port", str(port), "--foxglove-mcap", record]
    thread.start()
    try:
        sim.run(sim.parse_args())
        started = True
    except Exception as error:                   # noqa: BLE001
        started = False
        print("   ", repr(error))
    finally:
        sys.argv = old_argv
        pygame.event.get = real_get
    thread.join(5.0)
    check("Simulator laeuft mit Foxglove und beendet sich sauber", started and not client.error, client.error)
    states, commands = client.topics.get("/rov/state", []), client.topics.get("/rov/command", [])
    autos = client.topics.get("/rov/auto", [])
    check("Zustand kommt an (ARMED, Tiefe, Ort)", any(s["armed"] and s["depth"] is not None and s["x"] is not None
                                                      for s in states), f"{len(states)} Nachrichten")
    driven = [c for c in commands if c["source"] == "foxglove"]
    check("Teleop faehrt den Simulator vorwaerts", bool(driven) and all(c["surge"] == 500 for c in driven),
          f"{len(driven)} Befehle")
    moved = [s["x"] for s in states if s["x"] is not None]
    check("das ROV hat sich bewegt", len(moved) > 2 and abs(moved[-1] - moved[0]) > 0.05,
          f"{moved[0]:.2f} -> {moved[-1]:.2f} m" if moved else "")
    check("Dienst schaltet Tiefe halten ein", any(s["hold_depth_on"] for s in states))
    check("Dienst startet die Automatik", any(a["active"] and "Kalibrierfahrt" in a["name"] for a in autos),
          autos[-1]["name"] if autos else "")
    check("Automatik laesst sich aus der App beenden", bool(autos) and not autos[-1]["active"])
    check("Dienst DISARM wirkt", bool(states) and not states[-1]["armed"])
    check("alle Dienste haben geantwortet", len(client.replies) == 4 and all(r["ok"] for r in client.replies),
          str(len(client.replies)))
    check("Parameter sind abrufbar", len(client.parameters) > 10, str(len(client.parameters)))
    images = client.topics.get("/camera/image", [])
    check("Kamerabild kommt als JPEG", len(images) > 10 and b"\xff\xd8\xff" in images[0], f"{len(images)} Bilder")
    check("Erkennungen, Reihenfolge, Lage und Meldungen kommen an",
          all(client.topics.get(t) for t in ("/vision/detections", "/vision/sequence", "/tf", "/rov/scene", "/log",
                                             "/camera/annotations", "/rov/gripper")))
    check("Aufzeichnung (MCAP) ist geschrieben", os.path.exists(record) and os.path.getsize(record) > 10000,
          f"{os.path.getsize(record) // 1024} kB" if os.path.exists(record) else "fehlt")


def mjpeg_server(jpeg: bytes) -> int:
    """Kamera-Server-Ersatz: /stream liefert das Bild als MJPEG wie camera_stream.py."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                for _ in range(200):
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                    time.sleep(0.03)
            except OSError:
                pass

    httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd.server_address[1]


def test_control_program() -> None:
    print("Steuerprogramm joystick_pc.py mit Foxglove (Schein-ROV)")
    port = free_port()
    fox = rf.FoxgloveLink(port=port, config_path=os.path.join(tempfile.mkdtemp(), "autonomie.json"), allow_drive=True)
    jpeg = rf.surface_jpeg(pygame.Surface((64, 48)))
    fox.start_camera(f"http://127.0.0.1:{mjpeg_server(jpeg)}/stream")     # run() startet danach keinen zweiten Leser
    rov = tj.FakeRov(True)
    rov.start()
    vision = tj.FakeVision()
    joy = tj.FakeJoystick()
    jp.select_joystick = lambda index: joy
    client = Client(port)
    marks = {}

    async def script(c: Client) -> None:
        await c.teleop(0.6, x=0.5)                       # noch DISARMED: darf nichts bewegen
        marks["armed"] = time.monotonic()
        joy.buttons[9] = 1
        await asyncio.sleep(0.3)
        joy.buttons[9] = 0
        await asyncio.sleep(0.3)
        await c.teleop(0.8, x=0.5, turn=-0.5)
        marks["teleop_end"] = time.monotonic()
        await asyncio.sleep(1.0)                         # ohne Nachricht muss das ROV stehen
        marks["stick"] = time.monotonic()
        joy.axes[0] = 0.8                                # Pilot am Stick, App drueckt dagegen
        await c.teleop(0.6, x=0.5)
        joy.axes[0] = 0.0
        await asyncio.sleep(0.3)
        await c.service("rov/tiefe_halten", {})
        await asyncio.sleep(0.4)
        await c.service("rov/automatik", {"taste": "5"})
        await asyncio.sleep(1.2)
        marks["auto_off"] = time.monotonic()
        await c.service("rov/automatik_aus", {})
        await c.service("kamera/foto", {})
        await asyncio.sleep(0.4)
        await c.service("rov/disarm", {})
        await asyncio.sleep(0.5)
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_ESCAPE))

    thread = threading.Thread(target=client.run, args=(script,), daemon=True)
    thread.start()
    try:
        jp.run("127.0.0.1", rov.port, vision.port, jp.Gripper(7, 1200, 1800), fox)
        ran = True
    except Exception as error:                   # noqa: BLE001
        ran = False
        print("   ", repr(error))
    thread.join(5.0)
    time.sleep(0.2)
    check("Steuerprogramm laeuft mit Foxglove und beendet sich sauber", ran and not client.error, client.error)
    lines = rov.lines
    before = [l for t, l in lines if t < marks.get("armed", 0)]
    check("DISARMED: Teleop bewegt nichts (nur STOP)", bool(before) and all(l in ("STOP", "VERSION") or l.startswith("SERVO")
                                                                           for l in before), str(set(before))[:80])
    driven = [l for t, l in lines if l == "C,500,0,500,0"]
    check("ARMED: Teleop faehrt (vor 500, Drehung rechts 500)", len(driven) >= 5, f"{len(driven)} Zeilen")
    gap = [l for t, l in lines if marks.get("teleop_end", 0) + rf.DRIVE_TIMEOUT_S + 0.2 < t < marks.get("stick", 0)]
    check("ohne neue Nachricht steht das ROV wieder", bool(gap) and all(l == "C,0,0,0,0" for l in gap), str(set(gap))[:80])
    stick = [l for t, l in lines if marks.get("stick", 0) + 0.15 < t < marks.get("stick", 0) + 0.5 and l.startswith("C,")]
    check("der Stick hat Vorrang vor der App", bool(stick) and all(l.split(",")[1] == "0" and l.split(",")[2] != "0"
                                                                  for l in stick), str(set(stick))[:80])
    check("Dienst Tiefe halten sendet HOLD,D,1", any(l == "HOLD,D,1" for _, l in lines))
    autos = client.topics.get("/rov/auto", [])
    check("Dienst startet die Automatik Tor 1", any(a["active"] and a["name"] == "Tor 1" for a in autos))
    check("Automatik aus der App beendet", bool(autos) and not autos[-1]["active"])
    check("Dienst Foto erreicht den Kamera-Server", any(path.startswith("/snap") for path in vision.posts), str(vision.posts)[:80])
    states = client.topics.get("/rov/state", [])
    check("Zustand des ROV kommt an (Tiefe 0,62 m, Stage 6)", any(s["stage6"] and s["depth"] and abs(s["depth"] - 0.62) < 0.2
                                                                 for s in states), f"{len(states)} Nachrichten")
    check("DISARM aus der App: danach nur noch STOP", bool(states) and not states[-1]["armed"] and lines[-1][1] == "STOP")
    detections = client.topics.get("/vision/detections", [])
    check("Erkennungen des Kamera-Servers kommen an (Tag 23)", any(d["tag_id"] == 23 for d in detections))
    images = client.topics.get("/camera/image", [])
    check("Kamerabild aus dem MJPEG-Strom kommt an", len(images) > 5 and jpeg[:8] in images[0], f"{len(images)} Bilder")
    logs = client.topics.get("/log", [])
    check("Meldungen kommen an", len(logs) >= 3, f"{len(logs)} Meldungen")


def main() -> int:
    if not rf.AVAILABLE:
        print("foxglove-sdk fehlt in diesem Python: nur der Lauf ohne Foxglove wird geprueft")
        link = rf.from_args(True)
        check("ohne Paket: Verbindung bleibt aus, mit Hinweis", link is not None and not link.active and "pip install" in link.error)
        link.publish(armed=False, connected=False, sens=None, pilot=(0, 0, 0, 0), command=(0, 0, 0, 0))
        link.log("x")
        check("ohne Paket: alle Aufrufe sind ohne Wirkung", link.drive() is None and link.poll() == [])
    else:
        test_module()
        if websockets is None:
            print("(Paket websockets fehlt: der Test mit echter Verbindung entfaellt)")
        else:
            test_simulator()
            test_control_program()
    pygame.quit()
    print("ALLE OK" if failures == 0 else f"{failures} FEHLER")
    return failures


if __name__ == "__main__":
    sys.exit(main())
