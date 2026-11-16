#!/usr/bin/env python3
"""joystick_pc.py komplett ohne Hardware pruefen.

Schein-Controller (F310-Belegung), Schein-Bridge mit Schein-ESP32 (antwortet wie
Stage 6 oder Stage 5) und Schein-Kamera-Server. Ein Ablauf drueckt Start, H, J,
T, bewegt dann einen Stick und beendet mit ESC. Das Fenster wird unsichtbar
gezeichnet; ein Bild davon landet in der angegebenen Datei.

    python3.13 tests/test_joystick_pc.py [bildschirmfoto.png]
"""
import json
import os
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

os.environ["SDL_VIDEODRIVER"] = "dummy"
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import pygame            # noqa: E402
import joystick_pc as jp  # noqa: E402

SHOT = sys.argv[1] if len(sys.argv) > 1 else ""


class FakeJoystick:
    """F310 im D-Modus: 6 Achsen, 12 Tasten, 1 Hat."""
    def __init__(self):
        self.axes = [0.0] * 6
        self.buttons = [0] * 12
    def get_name(self): return "Schein-F310"
    def get_numaxes(self): return 6
    def get_axis(self, i): return self.axes[i]
    def get_numbuttons(self): return 12
    def get_button(self, i): return self.buttons[i]
    def get_numhats(self): return 1
    def get_hat(self, i): return (0, 0)


class FakeRov(threading.Thread):
    """Bridge + ESP32: nimmt Zeilen an, schickt SENS mit 10 Hz."""
    def __init__(self, stage6=True):
        super().__init__(daemon=True)
        self.stage6 = stage6
        self.server = socket.socket()
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(("127.0.0.1", 0))
        self.server.listen(1)
        self.port = self.server.getsockname()[1]
        self.lines = []
        self.hold_d = self.hold_y = None
        self.depth, self.yaw = 0.62, 31.0

    def run(self):
        conn, _ = self.server.accept()
        conn.settimeout(0.02)
        buf, last = b"", 0.0
        while True:
            try:
                chunk = conn.recv(4096)
                if not chunk:
                    return
                buf += chunk
            except socket.timeout:
                pass
            except OSError:
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode().strip()
                self.lines.append((time.monotonic(), line))
                if line == "STOP":
                    self.hold_d = self.hold_y = None
                elif line == "VERSION":
                    conn.sendall(b"VERSION stage6 2026-11-16\n" if self.stage6 else b"ERR unknown command\n")
                elif self.stage6 and line.startswith("HOLD,D,"):
                    parts = line.split(",")
                    self.hold_d = None if parts[2] == "0" else (float(parts[3]) if len(parts) > 3 else self.depth)
                elif self.stage6 and line.startswith("HOLD,Y,"):
                    parts = line.split(",")
                    self.hold_y = None if parts[2] == "0" else (float(parts[3]) if len(parts) > 3 else self.yaw)
            if time.monotonic() - last > 0.1:
                last = time.monotonic()
                if self.hold_d is not None:
                    self.depth += 0.2 * (self.hold_d - self.depth)
                sens = (f"SENS depth={self.depth:.3f}m p=1075.2mbar T=27.3C | roll=4.0 pitch=-7.0 yaw={self.yaw:.1f} deg"
                        " | acc=0.10,-0.20,9.79 m/s2 | gyro=0.1,0.0,-0.2 dps")
                if self.stage6:
                    d = "off" if self.hold_d is None else f"{self.hold_d:.2f}"
                    y = "off" if self.hold_y is None else f"{self.hold_y:.1f}"
                    sens += f" | hold=D:{d},Y:{y} | u=-35,12"
                try:
                    conn.sendall((sens + "\n").encode())
                except OSError:
                    return


class FakeVision:
    """Kamera-Server: Tag rechts unterhalb der Bildmitte und zu weit weg."""
    def __init__(self):
        self.posts = []
        self.seq = 0
        outer = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"
            def log_message(self, *a): pass
            def _send(self, obj):
                body = json.dumps(obj).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            def do_POST(self):
                outer.posts.append(self.path)
                self._send({})
            def do_GET(self):
                if self.path == "/detections":
                    outer.seq += 1
                    self._send({"seq": outer.seq, "width": 640, "height": 480,
                                "aruco": [{"dict": "4X4", "id": 23, "cx": 470.0, "cy": 330.0, "size": 50.0}]})
                elif self.path == "/sequence":
                    self._send({"enabled": True, "sequence": [8, 36, 4, None, 7, 31, 28, None, 41, 24],
                                "confident": [True, True, True, False, True, False, True, False, True, True],
                                "start_known": True, "complete": False, "cycles": 1.6})
                else:
                    self._send({"fps": 24.5, "temp_c": 61.2, "throttled": False})

        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.port = self.httpd.server_address[1]
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()


def scenario(stage6: bool, shot: str):
    rov = FakeRov(stage6)
    rov.start()
    vision = FakeVision()
    joy = FakeJoystick()
    jp.select_joystick = lambda index: joy
    marks = {}

    def key(k):
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=k))

    def script():
        time.sleep(0.8); joy.buttons[9] = 1; time.sleep(0.3); joy.buttons[9] = 0     # Start = ARM
        time.sleep(0.4); key(pygame.K_h); marks["h"] = time.monotonic()
        time.sleep(0.5); joy.buttons[5] = 1; time.sleep(0.2); joy.buttons[5] = 0      # RB = Kurs halten
        time.sleep(0.6); key(pygame.K_t); marks["t"] = time.monotonic()
        time.sleep(2.5); marks["shot"] = True
        time.sleep(0.5); joy.axes[0] = 0.8; marks["stick"] = time.monotonic()        # Pilot greift ein (sway)
        time.sleep(0.6); joy.axes[0] = 0.0
        time.sleep(0.4); key(pygame.K_ESCAPE)

    flip = pygame.display.flip

    def flip_and_shoot():
        if marks.get("shot") is True and shot:
            pygame.image.save(pygame.display.get_surface(), shot)
            marks["shot"] = "done"
        flip()

    pygame.display.flip = flip_and_shoot
    threading.Thread(target=script, daemon=True).start()
    try:
        jp.run("127.0.0.1", rov.port, vision.port)
    finally:
        pygame.display.flip = flip
    time.sleep(0.2)
    return rov, vision, marks


def main() -> int:
    failures = 0

    def check(name, ok, detail=""):
        nonlocal failures
        print(("OK     " if ok else "FEHLER ") + name + (f"  ({detail})" if detail else ""))
        failures += 0 if ok else 1

    print("--- Firmware Stage 6 ---")
    rov, vision, marks = scenario(True, SHOT)
    cmds = [l for _, l in rov.lines]
    drive = [(t, [int(v) for v in l.split(",")[1:]]) for t, l in rov.lines if l.startswith("C,")]
    auto = [c for t, c in drive if marks["t"] + 0.3 < t < marks["stick"] - 0.1]
    pilot = [c for t, c in drive if marks["stick"] + 0.15 < t < marks["stick"] + 0.5]
    check("VERSION wird beim Verbinden abgefragt", "VERSION" in cmds)
    check("vor Start nur STOP", cmds[1] == "STOP" or cmds[0] == "STOP")
    check("H schaltet Tiefe halten ein", "HOLD,D,1" in cmds)
    check("RB schaltet Kurs halten ein", "HOLD,Y,1" in cmds)
    check("T: Reihenfolge neu + YOLO aus am Kamera-Server", "/sequence/reset" in vision.posts and "/mode?yolo=0" in vision.posts)
    check("Automatik faehrt nach rechts (Tag rechts im Bild), nicht vor (erst mittig)",
          bool(auto) and all(c[1] > 0 and c[0] == 0 and c[2] == 0 and c[3] == 0 for c in auto), f"{auto[:1]}")
    check("Automatik-Befehle bleiben klein", bool(auto) and max(abs(v) for c in auto for v in c) <= 300)
    check("Automatik senkt die Zieltiefe (Tag unterhalb der Mitte)",
          any(l.startswith("HOLD,D,1,") and float(l.split(",")[3]) > 0.62 for l in cmds))
    check("Stick uebernimmt sofort (Pilotbefehl 1:1)", bool(pilot) and all(c[1] > 600 for c in pilot), f"{pilot[:1]}")
    check("am Ende STOP", cmds[-1] == "STOP")
    check("Bildschirmfoto geschrieben", not SHOT or os.path.exists(SHOT))

    print("--- Firmware Stage 5 (alt) ---")
    rov, vision, marks = scenario(False, "")
    cmds = [l for _, l in rov.lines]
    drive = [[int(v) for v in l.split(",")[1:]] for t, l in rov.lines if l.startswith("C,") and t < marks["stick"]]
    check("keine HOLD-Befehle an Stage 5", not any(l.startswith("HOLD") for l in cmds))
    check("Automatik startet nicht, ROV bleibt in Ruhe", all(c == [0, 0, 0, 0] for c in drive) and bool(drive))
    check("Handsteuerung geht weiter", any(l.startswith("C,") and int(l.split(",")[2]) > 600 for l in cmds))
    print("ALLE OK" if failures == 0 else f"{failures} FEHLER")
    return failures


if __name__ == "__main__":
    sys.exit(main())
