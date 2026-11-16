#!/usr/bin/env python3
"""predive_check.py gegen einen Schein-ROV pruefen (richtige und verstellte Werte).

    python3.13 tests/test_predive.py
"""
import contextlib
import io
import json
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import predive_check as pc   # noqa: E402


def fake_rov(tgain3_below=125, depth=True):
    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", 0))
    server.listen(1)

    def serve():
        conn, _ = server.accept()
        conn.settimeout(0.02)
        buf, last, n = b"", 0.0, 0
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
                reply = {"VERSION": "VERSION stage6 2026-11-16",
                         "DIRS": "DIRS T1=+1 T2=-1 T3=+1 T4=+1 T5=+1 T6=-1",
                         "GAIN": "GAIN above=120% below=120%",
                         "TGAIN": f"TGAIN T1=100/100% T2=100/100% T3=100/{tgain3_below}% T4=100/100% T5=100/100% T6=100/100%"}.get(line)
                if reply:
                    conn.sendall((reply + "\n").encode())
            if time.monotonic() - last > 0.1:
                last = time.monotonic()
                n += 1
                d = f"depth=0.0{n % 3}1m p=1013.{n % 7}mbar T=26.8C" if depth else "depth=n/a"
                try:
                    conn.sendall((f"SENS {d} | roll=1.5 pitch=-2.0 yaw=12.0 deg | acc=0.20,-0.30,9.79 m/s2"
                                  " | gyro=0.1,0.0,0.1 dps | hold=D:off,Y:off | u=0,0\n").encode())
                except OSError:
                    return

    threading.Thread(target=serve, daemon=True).start()
    return server.getsockname()[1]


def fake_camera():
    state = {"seq": 0}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a): pass
        def do_GET(self):
            state["seq"] += 1
            obj = {"fps": 23.0, "temp_c": 58.0, "width": 640, "height": 480} if self.path == "/health" else {"seq": state["seq"]}
            body = json.dumps(obj).encode()
            self.send_response(200); self.send_header("Content-Length", str(len(body))); self.end_headers()
            self.wfile.write(body)

    httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd.server_address[1]


def run(port, cam):
    out = io.StringIO()
    sys.argv = ["predive_check.py", "--host", "127.0.0.1", "--tcp-port", str(port), "--vision-port", str(cam), "--no-questions"]
    with contextlib.redirect_stdout(out):
        code = pc.main()
    return code, out.getvalue()


failures = 0
cam = fake_camera()
code, text = run(fake_rov(), cam)
ok = code == 0 and "BEREIT" in text and "NICHT BEREIT" not in text
print(("OK     " if ok else "FEHLER ") + "alles in Ordnung -> BEREIT"); failures += 0 if ok else 1
if not ok: print(text)
code, text = run(fake_rov(tgain3_below=100), cam)
ok = code == 1 and "TGAIN weicht ab" in text
print(("OK     " if ok else "FEHLER ") + "verstelltes TGAIN wird gemeldet"); failures += 0 if ok else 1
code, text = run(fake_rov(depth=False), cam)
ok = code == 1 and "Tiefensensor fehlt" in text
print(("OK     " if ok else "FEHLER ") + "fehlender Tiefensensor wird gemeldet"); failures += 0 if ok else 1
code, text = run(fake_rov(), 1)
ok = code == 1 and "Kamera-Server nicht erreichbar" in text
print(("OK     " if ok else "FEHLER ") + "fehlende Kamera wird gemeldet"); failures += 0 if ok else 1
print("ALLE OK" if failures == 0 else f"{failures} FEHLER")
print("\nBeispielausgabe:\n" + run(fake_rov(), cam)[1])
sys.exit(failures)
