#!/usr/bin/env python3
"""Pruefung des Kamera-Servers ohne Pi und ohne Kamera.

Eine Schein-Kamera liefert simulierte Task-1-Bilder (Display vor echtem
Pool-Hintergrund). Der echte Processor und der echte HTTP-Server laufen lokal;
abgefragt werden /detections, /sequence, /health, /mode und /sequence/reset.

    python tests/test_camera_stream.py
"""
import json
import os
import sys
import threading
import time
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "tests"))
import camera_stream as cs   # noqa: E402
import sim_task1 as sim      # noqa: E402


class FakeCamera:
    """Gibt bei jeder Abfrage das naechste simulierte Bild mit virtueller Zeit zurueck."""

    def __init__(self, stream):
        self.stream = stream
        self.seq = 0
        self.frame = None
        self.stamp = 0.0
        self.done = False
        self.lock = threading.Lock()

    def latest_meta(self):
        with self.lock:
            try:
                self.stamp, self.frame = next(self.stream)
                self.seq += 1
            except StopIteration:
                self.done = True
            return (None if self.frame is None else self.frame.copy()), self.seq, self.stamp

    def latest(self):
        return None if self.frame is None else self.frame.copy()


def get(port, path, post=False):
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", method="POST" if post else "GET")
    with urllib.request.urlopen(req, timeout=5) as r:
        return json.loads(r.read())


def main() -> int:
    backgrounds = [p for p in sorted(Path(os.environ.get("ROV_CAPTURES", HERE / "captures")).glob("*.jpg")) if p.stat().st_size > 0]
    failures = 0
    for quiet in (True, False):
        truth, tags, bg = sim.make_scene(backgrounds, "4X4_50", seed=3)
        camera = FakeCamera(sim.frame_stream(truth, tags, bg, "mittel", quiet, seed=3))
        processor = cs.Processor(camera, "", 0.3, 320, vision=True)
        capturer = type("NoCapture", (), {"status": lambda self: b"{}"})()
        server = ThreadingHTTPServer(("127.0.0.1", 0), cs.make_handler(processor, capturer))
        port = server.server_address[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        t0 = time.time()
        while not camera.done and time.time() - t0 < 120:
            time.sleep(0.2)
        time.sleep(0.3)
        seq = get(port, "/sequence")
        det = get(port, "/detections")
        health = get(port, "/health")
        score, correct, wrong, order_ok = sim.score_result(seq, truth)
        ok = seq["sequence"] == truth and seq["start_known"] and wrong == 0
        print(f"Rand {'ja  ' if quiet else 'nein'} | Wahrheit {truth}")
        print(f"          | Server   {seq['sequence']} Familie {seq.get('family')} "
              f"Punkte {score} -> {'OK' if ok else 'FEHLER'}")
        print(f"          | /detections Felder: {sorted(det)}  /health: {health}")
        if not ok:
            failures += 1
        mode = get(port, "/mode?yolo=0", post=True)
        reset = get(port, "/sequence/reset", post=True)
        if mode["yolo_on"] or any(v is not None for v in reset["sequence"]):
            print("          | FEHLER bei /mode oder /sequence/reset")
            failures += 1
        server.shutdown()
    print("ALLE OK" if failures == 0 else f"{failures} FEHLER")
    return failures


if __name__ == "__main__":
    sys.exit(main())
