#!/usr/bin/env python3
"""Live-Kamerabild vom Pi als MJPEG-Stream im Browser (optional mit YOLO),
mit Foto-Knopf, Serienaufnahme und ZIP-Download fuer Trainingsdaten.

Laeuft auf dem Pi:  python camera_stream.py [--vision] [--detect] [--port 8081]
Im Browser:         http://<Pi-IP>:8081
Liest nur die Kamera, sendet nichts an ESP32 oder Thruster.

Schnittstellen (JSON):
    GET  /detections        Ball, ArUco-Tags, YOLO-Kaesten des letzten Bildes
    GET  /sequence          Task 1: erkannte Reihenfolge der 10 Tags
    POST /sequence/reset    Task 1: Auswertung neu beginnen
    GET  /health            Bildalter, Bildrate, CPU-Temperatur (Pre-Dive-Check)
    POST /mode?yolo=0|1     YOLO zur Laufzeit pausieren (mehr Bildrate fuer Task 1)
"""
import argparse
import glob
import io
import json
import os
import threading
import time
import zipfile
from datetime import datetime
from pathlib import Path
from urllib.parse import parse_qs, urlparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "vision"))

CAPTURE_DIR = Path(os.path.expanduser("~/yolo-lab/captures"))

PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><title>ROV Kamera</title>
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{max-width:100vw;max-height:80vh}button,input{font-size:16px;margin:6px;padding:8px 14px}
.on{background:#c33;color:#fff}</style></head>
<body><img src="/stream"><div>
<input id="prefix" value="golfball" size="12" title="Dateiname-Praefix">
<button onclick="snap()">Foto (Taste P)</button>
<button id="ser" onclick="series()">Serie start (1/s)</button>
<a href="/captures.zip"><button>Alle Fotos als ZIP</button></a>
<span id="info"></span></div>
<div id="t1" style="display:none;margin:8px">
<b>Task 1 Reihenfolge:</b> <span id="seq" style="font:bold 26px monospace;color:#fc3"></span>
<span id="seqinfo"></span>
<button onclick="fetch('/sequence/reset',{method:'POST'})">Neu beginnen (Taste N)</button></div>
<div><button id="yolo" style="display:none" onclick="toggleYolo()">YOLO aus</button>
<span id="health"></span></div>
<script>
let on=false;
function q(){return 'prefix='+encodeURIComponent(document.getElementById('prefix').value)}
async function snap(){let r=await fetch('/snap?'+q(),{method:'POST'});show(await r.json())}
async function series(){on=!on;let r=await fetch('/series?on='+(on?1:0)+'&'+q(),{method:'POST'});
 let b=document.getElementById('ser');b.textContent=on?'Serie stopp':'Serie start (1/s)';b.className=on?'on':'';show(await r.json())}
function show(j){document.getElementById('info').textContent=j.count+' Fotos gespeichert'+(j.last?' (zuletzt '+j.last+')':'')}
document.addEventListener('keydown',e=>{if(e.target.tagName==='INPUT')return;
 if(e.key==='p')snap();if(e.key==='n')fetch('/sequence/reset',{method:'POST'})});
setInterval(async()=>{let r=await fetch('/status');show(await r.json())},2000);
let yoloOn=true;
async function toggleYolo(){yoloOn=!yoloOn;await fetch('/mode?yolo='+(yoloOn?1:0),{method:'POST'})}
setInterval(async()=>{try{let j=await (await fetch('/sequence')).json();
 if(!j.enabled)return;document.getElementById('t1').style.display='block';
 document.getElementById('seq').textContent=j.sequence.map((v,i)=>v===null?'__':(j.confident[i]?v:v+'?')).join('  ');
 document.getElementById('seqinfo').textContent=' '+j.cycles+' Zyklen, Anfang '+(j.start_known?'bekannt':'noch unbekannt')
  +(j.complete?' - VOLLSTAENDIG':'')}catch(e){}},500);
setInterval(async()=>{try{let j=await (await fetch('/health')).json();
 let b=document.getElementById('yolo');if(j.yolo_available){b.style.display='inline';yoloOn=j.yolo_on;b.textContent=yoloOn?'YOLO aus':'YOLO an'}
 document.getElementById('health').textContent=j.fps+' Bilder/s'+(j.temp_c!==null?', CPU '+j.temp_c+' C':'')
  +(j.throttled?' - GEDROSSELT (Kuehlung!)':'')}catch(e){}},2000);
</script></body></html>"""


class Capturer:
    """Speichert Rohbilder (ohne eingezeichnete Kaesten) fuer Trainingsdaten."""

    def __init__(self, camera) -> None:
        self.camera = camera
        self.last = ""
        self.series_on = False
        self.prefix = "img"
        CAPTURE_DIR.mkdir(parents=True, exist_ok=True)
        threading.Thread(target=self._series_loop, daemon=True).start()

    def count(self) -> int:
        return len(list(CAPTURE_DIR.glob("*.jpg")))

    def snap(self, prefix: str) -> str:
        frame = self.camera.latest()
        if frame is None:
            return ""
        safe = "".join(c for c in prefix if c.isalnum() or c in "-_") or "img"
        name = f"{safe}_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')[:-3]}.jpg"
        cv2.imwrite(str(CAPTURE_DIR / name), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
        self.last = name
        return name

    def _series_loop(self) -> None:
        while True:
            if self.series_on:
                self.snap(self.prefix)
            time.sleep(1.0)

    def status(self) -> bytes:
        return json.dumps({"count": self.count(), "last": self.last,
                           "series": self.series_on}).encode()

    def zip_bytes(self) -> bytes:
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w", zipfile.ZIP_STORED) as archive:
            for path in sorted(CAPTURE_DIR.glob("*.jpg")):
                archive.write(path, path.name)
        return buf.getvalue()


def find_camera(explicit: str) -> str:
    if explicit:
        return explicit
    devs = sorted(glob.glob("/dev/v4l/by-id/*video-index0"))
    if not devs:
        raise SystemExit("Keine USB-Kamera gefunden (/dev/v4l/by-id).")
    return os.path.realpath(devs[0])


class Camera:
    """Liest fortlaufend Bilder; haelt immer nur das neueste (keine Verzoegerung)."""

    def __init__(self, device: str, width: int, height: int) -> None:
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise SystemExit(f"Kamera {device} laesst sich nicht oeffnen (belegt?).")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.frame = None
        self.seq = 0        # laufende Bildnummer
        self.stamp = 0.0    # Aufnahmezeit (time.monotonic)
        self.lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self) -> None:
        while True:
            ok, img = self.cap.read()
            if ok:
                with self.lock:
                    self.frame = img
                    self.seq += 1
                    self.stamp = time.monotonic()
            else:
                time.sleep(0.05)

    def latest(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def latest_meta(self):
        """(Bild, Bildnummer, Aufnahmezeit) - damit jedes Bild nur einmal ausgewertet wird."""
        with self.lock:
            if self.frame is None:
                return None, 0, 0.0
            return self.frame.copy(), self.seq, self.stamp


def cpu_temp_c():
    """CPU-Temperatur des Pi (ab 80 C drosselt er und die Bildrate sinkt)."""
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as fh:
            return round(int(fh.read().strip()) / 1000.0, 1)
    except (OSError, ValueError):
        return None


class Processor:
    """Erzeugt das auszuliefernde JPEG und die Erkennungsdaten.

    Schnelle Verfahren (Ball per Farbe+Kreis, ArUco) laufen in jedem Bild.
    YOLO (optional) rechnet in einem eigenen Thread auf dem neuesten Bild; seine
    letzten Kaesten werden eingeblendet, ohne den Bildstrom auszubremsen.
    """

    def __init__(self, camera: Camera, model_path: str, conf: float, imgsz: int,
                 vision: bool = False, aruco_dict: str = "4X4_50", slot_s: float = 2.0) -> None:
        self.camera = camera
        self.model = None
        self.conf = conf
        self.imgsz = imgsz
        self.vision = vision
        if vision:
            from ball_detect import detect_balls
            from aruco_detect import ArucoFinder
            from aruco_sequence import TagSequenceDecoder
            from tracker import SmoothedTarget
            self.detect_balls = detect_balls
            self.aruco = ArucoFinder(aruco_dict)
            self.ball_track = SmoothedTarget()
            self.decoder = TagSequenceDecoder(slot_s=slot_s)
            # Zielscheibe, Torpfosten, Tore (fuer die Automatik nach Kamerabild). Faellt die Erkennung aus,
            # laufen Tags und Ball weiter: Fehler werden gezaehlt, nach 20 schaltet sie sich ab.
            self.pool = None
            self._pool_objects = []
            self._pool_errors = 0
            try:
                from pool_detect import PoolFinder
                self.pool = PoolFinder()
            except Exception as error:            # noqa: BLE001
                print(f"pool_detect nicht geladen: {error}")
        self.sequence = {"enabled": vision}
        self._seq_reset = False
        self._seq_next = 0.0
        self.yolo_on = True
        self.frame_stamp = 0.0
        self.temp_c = None
        self._temp_next = 0.0
        if model_path:
            os.environ.setdefault("YOLO_OFFLINE", "true")
            from ultralytics import YOLO
            self.model = YOLO(model_path, task="detect")
            self.model_name = os.path.basename(model_path.rstrip("/"))
        self.jpeg = None
        self.fps = 0.0
        self.yolo_fps = 0.0
        self.yolo_boxes = []
        self.detections = {}
        self.lock = threading.Condition()
        threading.Thread(target=self._loop, daemon=True).start()
        if self.model is not None:
            threading.Thread(target=self._yolo_loop, daemon=True).start()

    def _yolo_loop(self) -> None:
        last = time.perf_counter()
        while True:
            if not self.yolo_on:
                self.yolo_boxes = []
                self.yolo_fps = 0.0
                time.sleep(0.1)
                continue
            frame = self.camera.latest()
            if frame is None:
                time.sleep(0.02)
                continue
            result = self.model.predict(frame, imgsz=self.imgsz, conf=self.conf, verbose=False)[0]
            names = result.names
            self.yolo_boxes = [
                {"cls": names[int(c)], "conf": round(float(p), 2), "box": [round(float(v), 1) for v in b]}
                for b, c, p in zip(result.boxes.xyxy.tolist(), result.boxes.cls.tolist(), result.boxes.conf.tolist())
            ]
            now = time.perf_counter()
            self.yolo_fps = 0.8 * self.yolo_fps + 0.2 * (1.0 / max(now - last, 1e-6))
            last = now

    def _loop(self) -> None:
        last = time.perf_counter()
        last_seq = -1
        while True:
            frame, seq, stamp = self.camera.latest_meta()
            if frame is None or seq == last_seq:
                time.sleep(0.004)   # auf das naechste Kamerabild warten
                continue
            last_seq = seq
            self.frame_stamp = stamp
            h, w = frame.shape[:2]
            info = {"t": round(time.time(), 3), "seq": seq, "width": w, "height": h}
            if self.vision:
                if self.pool is not None and seq % 2 == 0:      # jedes zweite Bild, auf dem Rohbild
                    try:
                        found = self.pool.detect(frame)
                        json.dumps(found)                       # nur melden, was /detections auch senden kann
                        self._pool_objects = found
                    except Exception as error:    # noqa: BLE001
                        self._pool_errors += 1
                        self._pool_objects = []
                        if self._pool_errors >= 20:
                            self.pool = None
                            print(f"pool_detect abgeschaltet nach 20 Fehlern: {error}")
                info["objects"] = self._pool_objects
                balls = self.detect_balls(frame)
                info["balls"] = [{"x": float(bx), "y": float(by), "r": float(br)} for bx, by, br, _ in balls[:6]]
                tracked = self.ball_track.update(balls[0][:3] if balls else None)
                if tracked:
                    x, y, r, sure = tracked
                    info["ball"] = {"x": round(x, 1), "y": round(y, 1), "r": round(r, 1),
                                    "dx": round((x - w / 2) / (w / 2), 3), "dy": round((y - h / 2) / (h / 2), 3),
                                    "visible": sure}
                    color = (0, 0, 255) if sure else (0, 165, 255)
                    cv2.circle(frame, (int(x), int(y)), int(r) + 5, color, 3)
                    cv2.putText(frame, "ball", (int(x - r), int(y - r - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                tags = self.aruco.detect(frame)
                info["aruco"] = [{k: v for k, v in t.items() if k != "corners"} for t in tags]
                for t in info["aruco"]:   # Ablage zur Bildmitte, -1..1 (fuer die Lageregelung am Tag)
                    t["dx"] = round((t["cx"] - w / 2) / (w / 2), 3)
                    t["dy"] = round((t["cy"] - h / 2) / (h / 2), 3)
                    t["rel_size"] = round(t["size"] / w, 4)
                # Task 1: Reihenfolge mitschreiben (vor dem Einzeichnen, auf dem Rohbild)
                if self._seq_reset:
                    self.decoder.reset()
                    self._seq_reset = False
                    self._seq_next = 0.0
                tag_id = max(tags, key=lambda t: t["size"])["id"] if tags else None
                self.decoder.feed(stamp, tag_id, self.aruco.display_levels(frame))
                if stamp >= self._seq_next:
                    self._seq_next = stamp + 0.4
                    result = self.decoder.result()
                    result["enabled"] = True
                    result["family"] = self.aruco.locked
                    self.sequence = result
                shown = self.sequence.get("sequence")
                if shown and any(v is not None for v in shown):
                    text = " ".join("__" if v is None else str(v) for v in shown)
                    cv2.putText(frame, text, (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
                    cv2.putText(frame, text, (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (60, 200, 255), 2)
                for o in info["objects"]:          # duenn einzeichnen, nach allen Erkennungen
                    try:
                        if o["kind"] == "scheibe":
                            cv2.ellipse(frame, (int(o["cx"]), int(o["cy"])), (max(int(o["w"] / 2), 1), max(int(o["h"] / 2), 1)),
                                        0, 0, 360, (0, 255, 0), 1)
                        elif o["kind"] == "pfosten":
                            cv2.line(frame, (int(o["x"]), int(o["y_top"])), (int(o["x"]), int(o["y_bottom"])),
                                     (0, 0, 255) if o.get("farbe") == "rot" else (0, 200, 0), 1)
                        elif o["kind"] == "tor":
                            cv2.rectangle(frame, (int(o["cx"] - o["w"] / 2), int(o["cy"] - o["h"] / 2)),
                                          (int(o["cx"] + o["w"] / 2), int(o["cy"] + o["h"] / 2)), (255, 255, 0), 1)
                    except (KeyError, TypeError, ValueError):
                        pass
                for t in tags:
                    pts = np.array(t["corners"], np.int32)
                    cv2.polylines(frame, [pts], True, (255, 0, 255), 3)
                    cv2.putText(frame, f"ID {t['id']}", (int(t["cx"]) - 20, int(t["cy"])),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 255), 2)
            if self.model is not None:
                boxes = self.yolo_boxes
                info["yolo"] = boxes
                for b in boxes:
                    x0, y0, x1, y1 = (int(v) for v in b["box"])
                    cv2.rectangle(frame, (x0, y0), (x1, y1), (255, 200, 0), 2)
                    cv2.putText(frame, f"{b['cls']} {b['conf']:.2f}", (x0, max(y0 - 6, 12)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 200, 0), 2)
            now = time.perf_counter()
            self.fps = 0.9 * self.fps + 0.1 * (1.0 / max(now - last, 1e-6))
            last = now
            info["fps"] = round(self.fps, 1)
            if stamp >= self._temp_next:
                self._temp_next = stamp + 2.0
                self.temp_c = cpu_temp_c()
            label = f"{self.fps:4.1f} FPS"
            if self.model is not None and self.yolo_on:
                info["yolo_fps"] = round(self.yolo_fps, 1)
                label += f" | YOLO {self.yolo_fps:4.1f}"
            cv2.putText(frame, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                with self.lock:
                    self.jpeg = buf.tobytes()
                    self.detections = info
                    self.lock.notify_all()

    def reset_sequence(self) -> None:
        self._seq_reset = True
        self.sequence = {"enabled": self.vision, "sequence": [None] * 10, "confident": [False] * 10,
                         "start_known": False, "complete": False, "cycles": 0.0, "report": []}

    def health(self) -> dict:
        age = time.monotonic() - self.frame_stamp if self.frame_stamp else None
        temp = self.temp_c
        return {"frame_age_s": None if age is None else round(age, 2),
                "fps": round(self.fps, 1), "yolo_fps": round(self.yolo_fps, 1),
                "yolo_available": self.model is not None, "yolo_on": self.yolo_on,
                "vision": self.vision, "temp_c": temp,
                "throttled": bool(temp is not None and temp >= 80.0),
                "width": self.detections.get("width"), "height": self.detections.get("height")}

    def wait_jpeg(self):
        with self.lock:
            self.lock.wait(timeout=2.0)
            return self.jpeg


def make_handler(processor: Processor, capturer: Capturer):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):  # keine Log-Zeile pro Bild
            pass

        def _reply(self, body: bytes, ctype: str, extra=None) -> None:
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            for key, value in (extra or {}).items():
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            url = urlparse(self.path)
            params = parse_qs(url.query)
            prefix = params.get("prefix", ["img"])[0]
            if url.path == "/snap":
                capturer.snap(prefix)
            elif url.path == "/series":
                capturer.prefix = prefix
                capturer.series_on = params.get("on", ["0"])[0] == "1"
            elif url.path == "/sequence/reset":
                processor.reset_sequence()
                self._reply(json.dumps(processor.sequence).encode(), "application/json")
                return
            elif url.path == "/mode":
                if "yolo" in params:
                    processor.yolo_on = params["yolo"][0] == "1"
                self._reply(json.dumps(processor.health()).encode(), "application/json")
                return
            else:
                self.send_error(404)
                return
            self._reply(capturer.status(), "application/json")

        def do_GET(self):
            if self.path == "/detections":
                self._reply(json.dumps(processor.detections).encode(), "application/json")
                return
            if self.path == "/sequence":
                self._reply(json.dumps(processor.sequence).encode(), "application/json")
                return
            if self.path == "/health":
                self._reply(json.dumps(processor.health()).encode(), "application/json")
                return
            if self.path == "/status":
                self._reply(capturer.status(), "application/json")
                return
            if self.path == "/captures.zip":
                name = f"rov_captures_{datetime.now().strftime('%Y%m%d_%H%M')}.zip"
                self._reply(capturer.zip_bytes(), "application/zip",
                            {"Content-Disposition": f'attachment; filename="{name}"'})
                return
            if self.path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(PAGE)
                return
            if self.path.startswith("/stream"):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                try:
                    while True:
                        jpeg = processor.wait_jpeg()
                        if jpeg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    return
            self.send_error(404)

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--device", default="")
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--detect", action="store_true", help="YOLO-Erkennung einzeichnen")
    parser.add_argument("--vision", action="store_true", help="Ball (Farbe+Kreis) und ArUco in jedem Bild")
    parser.add_argument("--aruco-dict", default="4X4_50",
                        help="Woerterbuch der Task-1-Tags (Project Plan: 4X4_50); 'auto' probiert alle Familien")
    parser.add_argument("--slot-s", type=float, default=3.0,
                        help="Startwert fuer die Anzeigedauer eines Tags in Sekunden (Project Plan: 2 s; am 10.12. "
                             "im Pool gemessen: 3 s). Der Decoder schaetzt die Dauer selbst zwischen 1,7 und 3,6 s.")
    parser.add_argument("--model", default="")
    parser.add_argument("--conf", type=float, default=0.3)
    parser.add_argument("--imgsz", type=int, default=320)
    parser.add_argument("--yolo-off", action="store_true",
                        help="YOLO laden, aber pausiert starten (einschalten per Knopf oder POST /mode?yolo=1)")
    args = parser.parse_args()
    if not args.model:
        base = os.path.expanduser("~/yolo-lab")
        # Bevorzugt das eigene Golfball-Modell, sonst das Muell-Modell aus dem Lab.
        candidates = [f"{base}/models/golfball-fp16-{args.imgsz}_ncnn_model",
                      f"{base}/models/yolo11n-fp16-{args.imgsz}_ncnn_model",
                      f"{base}/weights/yolo11n-fp16_ncnn_model"]
        args.model = next((c for c in candidates if os.path.isdir(c)), candidates[-1])

    device = find_camera(args.device)
    camera = Camera(device, args.width, args.height)
    processor = Processor(camera, args.model if args.detect else "", args.conf, args.imgsz,
                          vision=args.vision, aruco_dict=args.aruco_dict, slot_s=args.slot_s)
    if args.yolo_off:
        processor.yolo_on = False
    capturer = Capturer(camera)
    server = ThreadingHTTPServer(("0.0.0.0", args.port), make_handler(processor, capturer))
    server.daemon_threads = True
    mode = f"mit YOLO ({os.path.basename(args.model)})" if args.detect else "ohne Erkennung"
    print(f"Kamera {device}, {mode}. Browser: http://<Pi-IP>:{args.port}  (Strg+C beendet)", flush=True)
    print(f"Fotos landen in {CAPTURE_DIR} ({capturer.count()} vorhanden)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
