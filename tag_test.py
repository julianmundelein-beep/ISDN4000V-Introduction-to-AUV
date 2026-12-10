#!/usr/bin/env python3
"""Tag-Test fuer Task 1: Display starten, Kamera lesen lassen, mit der Wahrheit vergleichen.

Das Tag-Display (ESP32-S3) haengt per USB am Laptop. Es meldet sich seriell mit
"ESP32 ready. Send R to display a random sequence." und antwortet auf "R" mit
"Sequence: 2, 41, 11, ..." - das ist die Wahrheit. Der Test

  1. startet am Display eine neue Zufallsfolge (R) und liest sie mit,
  2. setzt die Auswertung des Kamera-Servers zurueck (/sequence/reset),
  3. schaut einige Zyklen lang zu, was die Kamera liest (/detections, /sequence),
  4. vergleicht: stimmt die Reihenfolge, stimmt der Anfang, welche Tags fehlen,
     welche Nummern wurden falsch gelesen,
  5. speichert Bilder aus den Luecken (kein Tag erkannt), damit man sieht, warum.

Nichts davon faehrt das ROV: es wird nur das Display angesprochen und der
Kamera-Server gelesen. Die Bridge (Port 5005) wird nicht beruehrt, das
Steuerprogramm kann nebenher laufen.

    python3.13 tag_test.py                  # Display automatisch suchen, 3 Zyklen
    python3.13 tag_test.py --zyklen 2
    python3.13 tag_test.py --ohne-display --wahrheit 2,41,11,34,32,31,47,45,7,5
    python3.13 tag_test.py --ohne-display   # nur zeigen, was die Kamera liest

Hinweis: Das Oeffnen des seriellen Anschlusses startet das Display neu; danach
laeuft die mit R gestartete Folge weiter, bis der Anschluss wieder geoeffnet wird.
"""

import argparse
import glob
import json
import os
import sys
import time
import urllib.request
from collections import Counter
from typing import Dict, List, Optional, Sequence, Tuple

N_TAGS = 10
SLOT_S = 3.0                      # Display am 10.12.: 3 s je Tag, 3 s weiss
PORT_PATTERNS = ("/dev/cu.usbmodem*", "/dev/cu.wchusbserial*", "/dev/cu.usbserial*", "/dev/ttyACM*", "/dev/ttyUSB*")
DEFAULT_OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "YOLO-Lab", "captures")


# ---------------------------------------------------------------- Auswertung (ohne Hardware pruefbar)

def parse_sequence_line(line: str) -> Optional[List[int]]:
    """'Sequence: 2, 41, 11' -> [2, 41, 11]; andere Zeilen -> None."""
    if "sequence:" not in line.lower():
        return None
    numbers = []
    for part in line.split(":", 1)[1].replace(";", ",").split(","):
        part = part.strip()
        if part.lstrip("-").isdigit():
            numbers.append(int(part))
    return numbers or None


def best_rotation(read: Sequence[Optional[int]], truth: Sequence[int]) -> Tuple[int, int]:
    """Um wie viele Plaetze ist die gelesene Folge gegen die Wahrheit verschoben?

    Rueckgabe (Verschiebung, Treffer). Verschiebung 0 = Anfang stimmt.
    """
    n = len(truth)
    best = (0, -1)
    for shift in range(n):
        hits = sum(1 for i in range(min(n, len(read))) if read[i] is not None and read[i] == truth[(i + shift) % n])
        if hits > best[1]:
            best = (shift, hits)
    return best


def compare(read: Sequence[Optional[int]], truth: Sequence[int]) -> dict:
    """Gelesene Folge gegen die Wahrheit: exakt, verschoben, fehlend, falsch."""
    n = len(truth)
    read = list(read) + [None] * max(0, n - len(read))
    exact = sum(1 for i in range(n) if read[i] == truth[i])
    shift, hits = best_rotation(read, truth)
    in_read = [x for x in read if x is not None]
    return {
        "exact": exact,
        "shift": shift,
        "hits_shifted": hits,
        "missing": [t for t in truth if t not in in_read],
        "wrong": [x for x in in_read if x not in truth],
        "passed": exact == n,
        "order_ok": hits == n,
    }


def runs(samples: Sequence[Tuple[float, Optional[int]]], gap_s: float = 1.0) -> List[Tuple[Optional[int], float, float, int]]:
    """Messpunkte (Zeit, ID oder None) zu Abschnitten zusammenfassen: (ID, von, bis, Anzahl).

    Kurze Aussetzer bis gap_s innerhalb derselben ID zaehlen zum Abschnitt.
    """
    out: List[List] = []
    for t, tag in samples:
        if tag is None:
            continue
        if out and out[-1][0] == tag and t - out[-1][2] <= gap_s:
            out[-1][2] = t
            out[-1][3] += 1
        else:
            out.append([tag, t, t, 1])
    return [tuple(r) for r in out]


def gaps(samples: Sequence[Tuple[float, Optional[int]]], min_s: float = 1.0) -> List[Tuple[float, float]]:
    """Zeitraeume ohne erkannten Tag, die laenger als min_s sind: (von, bis)."""
    out, last_seen = [], None
    for t, tag in samples:
        if tag is not None:
            if last_seen is not None and t - last_seen >= min_s:
                out.append((last_seen, t))
            last_seen = t
        elif last_seen is None:
            last_seen = t
    if samples and last_seen is not None and samples[-1][0] - last_seen >= min_s:
        out.append((last_seen, samples[-1][0]))
    return out


def fmt_seq(seq: Sequence[Optional[int]]) -> str:
    return " ".join("__" if x is None else f"{x:2d}" for x in seq)


# ---------------------------------------------------------------- Kamera-Server

class Camera:
    def __init__(self, host: str, port: int) -> None:
        self.base = f"http://{host}:{port}"

    def get(self, path: str, timeout: float = 1.5) -> Optional[dict]:
        try:
            with urllib.request.urlopen(self.base + path, timeout=timeout) as resp:
                return json.loads(resp.read().decode("utf-8"))
        except (OSError, ValueError):
            return None

    def post(self, path: str, timeout: float = 2.0) -> bool:
        try:
            request = urllib.request.Request(self.base + path, data=b"", method="POST")
            with urllib.request.urlopen(request, timeout=timeout) as resp:
                resp.read()
            return True
        except OSError:
            return False

    def frame(self, timeout: float = 2.0) -> Optional[bytes]:
        """Ein JPEG aus dem MJPEG-Strom holen."""
        try:
            with urllib.request.urlopen(self.base + "/stream", timeout=timeout) as resp:
                length = None
                for _ in range(20):
                    line = resp.readline()
                    if not line:
                        return None
                    text = line.decode("latin-1").strip().lower()
                    if text.startswith("content-length:"):
                        length = int(text.split(":", 1)[1])
                    elif text == "" and length:
                        data = resp.read(length)
                        return data if data[:2] == b"\xff\xd8" else None
        except (OSError, ValueError):
            return None
        return None


# ---------------------------------------------------------------- Display

def find_port() -> Optional[str]:
    for pattern in PORT_PATTERNS:
        ports = sorted(glob.glob(pattern))
        if ports:
            return ports[0]
    return None


def start_display(port: str, log=print):
    """Display neu starten lassen, R senden, die gemeldete Folge lesen.

    Rueckgabe (Folge oder None, offener Anschluss oder None). Der Anschluss bleibt
    offen, damit das Display waehrend des Tests nicht noch einmal neu startet.
    """
    try:
        import serial
    except ModuleNotFoundError:
        log("pyserial fehlt: python3.13 -m pip install pyserial  (oder --ohne-display --wahrheit ...)")
        return None, None
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, 115200, 0.2
    ser.dtr = False
    ser.rts = False
    try:
        ser.open()
    except (OSError, serial.SerialException) as error:
        log(f"Display {port} laesst sich nicht oeffnen: {error}")
        return None, None
    text, t0 = "", time.time()
    while time.time() - t0 < 6.0 and "ready" not in text.lower():
        text += ser.read(2048).decode("utf-8", "replace")
    if "ready" not in text.lower():
        log("Display meldet sich nicht mit 'ready' - R wird trotzdem gesendet")
    time.sleep(0.3)
    ser.reset_input_buffer()
    ser.write(b"R")
    ser.flush()
    buf, t0 = "", time.time()
    while time.time() - t0 < 15.0:
        buf += ser.read(2048).decode("utf-8", "replace")
        for line in buf.splitlines():
            seq = parse_sequence_line(line)
            if seq and (buf.endswith("\n") or "Starting" in buf):
                return seq, ser
    log("Display hat keine 'Sequence:'-Zeile gemeldet")
    return None, ser


# ---------------------------------------------------------------- Ablauf

def run(args) -> int:
    cam = Camera(args.host, args.vision_port)
    health = cam.get("/health", 3.0)
    if health is None:
        print(f"FEHLER: Kamera-Server {cam.base} antwortet nicht (bash live_view.sh --vision im Ordner YOLO-Lab)")
        return 2
    print(f"Kamera-Server: {health.get('fps', '?')} Bilder/s, {health.get('width', '?')}x{health.get('height', '?')}")

    truth: Optional[List[int]] = None
    ser = None
    if args.wahrheit:
        truth = [int(x) for x in args.wahrheit.replace(" ", "").split(",") if x]
    if not args.ohne_display:
        port = args.port or find_port()
        if port is None:
            print("Kein Display am USB gefunden (--port angeben oder --ohne-display)")
        else:
            print(f"Display: {port} - neue Zufallsfolge (R)")
            seq, ser = start_display(port)
            if seq:
                truth = seq
    if truth:
        print(f"Wahrheit:  {fmt_seq(truth)}")
        if len(truth) != N_TAGS:
            print(f"Hinweis: {len(truth)} statt {N_TAGS} Tags gemeldet")
    else:
        print("Keine Wahrheit bekannt: es wird nur gezeigt, was die Kamera liest")

    if not cam.post("/sequence/reset"):
        print("Hinweis: /sequence/reset ging nicht - die Auswertung enthaelt noch alte Bilder")
    period = (N_TAGS + 1) * SLOT_S
    duration = args.zyklen * period + 4.0
    print(f"Lese {args.zyklen} Zyklen (ca. {duration:.0f} s). Display ganz ins Bild, ruhig halten. Strg+C bricht ab.\n")

    out_dir = os.path.abspath(args.out)
    stamp = time.strftime("%H%M%S")
    samples: List[Tuple[float, Optional[int]]] = []
    sizes: Dict[int, List[float]] = {}
    sequence: dict = {}
    photos: List[str] = []
    wrong: List[int] = []
    last_seq = -1
    t0 = time.time()
    t_status = t_sequence = 0.0
    t_last_tag = t0
    gap_shots = 0
    try:
        while True:
            now = time.time()
            elapsed = now - t0
            if elapsed >= duration:
                break
            det = cam.get("/detections", 1.0)
            if det is not None and det.get("seq") != last_seq:
                last_seq = det.get("seq")
                tags = det.get("aruco") or []
                tag = max(tags, key=lambda t: t.get("size", 0)) if tags else None
                samples.append((elapsed, int(tag["id"]) if tag else None))
                if tag:
                    sizes.setdefault(int(tag["id"]), []).append(float(tag.get("size", 0)))
                    t_last_tag, gap_shots = now, 0
                    # Nummer, die das Display gar nicht zeigt: Bild sichern (hoechstens 8, je Nummer 2)
                    wrong_id = int(tag["id"])
                    if (truth and wrong_id not in truth and not args.keine_fotos
                            and len(wrong) < 8 and wrong.count(wrong_id) < 2):
                        data = cam.frame()
                        if data:
                            os.makedirs(out_dir, exist_ok=True)
                            name = os.path.join(out_dir, f"tagtest_{stamp}_{elapsed:05.1f}s_falsch{wrong_id}.jpg")
                            with open(name, "wb") as fh:
                                fh.write(data)
                            wrong.append(wrong_id)
                            photos.append(name)
            # Bild aus der Luecke: nach 1,2 s und nach 2,2 s ohne Tag
            if not args.keine_fotos and now - t_last_tag >= 1.2 + gap_shots and gap_shots < 2 and len(photos) - len(wrong) < args.max_fotos:
                gap_shots += 1
                data = cam.frame()
                if data:
                    os.makedirs(out_dir, exist_ok=True)
                    name = os.path.join(out_dir, f"tagtest_{stamp}_{elapsed:05.1f}s.jpg")
                    with open(name, "wb") as fh:
                        fh.write(data)
                    photos.append(name)
            if now - t_sequence >= 1.0:
                t_sequence = now
                sequence = cam.get("/sequence", 1.0) or sequence
            if now - t_status >= 3.0:
                t_status = now
                current = samples[-1][1] if samples else None
                shown = "--" if current is None else f"{current:2d}"
                print(f"{elapsed:5.0f} s  jetzt: {shown}   Folge: {fmt_seq(sequence.get('sequence') or [None] * N_TAGS)}"
                      f"   sicher: {sum(bool(c) for c in sequence.get('confident') or [])}/{N_TAGS}")
            time.sleep(0.04)
    except KeyboardInterrupt:
        print("\nabgebrochen - Auswertung bis hierher")
    finally:
        if ser is not None:
            ser.close()

    sequence = cam.get("/sequence", 2.0) or sequence
    return report(truth, sequence, samples, sizes, photos)


def report(truth, sequence: dict, samples, sizes, photos) -> int:
    read = list(sequence.get("sequence") or [None] * N_TAGS)
    confident = list(sequence.get("confident") or [False] * N_TAGS)
    frames = len(samples)
    with_tag = sum(1 for _, tag in samples if tag is not None)
    counts = Counter(tag for _, tag in samples if tag is not None)
    print("\n================ Ergebnis ================")
    if truth:
        print(f"Wahrheit:  {fmt_seq(truth)}")
    print(f"Gelesen:   {fmt_seq(read)}   (sicher: {sum(map(bool, confident))}/{N_TAGS}, "
          f"Anfang {'erkannt' if sequence.get('start_known') else 'unbekannt'}, "
          f"{sequence.get('cycles', 0):.1f} Zyklen, Tag-Dauer {sequence.get('slot_s', 0):.2f} s)")
    print(f"Bilder:    {frames} ausgewertet, in {with_tag} ein Tag ({100.0 * with_tag / max(frames, 1):.0f} %)")

    sections = runs(samples)
    print("\nJe Tag (Bilder mit dieser Nummer, Auftritte, mittlere Groesse im Bild):")
    ids = list(truth) if truth else sorted(counts)
    for tag in ids:
        appear = [r for r in sections if r[0] == tag]
        size = sum(sizes.get(tag, [0])) / max(len(sizes.get(tag, [0])), 1)
        note = "" if counts.get(tag) else "   <-- nie gelesen"
        print(f"  ID {tag:2d}: {counts.get(tag, 0):4d} Bilder, {len(appear)} Auftritte, {size:5.0f} px{note}")
    extra = sorted(tag for tag in counts if truth and tag not in truth)
    if extra:
        print("Falsch gelesene Nummern (nicht in der Wahrheit): "
              + ", ".join(f"{tag} ({counts[tag]} Bilder)" for tag in extra))

    holes = gaps(samples, 1.0)
    if holes:
        print("\nLuecken ohne Tag (> 1 s; je Zyklus ist eine davon der weisse Bildschirm, ca. 3 s):")
        print("  " + ", ".join(f"{a:.0f}-{b:.0f} s ({b - a:.1f} s)" for a, b in holes))
    if photos:
        print(f"\n{len(photos)} Bilder aus Luecken und von Falschlesungen gespeichert, z. B. {photos[0]}")

    print()
    if not truth:
        ok = bool(sequence.get("complete"))
        print("VOLLSTAENDIG GELESEN" if ok else "NICHT VOLLSTAENDIG (ohne Wahrheit kein Vergleich)")
        return 0 if ok else 1
    result = compare(read, truth)
    if result["passed"]:
        print("BESTANDEN: Reihenfolge und Anfang stimmen.")
        return 0
    if result["order_ok"]:
        print(f"REIHENFOLGE STIMMT, ANFANG FALSCH: um {result['shift']} Plaetze verschoben "
              "(weisser Bildschirm nicht richtig erkannt).")
        return 1
    print(f"NICHT BESTANDEN: {result['exact']}/{N_TAGS} Plaetze exakt richtig; bei Verschiebung um "
          f"{result['shift']} Plaetze stimmen {result['hits_shifted']}/{N_TAGS}.")
    if result["missing"]:
        print("  Fehlt in der gelesenen Folge: " + ", ".join(map(str, result["missing"])))
    if result["wrong"]:
        print("  Falsch in der gelesenen Folge: " + ", ".join(map(str, result["wrong"])))
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(description="Tag-Test fuer Task 1 (Display am USB, Kamera-Server am Pi)")
    parser.add_argument("--host", default="192.168.2.2")
    parser.add_argument("--vision-port", type=int, default=8081)
    parser.add_argument("--port", help="serieller Anschluss des Displays (sonst automatisch)")
    parser.add_argument("--zyklen", type=float, default=3.0, help="so viele Zyklen zusehen (Vorgabe 3, je ca. 33 s)")
    parser.add_argument("--wahrheit", help="Folge von Hand, z. B. 2,41,11,34,32,31,47,45,7,5")
    parser.add_argument("--ohne-display", action="store_true", help="Display nicht ansprechen (laeuft schon)")
    parser.add_argument("--keine-fotos", action="store_true", help="keine Bilder aus den Luecken speichern")
    parser.add_argument("--max-fotos", type=int, default=24)
    parser.add_argument("--out", default=DEFAULT_OUT, help="Ordner fuer die Bilder")
    return run(parser.parse_args())


if __name__ == "__main__":
    sys.exit(main())
