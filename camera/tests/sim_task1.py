#!/usr/bin/env python3
"""Simulation von Task 1: Display mit wechselnden ArUco-Tags vor echten
Pool-Hintergruenden (aus captures/), mit Perspektive, Unschaerfe, Truebung,
Rauschen und JPEG. Prueft Erkennung + Reihenfolgen-Decoder gegen die Wahrheit.

    python tests/sim_task1.py [--trials 6] [--save beispiel.jpg]
"""
import argparse
import os
import random
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE / "vision"))
from aruco_detect import ArucoFinder          # noqa: E402
from aruco_sequence import TagSequenceDecoder  # noqa: E402

PX_PER_CM = 20  # Display 15 x 8 cm -> 300 x 160 px


def display_image(tag, quiet: bool) -> np.ndarray:
    """Aktive Displayflaeche 15x8 cm; Tag 8x8 cm in der Mitte. tag=None -> weiss."""
    canvas = np.full((8 * PX_PER_CM, 15 * PX_PER_CM), 255, np.uint8)
    if tag is not None:
        side = 8 * PX_PER_CM
        inner = int(side * 0.78) if quiet else side  # mit / ohne weissen Rand im 8-cm-Feld
        marker = cv2.resize(tag, (inner, inner), interpolation=cv2.INTER_NEAREST)
        y0 = (side - inner) // 2
        x0 = (canvas.shape[1] - inner) // 2
        canvas[y0:y0 + inner, x0:x0 + inner] = marker
    return cv2.copyMakeBorder(canvas, 24, 24, 24, 24, cv2.BORDER_CONSTANT, value=35)  # dunkles Gehaeuse


def place(bg, disp, cx, cy, tag_px, roll_deg, yaw_deg):
    h, w = disp.shape[:2]
    scale = tag_px / (8 * PX_PER_CM)
    half_w, half_h = scale * w / 2, scale * h / 2
    k = np.cos(np.radians(yaw_deg))               # seitliche Verkuerzung
    persp = 0.18 * np.sin(np.radians(yaw_deg))    # eine Seite erscheint kleiner
    pts = np.array([[-half_w * k, -half_h * (1 - persp)], [half_w * k, -half_h * (1 + persp)],
                    [half_w * k, half_h * (1 + persp)], [-half_w * k, half_h * (1 - persp)]], np.float32)
    c, s = np.cos(np.radians(roll_deg)), np.sin(np.radians(roll_deg))
    pts = pts @ np.array([[c, s], [-s, c]], np.float32) + np.array([cx, cy], np.float32)
    H = cv2.getPerspectiveTransform(np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32), pts)
    size = (bg.shape[1], bg.shape[0])
    # Bildschirm leuchtet: helle Flaechen ueberstrahlen leicht
    glow = cv2.GaussianBlur(disp, (0, 0), 1.5)
    warped = cv2.warpPerspective(cv2.cvtColor(glow, cv2.COLOR_GRAY2BGR), H, size, flags=cv2.INTER_AREA)
    mask = cv2.warpPerspective(np.full(disp.shape, 255, np.uint8), H, size)
    out = bg.copy()
    out[mask > 127] = warped[mask > 127]
    return out


def degrade(img, level, rng):
    veil = {"leicht": 0.12, "mittel": 0.28, "schwer": 0.42}[level]
    blur = {"leicht": 0.6, "mittel": 1.3, "schwer": 2.0}[level]
    noise = {"leicht": 3, "mittel": 6, "schwer": 9}[level]
    out = img.astype(np.float32)
    out = out * (1 - veil) + np.array([150, 140, 60], np.float32) * veil   # blaugruene Truebung (BGR)
    out *= np.array([1.0, 0.95, 0.82], np.float32)                           # Rot wird geschluckt
    out = cv2.GaussianBlur(out, (0, 0), blur)
    if level != "leicht" and rng.random() < 0.3:                             # Bewegungsunschaerfe
        k = rng.choice([5, 7, 9])
        kernel = np.zeros((k, k), np.float32)
        kernel[k // 2, :] = 1.0 / k
        out = cv2.filter2D(out, -1, kernel)
    out += rng.normal(0, noise, out.shape)
    out = np.clip(out, 0, 255).astype(np.uint8)
    ok, buf = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 70])
    return cv2.imdecode(buf, cv2.IMREAD_COLOR)


def make_scene(backgrounds, dict_name, seed):
    """Zufaellige Wahrheit (10 IDs) und Tag-Bilder fuer einen Durchlauf."""
    random.seed(seed)
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, "DICT_" + dict_name))
    n_ids = dictionary.bytesList.shape[0]
    truth = random.sample(range(n_ids), 10)
    tags = [cv2.aruco.generateImageMarker(dictionary, i, 200) for i in truth]
    if backgrounds:
        bg = cv2.resize(cv2.imread(str(random.choice(backgrounds))), (640, 480))
    else:
        # ohne Beckenfotos: blaugruener Verlauf mit Rauschen als Ersatz-Hintergrund
        rng = np.random.default_rng(seed)
        ramp = np.linspace(0.0, 1.0, 480)[:, None, None]
        bg = (np.array([150, 140, 60]) * (1.0 - 0.4 * ramp) + rng.normal(0, 6, (480, 640, 3)))
        bg = np.clip(bg, 0, 255).astype(np.uint8)
    return truth, tags, bg


def frame_stream(truth, tags, bg, level, quiet, seed, slot_true=2.0, fps=20.0,
                 cycles=2.6, tag_px=(45, 100), dropout=True):
    """Erzeugt (Zeit, Kamerabild) eines Durchlaufs."""
    rng = np.random.default_rng(seed)
    phase = rng.uniform(0, 11)
    size = rng.uniform(*tag_px)
    cx, cy = rng.uniform(220, 420), rng.uniform(170, 310)
    vx = vy = 0.0
    roll, yaw = rng.uniform(-6, 6), rng.uniform(-22, 22)
    lost_from = rng.uniform(8, 40) if dropout else 1e9   # ROV verliert das Display 2 s
    t = 0.0
    total = cycles * 11 * slot_true
    while t < total:
        slot = int(((t / slot_true) + phase) % 11)       # 0 = weiss, 1..10 = Tags
        disp = display_image(None if slot == 0 else tags[slot - 1], quiet)
        vx = 0.9 * vx + rng.normal(0, 0.5)
        vy = 0.9 * vy + rng.normal(0, 0.4)                # langsames Driften des ROV
        cx = float(np.clip(cx + vx, 120, 520))
        cy = float(np.clip(cy + vy, 110, 370))
        yaw = float(np.clip(yaw + rng.normal(0, 0.3), -28, 28))
        frame = place(bg, disp, cx, cy, size, roll, yaw)
        if lost_from <= t < lost_from + 2.0:
            frame = bg.copy()
        yield t, degrade(frame, level, rng)
        t += 1.0 / fps + rng.normal(0, 0.004)


def score_result(res, truth):
    """Punkte nach Wettbewerbsregel: +0,5 je richtige ID, -0,5 je falsche, +2 Reihenfolge."""
    correct = sum(1 for i in res["report"] if i in truth)
    wrong = len(res["report"]) - correct
    order_ok = len(res["report"]) >= 5 and wrong == 0 and \
        res["report"] == [i for i in truth if i in res["report"]] and res["start_known"]
    score = max(0.0, 0.5 * correct - 0.5 * wrong) + (2.0 if order_ok else 0.0)
    return score, correct, wrong, order_ok


def run_trial(backgrounds, dict_name, level, quiet, seed, slot_true=2.0, fps=20.0,
              cycles=2.6, tag_px=(45, 100), dropout=True, save=None, finder_dict="4X4_50",
              slot_s=2.0, stop_at=None):
    """finder_dict: Woerterbuch des Suchers ("4X4_50" wie im Project Plan oder "auto").
    stop_at: Auswertung schon nach so vielen Sekunden (wie viel Lesezeit reicht?)."""
    truth, tags, bg = make_scene(backgrounds, dict_name, seed)
    finder = ArucoFinder(finder_dict)
    decoder = TagSequenceDecoder(slot_s=slot_s)
    ms, n = [], 0
    for t, frame in frame_stream(truth, tags, bg, level, quiet, seed, slot_true, fps, cycles, tag_px, dropout):
        if stop_at is not None and t > stop_at:
            break
        t0 = time.perf_counter()
        found = finder.detect(frame)
        levels = finder.display_levels(frame)
        tag_id = max(found, key=lambda d: d["size"])["id"] if found else None
        decoder.feed(t, tag_id, levels)
        ms.append((time.perf_counter() - t0) * 1000)
        if save and n == 40:
            cv2.imwrite(save, frame)
        n += 1
    res = decoder.result()
    score, correct, wrong, order_ok = score_result(res, truth)
    return {"exact": res["sequence"] == truth and res["start_known"], "score": score,
            "correct": correct, "wrong": wrong, "order": order_ok, "family": finder.locked,
            "ms": float(np.median(ms)), "truth": truth, "res": res}


def main():
    """Tabelle fuer die Regeln des finalen Project Plan: DICT_4X4_50, 2 s je Tag, 2 s Weiss."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=6)
    ap.add_argument("--save", default="")
    ap.add_argument("--finder", default="4X4_50", help="Woerterbuch des Suchers, z. B. 4X4_50 oder auto")
    ap.add_argument("--stop-at", type=float, default=None, help="nur so viele Sekunden mitlesen")
    ap.add_argument("--slot", type=float, default=2.0, help="wahre Anzeigedauer je Tag (am 10.12. im Pool: 3 s)")
    ap.add_argument("--slot-s", type=float, default=2.0, help="Startwert des Decoders fuer die Anzeigedauer")
    args = ap.parse_args()
    # Hintergruende ohne die Aufnahmen vom echten Display (10.12., 03:31-03:34 Pi-Zeit): Dort ist schon ein Tag im Bild.
    backgrounds = [p for p in sorted(Path(os.environ.get("ROV_CAPTURES", HERE / "captures")).glob("*.jpg")) if p.stat().st_size > 0
                   and not ("_20261011_0331" <= p.name[p.name.find("_"):][:14] <= "_20261011_0334")]
    print(f"{len(backgrounds)} Pool-Hintergruende, {args.trials} Durchlaeufe je Zeile, Sucher {args.finder}, "
          f"{'2,6 Zyklen' if args.stop_at is None else f'{args.stop_at:.0f} s Lesezeit'}, 20 Bilder/s, "
          f"{args.slot:.1f} s je Tag (Decoder-Startwert {args.slot_s:.1f} s)")
    print(f"{'Stoerung':8s} {'Rand':5s} | exakt | Punkte (max 7) | falsche IDs | ms/Bild")
    seed = 0
    for level in ("leicht", "mittel", "schwer"):
        for quiet in (True, False):
            rs = []
            for _ in range(args.trials):
                seed += 1
                rs.append(run_trial(backgrounds, "4X4_50", level, quiet, seed,
                                    slot_true=args.slot * random.Random(seed).choice([1.0, 1.0, 1.03, 0.98]),
                                    finder_dict=args.finder, stop_at=args.stop_at, slot_s=args.slot_s,
                                    save=args.save if (seed == 1 and args.save) else None))
            print(f"{level:8s} {'ja' if quiet else 'nein':5s} | "
                  f"{sum(r['exact'] for r in rs)}/{len(rs)}   | {np.mean([r['score'] for r in rs]):5.2f}          | "
                  f"{sum(r['wrong'] for r in rs):3d}         | {np.median([r['ms'] for r in rs]):5.1f}", flush=True)


if __name__ == "__main__":
    main()
