#!/usr/bin/env python3
"""Pruefung von vision/pool_detect.py an den echten Beckenfotos in captures/.

Feste Erwartungen: Scheibe dort, wo sie klar zu sehen ist (Lage und Groesse mit
Toleranz), Pfosten in den Nah-Bildern, Tore mit Seite und Stangenfarbe, und
nichts davon in Display-, Rack- und Stoerbildern. Die Soll-Werte sind am
eingezeichneten Bild mit dem Auge geprueft, nicht unabhaengig vermessen.

    ~/.cache/isdn-venv/bin/python tests/test_pool_detect.py

Fehlen die Fotos, wird das gemeldet und mit 0 beendet.
"""
import glob
import os
import sys
import time
from pathlib import Path

import cv2

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE / "vision"))
from pool_detect import PoolFinder   # noqa: E402

# Beckenfotos liegen nicht im Repo: bash camera/fetch_captures.sh holt sie vom Pi nach camera/captures/,
# ROV_CAPTURES zeigt auf einen anderen Ordner.
CAPTURES = Path(os.environ.get("ROV_CAPTURES", HERE / "captures"))
# Stoerbilder (Kabel, Blasen, Rack, anderes ROV), optional; fehlt der Ordner, entfaellt der Block
FALSCH_DIR = CAPTURES / "stoerbilder"

TOL_CENTER = 15        # Pixel: Mitte der Scheibe
TOL_SIZE = 0.20        # Anteil: Breite und Hoehe der Scheibe
TOL_POST_X = 15        # Pixel
TOL_POST_Y = 25
TOL_GATE_X = 25
TOL_GATE_W = 0.15

# tagtest_224046_*: Nummer = Position in der sortierten Liste (0..23)
TAG_DISCS = {          # Nummer: (cx, cy, w, h)
    3: (176, 220, 170, 81), 4: (289, 210, 162, 80), 5: (340, 148, 152, 65), 6: (378, 136, 148, 59),
    7: (438, 124, 131, 49), 8: (437, 119, 124, 50), 9: (403, 124, 122, 48), 10: (411, 122, 128, 49),
    11: (407, 117, 122, 50), 12: (392, 115, 127, 50), 13: (404, 122, 123, 51), 14: (412, 120, 127, 49),
    15: (427, 122, 126, 52), 16: (430, 124, 130, 53), 17: (445, 107, 120, 50), 18: (436, 108, 122, 50),
    19: (416, 107, 143, 46), 20: (372, 86, 107, 46), 21: (384, 90, 105, 37), 22: (375, 74, 94, 33),
    23: (404, 82, 87, 29),
}
TAG_RED_POSTS = {      # Nummer: (x, y_top, y_bottom); None = nicht pruefen
    7: (301, 126, 476), 8: (304, 113, 448), 9: (264, 122, 380), 10: (262, 116, 369), 11: (256, 111, 365),
    12: (238, 118, 374), 13: (261, 128, 379), 14: (275, 130, 366), 15: (319, 139, 480),
    16: (344, None, 480),      # oben haengt der eingeblendete rote "ball"-Kreis am Pfosten
    17: (374, 117, 468), 18: (394, 104, 439), 19: (355, 86, 389), 20: (287, 48, 307), 21: (303, 43, 277),
    22: (298, 25, 218), 23: (334, 26, 210),
}
TAG_GATES = {          # Nummer: (cx, w, rot_links, farbe)
    19: (191, 328, False, "orange"), 20: (154, 266, False, "orange"),
    21: (182, 242, False, "orange"), 23: (233, 203, False, "orange"),
}

# golfball_*: Fahrten vom 10./11.10., ohne eingeblendete Schrift
G = "golfball_20261011_"
G_DISCS = {            # ganz im Bild: (cx, cy, w, h)
    G + "033805_144": (453, 90, 118, 43),       # fern, hinter dem Tor
    G + "033809_164": (322, 130, 156, 61),
    G + "033812_180": (312, 216, 223, 113),
    G + "033817_204": (316, 298, 457, 257),     # nah, Greifer davor
    G + "034245_612": (274, 132, 186, 76),
    G + "034248_628": (453, 219, 252, 128),
    G + "034251_651": (262, 344, 372, 237),     # Greifer und Ball verdecken den Ring unten
}
G_DISCS_CUT = {        # ragt ueber den Bildrand: oberer Rand des Rings (y)
    G + "033820_221": 116, G + "033832_280": 150, G + "033852_420": 249,
    G + "033905_493": 194, G + "034254_668": 210,
}
G_POSTS = [            # (Datei, farbe, x, y_top, y_bottom)
    (G + "033804_141", "gruen", 342, 54, 341),
    (G + "033805_144", "rot", 536, 49, 358),
    (G + "033805_144", "gruen", 134, 71, 392),
    (G + "033934_663", "rot", 556, 146, 402),
    (G + "033940_686", "rot", 198, 0, 394),
    (G + "033940_686", "gruen", 558, 1, 275),
    (G + "034237_569", "gruen", 321, 0, 334),
]
G_GATES = {            # (cx, w, rot_links, farbe)
    G + "033805_144": (335, 402, False, "orange"),
    G + "033806_147": (339, 464, False, "orange"),
    G + "033939_684": (458, 302, True, "orange"),      # von der anderen Seite: rot links
    G + "033940_686": (378, 360, True, "orange"),
    G + "033941_689": (324, 443, True, "orange"),
}
G_NOTHING = [          # weder Scheibe noch Tor
    "golfball_20261010_223120_319", "golfball_20261010_223214_211", "golfball_20261010_223447_236",  # andere Kamera
    G + "033125_045", G + "033135_084", G + "033155_193", G + "033222_359", G + "033249_509",        # Display-Kasten
    G + "033315_626", G + "033321_659", G + "033325_680", G + "033331_723", G + "033333_736",        # (rotes Gehaeuse)
    G + "033721_961", G + "033952_748", G + "034032_941", G + "034153_353",                          # Rack
    G + "033910_518", G + "033922_596",                                                              # Bodenquadrat
]

finder = PoolFinder()
failures = 0
times = []


def report(ok, text):
    global failures
    if not ok:
        failures += 1
    print(("ok      " if ok else "FEHLER  ") + text)


def detect(path):
    img = cv2.imread(str(path))
    if img is None:
        return None
    t0 = time.perf_counter()
    found = finder.detect(img)
    times.append(time.perf_counter() - t0)
    return found


def kinds(found, kind, farbe=None):
    return [d for d in found if d["kind"] == kind and (farbe is None or d.get("farbe") == farbe)]


def check_disc(name, found, want):
    cx, cy, w, h = want
    discs = kinds(found, "scheibe")
    ok = False
    got = "keine"
    if discs:
        d = discs[0]
        got = f"({d['cx']:.0f},{d['cy']:.0f}) {d['w']:.0f}x{d['h']:.0f}"
        ok = (abs(d["cx"] - cx) <= TOL_CENTER and abs(d["cy"] - cy) <= TOL_CENTER
              and abs(d["w"] - w) <= TOL_SIZE * w and abs(d["h"] - h) <= TOL_SIZE * h
              and 0.0 < d["conf"] <= 1.0 and not d.get("cut")
              and abs(d["dx"] - (d["cx"] - 320) / 320) < 0.01 and abs(d["dy"] - (d["cy"] - 240) / 240) < 0.01)
    report(ok, f"{name}: Scheibe soll ({cx},{cy}) {w}x{h}, ist {got}")


def check_disc_cut(name, found, top):
    discs = kinds(found, "scheibe")
    ok = False
    got = "keine"
    if discs:
        d = discs[0]
        got_top = d["cy"] - d["h"] / 2
        got = f"oberer Rand {got_top:.0f}, Breite {d['w']:.0f}, cut {d.get('cut', False)}"
        ok = (abs(got_top - top) <= 20 and d["w"] >= 400 and d.get("cut") is True
              and -1.0 <= d["dx"] <= 1.0 and -1.0 <= d["dy"] <= 1.0)
    report(ok, f"{name}: angeschnittene Scheibe, oberer Rand soll {top}, ist {got}")


def check_post(name, found, farbe, x, y_top, y_bottom):
    posts = kinds(found, "pfosten", farbe)
    best = min(posts, key=lambda p: abs(p["x"] - x), default=None)
    ok = False
    got = "keiner"
    if best:
        got = f"x {best['x']:.0f}, y {best['y_top']:.0f}-{best['y_bottom']:.0f}"
        ok = (abs(best["x"] - x) <= TOL_POST_X
              and (y_top is None or abs(best["y_top"] - y_top) <= TOL_POST_Y)
              and abs(best["y_bottom"] - y_bottom) <= TOL_POST_Y
              and abs(best["h"] - (best["y_bottom"] - best["y_top"])) < 0.2)
        if y_bottom >= 478 or y_top == 0:
            ok = ok and best.get("cut") is True
    soll_top = "?" if y_top is None else y_top
    report(ok, f"{name}: Pfosten {farbe} soll x {x}, y {soll_top}-{y_bottom}, ist {got}")


def check_gate(name, found, want):
    cx, w, rot_links, farbe = want
    gates = kinds(found, "tor")
    ok = False
    got = "keins"
    if gates:
        g = gates[0]
        got = f"cx {g['cx']:.0f}, w {g['w']:.0f}, rot_links {g['rot_links']}, {g['farbe']}"
        ok = (len(gates) == 1 and abs(g["cx"] - cx) <= TOL_GATE_X and abs(g["w"] - w) <= TOL_GATE_W * w
              and g["rot_links"] is rot_links and g["farbe"] == farbe)
    report(ok, f"{name}: Tor soll cx {cx}, w {w}, rot_links {rot_links}, {farbe}, ist {got}")


def check_nothing(name, found, what=("scheibe", "tor")):
    bad = [d["kind"] for d in found if d["kind"] in what]
    report(not bad, f"{name}: keine {'/'.join(what)}" + (f", gemeldet: {', '.join(bad)}" if bad else ""))


def check_set(label, paths, what=("scheibe", "tor")):
    """Ein ganzer Bildsatz ohne Scheibe/Tor: eine Zeile, bei Fehlern die Dateinamen dazu."""
    bad = []
    n = 0
    for p in paths:
        found = detect(p)
        if found is None:
            continue
        n += 1
        hit = sorted({d["kind"] for d in found if d["kind"] in what})
        if hit:
            bad.append(f"{Path(p).name} ({', '.join(hit)})")
    report(not bad, f"{label}: {n} Bilder ohne {'/'.join(what)}" + (f" - gemeldet in: {'; '.join(bad)}" if bad else ""))


def main():
    tag = sorted(glob.glob(str(CAPTURES / "tagtest_224046_*.jpg")))
    gol = sorted(glob.glob(str(CAPTURES / "golfball_*.jpg")))
    if not tag and not gol:
        print(f"Keine Beckenfotos in {CAPTURES} (tagtest_224046_*.jpg, golfball_*.jpg) - nichts zu pruefen.")
        return 0

    if len(tag) == 24:
        for i in range(3):
            check_nothing(f"tagtest {i:02d} (Display)", detect(tag[i]), ("scheibe", "tor", "pfosten"))
        for i in range(3, 24):
            found = detect(tag[i])
            check_disc(f"tagtest {i:02d}", found, TAG_DISCS[i])
            if i in TAG_RED_POSTS:
                check_post(f"tagtest {i:02d}", found, "rot", *TAG_RED_POSTS[i])
            if i in TAG_GATES:
                check_gate(f"tagtest {i:02d}", found, TAG_GATES[i])
            elif i not in (4, 18, 22):      # 4, 18, 22: Tor im Bild, Erkennung grenzwertig -> beides erlaubt
                check_nothing(f"tagtest {i:02d}", found, ("tor",))
    else:
        print(f"--      tagtest_224046_*: {len(tag)} statt 24 Bilder, Block uebersprungen")

    if gol:
        def g(name):
            return CAPTURES / (name + ".jpg")
        for name, want in G_DISCS.items():
            check_disc(name, detect(g(name)) or [], want)
        for name, top in G_DISCS_CUT.items():
            check_disc_cut(name, detect(g(name)) or [], top)
        for name, farbe, x, y_top, y_bottom in G_POSTS:
            check_post(name, detect(g(name)) or [], farbe, x, y_top, y_bottom)
        for name, want in G_GATES.items():
            check_gate(name, detect(g(name)) or [], want)
        for name in G_NOTHING:
            check_nothing(name, detect(g(name)) or [])
    else:
        print("--      golfball_*: keine Bilder, Block uebersprungen")

    balls = sorted(glob.glob(str(CAPTURES / "ball_*.jpg")))
    if balls:
        check_set("ball_* (Rack)", balls)
    tags = sorted(glob.glob(str(CAPTURES / "tags_*.jpg")))
    if tags:
        check_set("tags_* (Display)", tags)

    falsch = sorted(glob.glob(str(FALSCH_DIR / "falsch_*.jpg")))
    if falsch:
        # in der Uebersicht falsch_231506_* liegen Scheibe und Tor klein in der Ferne: dort ist beides erlaubt
        check_set("falsch_* (Kabel, Blasen, Rack, ROV)", [p for p in falsch if "_231506_" not in p])
    else:
        print(f"--      falsch_*: Ordner {FALSCH_DIR} fehlt, Block uebersprungen")

    if times:
        print(f"--      Laufzeit detect(): Mittel {1000 * sum(times) / len(times):.2f} ms ueber {len(times)} Bilder")
    if failures:
        print(f"{failures} FEHLER")
        return 1
    print("ALLE OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
