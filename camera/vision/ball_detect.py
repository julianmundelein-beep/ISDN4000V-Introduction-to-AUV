"""Gelber Golfball unter Wasser: Farbe (HSV) + Kreisform, ohne Training.

Grenzen aus zwei Bildsaetzen: Oktober (Ball auf dem Boden, gruenliches Gelb,
H 32-60) und 10.12. am Rack (sattes Gelb, H 21-30, Ball haengt unter einer
weissen Klammer, die oben ein Stueck verdeckt).
"""
import cv2
import numpy as np

HSV_LOW = (18, 70, 80)     # H ab 18: am Rack liegt der Ball bei H 21-30 (alte Grenze 25 schnitt ihn halb ab)
HSV_HIGH = (70, 255, 255)
MIN_AREA = 30              # Pixel; kleiner = zu weit weg/unsicher
BITE_MIN_AREA = 400        # Regel fuer den Ball mit Klammer erst ab dieser Groesse
DULL_HUE = 24              # darunter und matt (S < DULL_SAT) = Rohroeffnung am Rack, kein Ball
DULL_SAT = 130
EDGE_MIN_AREA = 1500       # angeschnittener Ball (Bildrand) nur aus der Naehe: im Greifer hat er r ~ 80 px
EDGE_MIN_SAT = 150         # ... und nur satt gelb (Ball S > 235; die hellen Greiferbacken am Bildrand S < 100)


def _fit_circle(points):
    """Ausgleichskreis (Kasa) durch Punkte -> (x, y, r) oder None."""
    a = np.column_stack([2 * points[:, 0], 2 * points[:, 1], np.ones(len(points))])
    b = (points ** 2).sum(axis=1)
    try:
        (cx, cy, c), *_ = np.linalg.lstsq(a, b, rcond=None)
    except np.linalg.LinAlgError:
        return None
    r2 = c + cx * cx + cy * cy
    return (float(cx), float(cy), float(np.sqrt(r2))) if r2 > 0 else None


def _edge_ball(contour, area, shape):
    """Ball, den der Bildrand anschneidet (z. B. im Greifer am unteren Rand).

    Die Ecken der konvexen Huelle liegen auf dem Kreis, soweit sie nicht am
    Bildrand liegen (auch dort, wo Klammer oder Greiferbacken ein Stueck
    verdecken). Durch sie wird ein Kreis gelegt; er muss gut passen, einen
    grossen Bogen abdecken und im Bild weitgehend gelb gefuellt sein.
    """
    h, w = shape
    hull = cv2.convexHull(contour).reshape(-1, 2).astype(np.float64)
    inner = hull[(hull[:, 0] > 2) & (hull[:, 1] > 2) & (hull[:, 0] < w - 3) & (hull[:, 1] < h - 3)]
    fit = None
    for _ in range(2):                      # zweiter Durchgang ohne Ausreisser
        if len(inner) < 8:
            return None
        fit = _fit_circle(inner)
        if fit is None:
            return None
        resid = np.abs(np.hypot(inner[:, 0] - fit[0], inner[:, 1] - fit[1]) - fit[2])
        inner = inner[resid <= max(2.0, 0.06 * fit[2])]
    x, y, r = fit
    if len(inner) < 8 or not 15 <= r <= 0.6 * w or not (-r < x < w + r and -r < y < h + r):
        return None
    resid = np.abs(np.hypot(inner[:, 0] - x, inner[:, 1] - y) - r)
    ang = np.sort(np.arctan2(inner[:, 1] - y, inner[:, 0] - x))
    gaps = np.diff(np.concatenate([ang, [ang[0] + 2 * np.pi]]))
    arc = 2 * np.pi - gaps.max()            # abgedeckter Bogen
    disc = np.zeros(shape, np.uint8)
    cv2.circle(disc, (int(round(x)), int(round(y))), int(round(r)), 255, -1)
    visible = float(np.count_nonzero(disc))
    if resid.mean() > 0.03 * r or arc < np.radians(140) or visible < 1 or not 0.65 <= area / visible <= 1.15:
        return None
    return x, y, r


def detect_balls(img):
    """Liefert Liste von (x, y, r, score) fuer runde gelbe Objekte."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_LOW, HSV_HIGH)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    found = []
    for c in contours:
        area = cv2.contourArea(c)
        if area < MIN_AREA:
            continue
        perim = cv2.arcLength(c, True)
        circ = 4 * np.pi * area / (perim * perim)
        (x, y), r = cv2.minEnclosingCircle(c)
        fill = area / (np.pi * r * r)
        bx, by, w, h = cv2.boundingRect(c)
        img_h, img_w = mask.shape
        cut = bx <= 1 or by <= 1 or bx + w >= img_w - 1 or by + h >= img_h - 1
        edge = _edge_ball(c, area, mask.shape) if cut and area >= EDGE_MIN_AREA else None
        if edge is None and not 0.6 < w / h < 1.6:
            continue
        inside = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(inside, [c], -1, 255, -1)
        pixels = hsv[inside > 0]
        v_std = float(pixels[:, 2].std())
        # Kugel: rund und voll. Torstreifen: Fuellgrad ~0.6, gleichmaessig hell.
        round_ball = circ >= 0.80 and fill >= 0.78
        shaded_ball = circ >= 0.68 and fill >= 0.68 and v_std >= 13  # z. B. halb im Greifer
        score = min(circ, fill)
        bitten_ball = False
        if not (round_ball or shaded_ball) and area >= BITE_MIN_AREA:
            # Ball am Rack: die Klammer schneidet oben ein Stueck heraus. Die konvexe
            # Huelle schliesst den Biss; sie muss rund und die Flaeche fast voll sein.
            hull = cv2.convexHull(c)
            hull_area = cv2.contourArea(hull)
            hull_perim = cv2.arcLength(hull, True)
            hull_circ = 4 * np.pi * hull_area / (hull_perim * hull_perim)
            hull_fill = hull_area / (np.pi * r * r)
            bitten_ball = hull_circ >= 0.85 and hull_fill >= 0.72 and area >= 0.80 * hull_area
            score = min(hull_circ, hull_fill)
        if edge is not None:
            if np.median(pixels[:, 1]) < EDGE_MIN_SAT:
                continue                   # blass: Greiferbacken, kein Ball
            x, y, r = edge                 # Mitte und Radius des ganzen Balls, nicht nur des sichtbaren Teils
            score = 0.7
        elif not (round_ball or shaded_ball or bitten_ball):
            continue
        if np.median(pixels[:, 0]) < DULL_HUE and np.median(pixels[:, 1]) < DULL_SAT:
            continue   # braeunlich und matt: offenes Rohrende, kein Ball
        found.append((int(round(x)), int(round(y)), int(round(r)), round(float(score), 2)))
    return sorted(found, key=lambda b: -b[2])
