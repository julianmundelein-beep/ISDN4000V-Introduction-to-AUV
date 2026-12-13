"""Zielscheibe, Torpfosten und Tore im Becken: Farbe + Form, ohne Training.

Kamera nach vorn, 640x480 BGR (die Pixel-Schwellen gelten fuer diese Groesse).
Unter Wasser ist alles blaugruen verfaerbt und in der Ferne blass, deshalb
zwei Arten von Farbe:
  - nah: feste HSV-Grenzen (Pfostenstreifen, Bodenstange, nahe Scheibe)
  - fern: Cr/Cb/Y relativ zum weichgezeichneten Umfeld (blasse Scheibe: dort
    ist der Farbton unbrauchbar, sie ist nur roeter und dunkler als der Boden)
Abgestimmt auf die Beckenaufnahmen in captures/ (tagtest_*, golfball_*, ball_*).

Ausgabe von PoolFinder.detect(img): Liste von dicts, alle mit dx/dy (Lage der
Mitte relativ zur Bildmitte, -1..+1, rechts und unten positiv):
  {"kind": "scheibe", "cx", "cy", "w", "h", "conf"}            + "cut": True, wenn angeschnitten
      (dann sind Mitte und Groesse aus dem sichtbaren Bogen geschaetzt und koennen ausserhalb des Bilds liegen)
  {"kind": "pfosten", "farbe": "rot"|"gruen", "x", "y_top", "y_bottom", "h", "conf"}  + "cut"
  {"kind": "tor", "cx", "cy", "w", "h", "rot_links", "farbe": "lila"|"orange"|"gelb"|None, "conf"}
"""
import cv2
import numpy as np

# --- Farben -----------------------------------------------------------------
BG_SCALE = 4               # Umfeld wird auf 1/4 Groesse berechnet
BG_KERNEL = 41             # Mittelwertfenster dort (= 164 px im Bild)
RED_H_LOW = 7              # Rot: H <= 7 oder H >= 160
RED_H_HIGH = 160
RED_S_MIN = 110            # sattes Rot (nah): S und V mindestens
RED_V_MIN = 60
POST_RED_S_MIN = 75        # rote Pfostenstreifen: etwas blasser erlaubt als bei der nahen Scheibe
RED_DCR_MIN = 7            # blasses Rot (fern): Cr mindestens so weit ueber dem Umfeld ...
RED_DCB_MAX = 4            # ... Cb hoechstens so weit darueber (sonst lila/blau) ...
RED_DY_MIN = 6             # ... und dunkler als das Umfeld (Luftblasen und Lichtreflexe sind heller)
PALE_S_MAX = 85            # hell und blass (Greifer, heller Boden) zaehlt nie als Rot
PALE_V_MIN = 165
YEL_H = (18, 45)           # Gelb nah: H-Bereich, S und V mindestens
YEL_S_MIN = 45
YEL_V_MIN = 60
YEL_DCB_MIN = 7            # Gelb fern: Cb mindestens so weit unter dem Umfeld
GREEN_H = (62, 88)         # gruene Pfostenstreifen (Wasser liegt bei H 88-98)
GREEN_S_MIN = 118
GREEN_V_MIN = 60
BAR_COLORS = {             # Bodenstange zwischen den Pfosten: H von, H bis, S min, V min
    "orange": (8, 19, 90, 120),
    "gelb": (22, 36, 90, 110),      # nicht an Fotos geprueft (kein gelbes Tor in den Aufnahmen)
    "lila": (118, 152, 50, 60),
}

# --- Scheibe ----------------------------------------------------------------
DISC_MIN_W = 36            # Pixel; schmaler = zu weit weg
DISC_MIN_AREA = 250        # rote Flaeche in Pixeln
DISC_ASPECT = (1.2, 6.0)   # Breite/Hoehe der Ellipse (schraeg von vorn gesehen)
DISC_FLAT_MIN = 180        # Breite^2/Hoehe mindestens: von weitem ist die Scheibe flach (Kamera < ~1 m ueber Boden)
DISC_FIT_MED = 0.09        # Aussenrand weicht hoechstens so weit von der Ellipse ab (Anteil vom Radius): Median ...
DISC_FIT_P90 = 0.30        # ... und 90-%-Wert (eine Beule am Rand ist erlaubt)
DISC_RED_FILL = (0.30, 0.92)   # Anteil Rot an der Flaeche innerhalb des Aussenrands (Ring: ~0.6)
DISC_INNER_MIN = 0.06      # Loch im Ring: Mindestanteil an der Flaeche
DISC_YELLOW_MIN = 0.20     # davon mindestens so viel gelb
DISC_CENTER_TOL = 0.16     # Loch liegt mittig: Abweichung in x als Anteil der Breite
DISC_SIDE_MIN = 0.05       # roter Rand links und rechts vom Loch: Mindestanteil der Breite
DISC_ENCL_TOP_MIN = 0.45   # Anteil der Loch-Spalten mit Rot darueber (hinten ist der Ring duenn, darf Luecken haben) ...
DISC_ENCL_BOTTOM_MIN = 0.85    # ... und darunter
# angeschnittene Scheibe (nah, ragt ueber den Bildrand): Ellipse durch den sichtbaren Bogen
DISC_CUT_MIN_W = 120       # sichtbare Breite mindestens
DISC_NEAR_MIN_W = 250      # ganz im Bild, aber vom Greifer teils verdeckt: ab dieser Breite gilt dieselbe Pruefung
DISC_CUT_ASPECT = 1.9      # angenommenes Breite/Hoehe, wenn der Bogen die Form nicht festlegt
DISC_CUT_COLS = 7          # so viele Spalten werden von oben abgetastet: erst der rote Ring, direkt darunter Gelb
DISC_CUT_COLS_MIN = 5      # ... in mindestens so vielen muss die Folge stimmen
DISC_CUT_RED_MIN = 10      # Ringbreite in einer Spalte mindestens (Pixel)

# --- Pfosten ----------------------------------------------------------------
BAR_MIN_LEN = 61           # waagerechte Farbstrecken ab dieser Laenge sind Querstangen, keine Pfostenstreifen
SEG_MIN_H = 5              # ein Farbstreifen: Mindesthoehe ...
SEG_MIN_AREA = 14
SEG_MAX_W = 56             # ... und Hoechstbreite in Pixeln
SEG_MIN_FILL = 0.35        # Flaeche / umschliessendes Rechteck
SEG_MAX_COUNT = 60         # mehr Streifen je Farbe werden nicht verkettet (Maske voller Flecken)
POST_GAP_MAX = 10.0        # Abstand zum naechsten Farbstreifen hoechstens (in Streifenbreiten)
POST_MAX_TILT = 0.55       # seitlicher Versatz je Pixel Hoehe (~29 Grad)
POST_WIDTH_RATIO = 2.0     # Nachbarstreifen duerfen so verschieden breit sein
POST_DARK_RATIO = 0.80     # schwarz heisst: V < Anteil vom V der Farbstreifen
POST_GAP_DARK_MIN = 0.45   # zwischen zwei Farbstreifen: Anteil schwarz mindestens ...
POST_GAP_OTHER_MAX = 0.25  # ... und Anteil weder schwarz noch Farbe hoechstens
POST_MIN_SEGS = 3          # Farbstreifen je Pfosten
POST_NEAR_SEG_H = 25       # zwei Streifen genuegen nur, wenn beide mindestens so lang sind (naher Pfosten) ...
POST_NEAR_FILL = 0.70      # ... rechteckig ...
POST_NEAR_WIDTH_RATIO = 1.3    # ... und fast gleich breit
POST_MIN_H = 24
POST_MIN_SLENDER = 3.5     # Hoehe / Breite

# --- Tor --------------------------------------------------------------------
GATE_H_RATIO = 0.40        # kuerzerer / laengerer Pfosten (der gruene wird im Dunkeln oft nur zum Teil erkannt)
GATE_Y_SLACK = 0.25        # der kuerzere liegt in der Hoehe innerhalb des laengeren (+ Anteil von dessen Hoehe)
GATE_W_RANGE = (0.25, 1.9) # Pfostenabstand / Hoehe (real 1.0, schraeg gesehen kleiner)
GATE_BAR_COVER = 0.35      # Anteil der Spalten zwischen den Pfosten mit Stangenfarbe
GATE_NO_BAR_CONF = 0.7     # ohne erkannte Bodenstange zaehlt das Tor weniger


def _at_least(channel, t):
    return cv2.threshold(channel, t - 1, 255, cv2.THRESH_BINARY)[1]


def _segments(mask, v_img):
    """Farbstreifen einer Maske: (x_mitte, y_mitte, y_oben, y_unten, breite, V, fuellgrad), sortiert nach y_oben."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    img_h, img_w = mask.shape
    segs = []
    for c in contours:
        x, y, w, h = cv2.boundingRect(c)
        if h < SEG_MIN_H or w > SEG_MAX_W:
            continue
        m = cv2.moments(c)
        area = m["m00"]
        if area < SEG_MIN_AREA or area < SEG_MIN_FILL * w * h:
            continue
        at_edge = y <= 1 or y + h >= img_h - 1 or x <= 1 or x + w >= img_w - 1
        if h < 0.8 * w and not at_edge:
            continue                        # liegend: Querstange, Ring der Scheibe
        cx, cy = m["m10"] / area, m["m01"] / area
        width = area / h                    # waagerechte Breite, auch wenn die Stange schief steht
        v = float(v_img[min(img_h - 1, int(round(cy))), min(img_w - 1, int(round(cx)))])
        segs.append((cx, cy, float(y), float(y + h), width, v, area / (w * h)))
    if len(segs) > SEG_MAX_COUNT:           # nur die groessten, sonst wird das Verketten teuer
        segs.sort(key=lambda s: -s[4] * (s[3] - s[2]))
        segs = segs[:SEG_MAX_COUNT]
    segs.sort(key=lambda s: s[2])
    return segs


def _gap_ok(mask, v_img, x0, y0, x1, y1, v_ref):
    """Strecke zwischen zwei Farbstreifen: ueberwiegend schwarz, sonst hoechstens Farbe."""
    n = max(3, int(y1 - y0))
    t = np.arange(n) * (0.8 / (n - 1)) + 0.1
    xs = (x0 + (x1 - x0) * t + 0.5).astype(np.intp)
    ys = (y0 + (y1 - y0) * t + 0.5).astype(np.intp)
    if xs[0] < 0 or xs[-1] < 0 or xs[0] >= v_img.shape[1] or xs[-1] >= v_img.shape[1] or ys[-1] >= v_img.shape[0]:
        return False
    color = mask[ys, xs] > 0
    dark = (v_img[ys, xs] < POST_DARK_RATIO * v_ref) & ~color
    n_dark = int(np.count_nonzero(dark))
    n_other = n - n_dark - int(np.count_nonzero(color))
    return n_dark >= POST_GAP_DARK_MIN * n and n_other <= POST_GAP_OTHER_MAX * n


def _dark_run(v_img, x, y, dx, step, limit, max_len):
    """Laenge des dunklen Abschnitts ab (x, y) in Richtung step (+1 unten, -1 oben)."""
    img_h, img_w = v_img.shape
    n = 0
    while n < max_len:
        yy = int(round(y + step * (n + 1)))
        xx = int(round(x + dx * step * (n + 1)))
        if not (0 <= yy < img_h and 0 <= xx < img_w) or v_img[yy, xx] >= limit:
            break
        n += 1
    return n


def _fit_arc(pts):
    """Achsparallele Ellipse durch den sichtbaren Aussenrand einer angeschnittenen Scheibe -> (cx, cy, a, b)."""
    if len(pts) < 6:
        return None
    x, y = pts[:, 0], pts[:, 1]
    # x^2 + k y^2 + D x + E y + F = 0 mit k = (a/b)^2
    m = np.column_stack([y * y, x, y, np.ones(len(pts))])
    try:
        (k, d, e, f), *_ = np.linalg.lstsq(m, -x * x, rcond=None)
        if not 1.2 ** 2 <= k <= 4.0 ** 2:
            # zu wenig Bogen fuer die Form: Seitenverhaeltnis vorgeben
            k = DISC_CUT_ASPECT ** 2
            (d, e, f), *_ = np.linalg.lstsq(m[:, 1:], -(x * x + k * y * y), rcond=None)
    except np.linalg.LinAlgError:
        return None
    cx, cy = -d / 2, -e / (2 * k)
    a2 = cx * cx + k * cy * cy - f
    if a2 <= 0:
        return None
    a = float(np.sqrt(a2))
    return float(cx), float(cy), a, a / float(np.sqrt(k))


def _arc_profile(red, yellow, cx, a):
    """Zaehlt Spalten, in denen von oben erst der rote Ring und direkt darunter Gelb kommt."""
    h, w = red.shape
    n_ok = 0
    for t in np.linspace(-0.6, 0.6, DISC_CUT_COLS):
        col = int(round(cx + t * a))
        if not 2 <= col < w - 2:
            continue
        r = red[:, col - 1:col + 2].max(axis=1) > 0
        idx = np.flatnonzero(r)
        if len(idx) == 0:
            continue
        top = idx[0]
        gaps = np.flatnonzero(~r[top:])
        end = top + (gaps[0] if len(gaps) else h - top)     # Ende des roten Abschnitts
        ring = end - top
        if ring < DISC_CUT_RED_MIN or end >= h - 2:
            continue
        below = yellow[end:end + ring // 2 + 6, col - 1:col + 2].max(axis=1) > 0
        if below.sum() >= max(3, 0.12 * ring):
            n_ok += 1
    return n_ok


class PoolFinder:
    """Erkennt Scheibe, Pfosten und Tore in einem BGR-Bild."""

    def __init__(self):
        self._k3 = np.ones((3, 3), np.uint8)
        self._k5 = np.ones((5, 5), np.uint8)
        self._k_vert = np.ones((5, 1), np.uint8)
        self._k_bar = np.ones((1, BAR_MIN_LEN // 2 + 1), np.uint8)     # fuer die halbe Bildgroesse
        self.trace = False         # True: Zwischenwerte in self.debug sammeln (zum Abstimmen)
        self.debug = {}

    # -- Masken --------------------------------------------------------------
    def _masks(self, img):
        """Farbmasken fuers ganze Bild; Gelb wird spaeter nur im Ausschnitt gebraucht (self._yellow)."""
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        ycc = cv2.cvtColor(img, cv2.COLOR_BGR2YCrCb)
        h, w = img.shape[:2]
        small = cv2.resize(ycc, (w // BG_SCALE, h // BG_SCALE), interpolation=cv2.INTER_AREA)
        bg = cv2.resize(cv2.blur(small, (BG_KERNEL, BG_KERNEL)), (w, h), interpolation=cv2.INTER_LINEAR)
        hue, sat, val = cv2.split(hsv)                      # einzelne Kanaele: viel schneller als Ausschnitte
        y, cr, cb = cv2.split(ycc)
        bg_y, bg_cr, bg_cb = cv2.split(bg)
        d_cr = cv2.subtract(cr, bg_cr)                      # Rot ueber Umfeld (nur positiv)
        d_cb = cv2.subtract(bg_cb, cb)                      # Gelb: Cb unter Umfeld
        d_blue = cv2.subtract(cb, bg_cb)                    # Blau/Lila: Cb ueber Umfeld
        d_y = cv2.subtract(bg_y, y)                         # dunkler als Umfeld

        hue_red = cv2.bitwise_or(cv2.threshold(hue, RED_H_LOW, 255, cv2.THRESH_BINARY_INV)[1],
                                 _at_least(hue, RED_H_HIGH))
        s_high = _at_least(sat, RED_S_MIN)
        red_post = cv2.bitwise_and(cv2.bitwise_and(hue_red, _at_least(sat, POST_RED_S_MIN)),
                                   _at_least(val, RED_V_MIN))
        red_near = cv2.bitwise_and(red_post, s_high)        # satt: der Farbton entscheidet
        # blass: Farbton unbrauchbar, es zaehlt Cr ueber dem Umfeld. Nicht: hell-blass (Greifer, Reflexe),
        # satt (dort gilt der Farbton), lila/blau, mehr gelb als rot, heller als das Umfeld (Luftblasen)
        no_far = cv2.bitwise_and(cv2.threshold(sat, PALE_S_MAX, 255, cv2.THRESH_BINARY_INV)[1],
                                 _at_least(val, PALE_V_MIN))
        no_far = cv2.bitwise_or(no_far, s_high)
        no_far = cv2.bitwise_or(no_far, _at_least(d_blue, RED_DCB_MAX + 1))
        no_far = cv2.bitwise_or(no_far, cv2.compare(d_cb, d_cr, cv2.CMP_GE))
        no_far = cv2.bitwise_or(no_far, cv2.threshold(d_y, RED_DY_MIN - 1, 255, cv2.THRESH_BINARY_INV)[1])
        red_far = cv2.bitwise_and(_at_least(d_cr, RED_DCR_MIN), cv2.bitwise_not(no_far))
        red = cv2.bitwise_or(red_near, red_far)

        green = cv2.bitwise_and(cv2.bitwise_and(cv2.inRange(hue, GREEN_H[0], GREEN_H[1]),
                                                _at_least(sat, GREEN_S_MIN)), _at_least(val, GREEN_V_MIN))
        self._ch = (hue, sat, val, d_cb)
        return hsv, val, red_post, red, green

    def _yellow(self, x, y, w, h):
        """Gelb-Maske eines Ausschnitts: nah nach Farbton, fern Cb unter dem Umfeld."""
        hue, sat, val, d_cb = (c[y:y + h, x:x + w] for c in self._ch)
        near = cv2.bitwise_and(cv2.bitwise_and(cv2.inRange(hue, YEL_H[0], YEL_H[1]), _at_least(sat, YEL_S_MIN)),
                               _at_least(val, YEL_V_MIN))
        return cv2.bitwise_or(near, _at_least(d_cb, YEL_DCB_MIN))

    # -- Pfosten -------------------------------------------------------------
    def _posts(self, mask, bars, v_img, farbe):
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._k3)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._k_vert)    # Streifen senkrecht zusammenhalten
        wide = cv2.dilate(mask, self._k3)                              # fuer die Probe zwischen den Streifen
        # Querstangen herausnehmen, sonst haengt der Streifen an der Kreuzung an ihnen
        segs = _segments(cv2.subtract(mask, bars), v_img)
        if self.trace:
            self.debug["segs_" + farbe] = segs
            self.debug["mask_" + farbe] = mask
        n = len(segs)
        img_h = v_img.shape[0]
        nxt = [-1] * n
        has_prev = [False] * n
        for i in range(n):
            cx, cy, yt, yb, wi, vi = segs[i][:6]
            best = None
            for j in range(i + 1, n):
                cx2, cy2, yt2, yb2, wj, vj = segs[j][:6]
                gap = yt2 - yb
                wm = 0.5 * (wi + wj)
                if gap < 2.0:
                    continue
                if gap > POST_GAP_MAX * wi + 4:
                    break                   # sortiert nach y_oben: weiter unten wird es nur groesser
                if gap > POST_GAP_MAX * wm or max(wi, wj) > POST_WIDTH_RATIO * min(wi, wj) + 1.5:
                    continue
                slope = (cx2 - cx) / (cy2 - cy)
                if abs(slope) > POST_MAX_TILT or (best is not None and gap >= best[0]):
                    continue
                if _gap_ok(wide, v_img, cx + slope * (yb - cy), yb, cx + slope * (yt2 - cy), yt2, min(vi, vj)):
                    best = (gap, j)
            if best is not None and not has_prev[best[1]]:
                nxt[i] = best[1]
                has_prev[best[1]] = True

        posts = []
        for i in range(n):
            if has_prev[i] or nxt[i] < 0:
                continue
            chain = [i]
            while nxt[chain[-1]] >= 0:
                chain.append(nxt[chain[-1]])
            lens = sorted(segs[k][3] - segs[k][2] for k in chain)
            if len(chain) < POST_MIN_SEGS:
                # nur zwei Streifen (naher, angeschnittener Pfosten): beide lang, rechteckig, gleich breit
                wa, wb = segs[chain[0]][4], segs[chain[1]][4]
                if (lens[0] < POST_NEAR_SEG_H or min(segs[k][6] for k in chain) < POST_NEAR_FILL
                        or max(wa, wb) > POST_NEAR_WIDTH_RATIO * min(wa, wb)):
                    continue
            first, last = segs[chain[0]], segs[chain[-1]]
            y_top, y_bot = first[2], last[3]
            if y_bot - y_top < POST_MIN_H:
                continue
            dx = (last[0] - first[0]) / (last[1] - first[1])       # Neigung der Achse
            if abs(dx) > POST_MAX_TILT:
                continue
            x_top = first[0] + dx * (y_top - first[1])
            x_bot = first[0] + dx * (y_bot - first[1])
            width = sorted(segs[k][4] for k in chain)[len(chain) // 2]
            seg_len = lens[len(chain) // 2]
            # schwarzer Abschnitt am Ende gehoert noch zur Stange
            limit = POST_DARK_RATIO * sorted(segs[k][5] for k in chain)[len(chain) // 2]
            max_len = int(1.7 * seg_len) + 2
            for step in (1, -1):
                x0, y0 = (x_bot, y_bot) if step > 0 else (x_top, y_top)
                run = _dark_run(v_img, x0, y0, dx, step, limit, max_len)
                hit_edge = (y0 + step * (run + 1) >= img_h - 1) or (y0 + step * (run + 1) <= 0)
                if (0.4 * seg_len <= run < max_len) or (hit_edge and run >= 2):
                    if step > 0:
                        y_bot += run
                        x_bot += dx * run
                    else:
                        y_top -= run
                        x_top -= dx * run
            height = y_bot - y_top
            if height < POST_MIN_SLENDER * width:
                continue
            conf = {2: 0.5, 3: 0.7}.get(len(chain), 0.85)
            gaps = [segs[b][2] - segs[a][3] for a, b in zip(chain, chain[1:])]
            if len(gaps) >= 2 and max(gaps) <= 1.6 * min(gaps):
                conf += 0.1                 # gleichmaessige Streifen
            post = {"kind": "pfosten", "farbe": farbe,
                    "x": round(0.5 * (x_top + x_bot), 1), "y_top": round(y_top, 1),
                    "y_bottom": round(y_bot, 1), "h": round(height, 1), "conf": round(conf, 2),
                    "_w": width, "_xt": x_top, "_xb": x_bot}
            if y_top <= 2 or y_bot >= img_h - 3:
                post["cut"] = True
            posts.append(post)
        return posts

    # -- Tore ----------------------------------------------------------------
    @staticmethod
    def _bar_color(hsv, left, right):
        """Farbe der Bodenstange zwischen zwei Pfosten oder None."""
        img_h, img_w = hsv.shape[:2]
        h = 0.5 * (left["h"] + right["h"])
        x0 = int(left["_xb"] + 0.12 * (right["_xb"] - left["_xb"]))
        x1 = int(left["_xb"] + 0.88 * (right["_xb"] - left["_xb"]))
        y0 = int(min(left["y_bottom"], right["y_bottom"]) - 0.06 * h)
        y1 = int(max(left["y_bottom"], right["y_bottom"]) + 0.22 * h)
        x0, x1, y0, y1 = max(0, x0), min(img_w, x1), max(0, y0), min(img_h, y1)
        if x1 - x0 < 8 or y1 - y0 < 3:
            return None
        roi = hsv[y0:y1, x0:x1]
        best, best_cover = None, GATE_BAR_COVER
        for name, (h_lo, h_hi, s_min, v_min) in BAR_COLORS.items():
            m = cv2.inRange(roi, (h_lo, s_min, v_min), (h_hi, 255, 255))
            cover = float(np.count_nonzero(m.max(axis=0))) / (x1 - x0)
            if cover > best_cover:
                best, best_cover = name, cover
        return best

    def _gates(self, posts, hsv):
        gates = []
        reds = [p for p in posts if p["farbe"] == "rot"]
        greens = [p for p in posts if p["farbe"] == "gruen"]
        for r in reds:
            for g in greens:
                short, tall = (r, g) if r["h"] <= g["h"] else (g, r)
                if short["h"] < GATE_H_RATIO * tall["h"]:
                    continue
                # ein nur teilweise erkannter Pfosten ist kuerzer: die Hoehe kommt dann vom laengeren
                h = tall["h"] if short["h"] < 0.8 * tall["h"] else 0.5 * (r["h"] + g["h"])
                w = abs(r["x"] - g["x"])
                if not GATE_W_RANGE[0] * h <= w <= GATE_W_RANGE[1] * h:
                    continue
                slack = GATE_Y_SLACK * tall["h"]
                if short["y_top"] < tall["y_top"] - slack or short["y_bottom"] > tall["y_bottom"] + slack:
                    continue                # steht nicht auf gleicher Hoehe
                left, right = (r, g) if r["x"] < g["x"] else (g, r)
                farbe = self._bar_color(hsv, left, right)
                conf = min(r["conf"], g["conf"]) * (1.0 if farbe else GATE_NO_BAR_CONF)
                if r.get("cut") or g.get("cut"):
                    conf *= 0.9
                gates.append({"kind": "tor",
                              "cx": round(0.5 * (r["x"] + g["x"]), 1),
                              "cy": round(0.5 * (tall["y_top"] + tall["y_bottom"]), 1),
                              "w": round(w, 1), "h": round(h, 1),
                              "rot_links": bool(r["x"] < g["x"]),
                              "farbe": farbe, "conf": round(conf, 2)})
        return gates

    # -- Scheibe -------------------------------------------------------------
    def _disc(self, red, posts):
        img_h, img_w = red.shape
        red = cv2.morphologyEx(red, cv2.MORPH_CLOSE, self._k5)
        for p in posts:
            # Pfosten vor der Scheibe: herausnehmen und den Ring waagerecht darueber schliessen
            band = int(p["_w"]) + 6
            cv2.line(red, (int(p["_xt"]), int(p["y_top"])), (int(p["_xb"]), int(p["y_bottom"])), 0, band)
            x0 = max(0, int(min(p["_xt"], p["_xb"])) - 2 * band)
            x1 = min(img_w, int(max(p["_xt"], p["_xb"])) + 2 * band)
            y0, y1 = max(0, int(p["y_top"]) - 8), min(img_h, int(p["y_bottom"]) + 8)
            roi = red[y0:y1, x0:x1]
            roi[:] = cv2.morphologyEx(roi, cv2.MORPH_CLOSE, np.ones((1, band + 4), np.uint8))
        red = cv2.morphologyEx(red, cv2.MORPH_OPEN, self._k3)
        if self.trace:
            self.debug["disc_red"] = red
        contours, _ = cv2.findContours(red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for c in contours:
            x, y, w, h = cv2.boundingRect(c)
            if w < DISC_MIN_W or h < 8 or cv2.contourArea(c) < DISC_MIN_AREA:
                continue
            cut = x <= 1 or y <= 1 or x + w >= img_w - 1 or y + h >= img_h - 1
            hull = cv2.convexHull(c).reshape(-1, 2)
            pts = hull.astype(np.float64)
            if cut:
                if w < DISC_CUT_MIN_W or y + h < img_h - 1 and x > 1 and x + w < img_w - 1:
                    continue                # nur oben angeschnitten: liegt nicht am Boden
                keep = (pts[:, 0] > 2) & (pts[:, 1] > 2) & (pts[:, 0] < img_w - 3) & (pts[:, 1] < img_h - 3)
                pts = pts[keep]
                fit = _fit_arc(pts)
                if fit is None:
                    continue
                cx, cy, a, b = fit
            else:
                cx, cy, a, b = x + 0.5 * w, y + 0.5 * h, 0.5 * w, 0.5 * h
            if not DISC_ASPECT[0] <= a / b <= DISC_ASPECT[1] or 2 * a * a / b < DISC_FLAT_MIN:
                continue
            err = np.sort(np.abs(np.sqrt(((pts[:, 0] - cx) / a) ** 2 + ((pts[:, 1] - cy) / b) ** 2) - 1))
            fit_med, fit_p90 = float(err[len(err) // 2]), float(err[int(0.9 * (len(err) - 1))])
            if not self.trace and (fit_med > DISC_FIT_MED or fit_p90 > DISC_FIT_P90):
                continue                    # Aussenrand ist keine Ellipse
            red_roi = red[y:y + h, x:x + w]
            yellow = self._yellow(x, y, w, h)
            if cut:
                n_ok = _arc_profile(red_roi, yellow, cx - x, a)
                info = f"spalten {n_ok}"
                ok = n_ok >= DISC_CUT_COLS_MIN
                conf = 0.5 + 0.35 * n_ok / DISC_CUT_COLS
            else:
                # Ring: innerhalb des Aussenrands liegt ein nicht rotes Loch, mittig und teils gelb.
                # Ueber die konvexe Huelle, damit ein hinten duenner, unterbrochener Ring auch zaehlt.
                in_hull = np.zeros((h, w), np.uint8)
                cv2.fillConvexPoly(in_hull, hull - (x, y), 255)
                n_hull = cv2.countNonZero(in_hull)
                hole = cv2.bitwise_and(in_hull, cv2.bitwise_not(red_roi))
                hole = cv2.morphologyEx(hole, cv2.MORPH_OPEN, self._k3)    # Schlitze am Rand weg
                n_lab, lab, stats, _ = cv2.connectedComponentsWithStats(hole, 4)
                f_red = cv2.countNonZero(cv2.bitwise_and(in_hull, red_roi)) / n_hull
                n_hole, f_yellow, off, margin, encl_top, encl_bottom = 0, 0.0, 1.0, 0.0, 0.0, 0.0
                if n_lab > 1:
                    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))    # groesstes Stueck = das Loch
                    n_hole = int(stats[k, cv2.CC_STAT_AREA])
                    hx, hw = int(stats[k, cv2.CC_STAT_LEFT]), int(stats[k, cv2.CC_STAT_WIDTH])
                    hole = np.where(lab == k, np.uint8(255), np.uint8(0))
                    f_yellow = cv2.countNonZero(cv2.bitwise_and(hole, yellow)) / n_hole
                    off = abs(hx + 0.5 * hw - 0.5 * w) / w
                    margin = min(hx, w - hx - hw) / w
                    # Rot ueber und unter dem Loch, spaltenweise
                    hb, rb = hole[:, hx:hx + hw] > 0, red_roi[:, hx:hx + hw] > 0
                    has = hb.any(axis=0) & rb.any(axis=0)
                    top = has & (rb.argmax(axis=0) < hb.argmax(axis=0))
                    bottom = has & (rb[::-1].argmax(axis=0) < hb[::-1].argmax(axis=0))
                    n_cols = max(1, int(hb.any(axis=0).sum()))
                    encl_top, encl_bottom = top.sum() / n_cols, bottom.sum() / n_cols
                info = (f"rot {f_red:.2f} loch {n_hole / n_hull:.2f} gelb {f_yellow:.2f} versatz {off:.2f} "
                        f"rand {margin:.2f} oben {encl_top:.2f} unten {encl_bottom:.2f}")
                ok = (DISC_RED_FILL[0] <= f_red <= DISC_RED_FILL[1] and n_hole >= DISC_INNER_MIN * n_hull
                      and f_yellow >= DISC_YELLOW_MIN and off <= DISC_CENTER_TOL and margin >= DISC_SIDE_MIN
                      and encl_top >= DISC_ENCL_TOP_MIN and encl_bottom >= DISC_ENCL_BOTTOM_MIN)
                conf = 0.45 + 0.8 * min(f_yellow, 0.5) + 0.15 * (1 - min(1.0, fit_med / DISC_FIT_MED))
                if not ok and w >= DISC_NEAR_MIN_W:
                    # nah und vom Greifer teils verdeckt: wie bei der angeschnittenen Scheibe pruefen
                    n_ok = _arc_profile(red_roi, yellow, cx - x, a)
                    info += f" spalten {n_ok}"
                    ok = n_ok >= DISC_CUT_COLS_MIN
                    conf = 0.5 + 0.35 * n_ok / DISC_CUT_COLS
            if self.trace:
                self.debug.setdefault("disc_cand", []).append(
                    f"bbox {(x, y, w, h)} cut {cut} ell ({cx:.0f},{cy:.0f},{a:.0f},{b:.0f}) "
                    f"fit {fit_med:.3f}/{fit_p90:.3f} {info}")
            if not ok or fit_med > DISC_FIT_MED or fit_p90 > DISC_FIT_P90:
                continue
            if best is None or conf * w > best[0]:
                d = {"kind": "scheibe", "cx": round(cx, 1), "cy": round(cy, 1),
                     "w": round(2 * a, 1), "h": round(2 * b, 1), "conf": round(min(1.0, conf), 2)}
                if cut:
                    d["cut"] = True
                best = (conf * w, d)
        return [best[1]] if best else []

    # -- alles ---------------------------------------------------------------
    def detect(self, img):
        """Liefert Liste von dicts (kind = scheibe | pfosten | tor), siehe Kopf der Datei."""
        img_h, img_w = img.shape[:2]
        self.debug = {}
        hsv, v_img, red_post, red, green = self._masks(img)
        # Querstangen beider Farben in einem Durchgang, auf halber Groesse (das lange Element ist sonst teuer)
        half = cv2.resize(cv2.bitwise_or(red_post, green), (img_w // 2, img_h // 2), interpolation=cv2.INTER_NEAREST)
        bars = cv2.resize(cv2.morphologyEx(half, cv2.MORPH_OPEN, self._k_bar), (img_w, img_h),
                          interpolation=cv2.INTER_NEAREST)
        posts = self._posts(red_post, bars, v_img, "rot") + self._posts(green, bars, v_img, "gruen")
        found = self._disc(red, posts) + posts + self._gates(posts, hsv)
        for d in found:
            if d["kind"] == "pfosten":
                mx, my = d["x"], 0.5 * (d["y_top"] + d["y_bottom"])
            else:
                mx, my = d["cx"], d["cy"]
            # begrenzt auf -1..+1: die Mitte einer angeschnittenen Scheibe kann ausserhalb des Bilds liegen
            d["dx"] = round(min(1.0, max(-1.0, (mx - img_w / 2) / (img_w / 2))), 3)
            d["dy"] = round(min(1.0, max(-1.0, (my - img_h / 2) / (img_h / 2))), 3)
            for key in [k for k in d if k.startswith("_")]:
                del d[key]
        return found
