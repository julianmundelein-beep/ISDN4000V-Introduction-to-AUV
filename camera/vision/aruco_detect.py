"""ArUco-Tags finden (Final Demo, Task 1), ohne Training.

Laut finalem Project Plan zeigt das Display DICT_4X4_50. Wird ein konkretes
Woerterbuch genannt (z. B. "4X4_50"), wird genau dieses benutzt: IDs ausserhalb
(>= 50) sind dann unmoeglich und ein einzelnes falsch gelesenes Bit wird
korrigiert (das kleine Woerterbuch hat dafuer genug Abstand zwischen den Tags).

Im Modus "auto" werden alle gaengigen Familien probiert; sobald eine Familie
mehrfach hintereinander denselben Tag liefert, wird nur noch diese benutzt
(schneller, weniger Fehlalarme).

Robustheit unter Wasser:
- mehrere Schwellwert-Fenster, Subpixel-Ecken, tolerantere Eckenform
- zweiter Versuch mit lokalem Kontrastausgleich (CLAHE)
- dritter Versuch: Ausschnitt um die letzte Tag-Position, 2x vergroessert
- vierter Versuch ("Display-Pass"): Fuellt der Tag das Display in der Hoehe ganz
  aus, grenzt sein schwarzer Rand ans dunkle Gehaeuse und OpenCV findet kein
  Viereck. Dann wird das Display ueber seine weissen Flaechen gesucht und alles
  ausserhalb weiss gefuellt - der fehlende weisse Rand wird so ergaenzt.

- "Streifen-Pass" (seit 10.12., aus den Pool-Aufnahmen): Das echte Display zeigt
  links und rechts vom Tag je einen weissen Streifen in voller Hoehe, oben und
  unten grenzt der Tag ans Gehaeuse. Die Flaeche zwischen den Streifen ist der
  Tag: entzerren, 6x6 Felder mitteln, die 16 Bits muessen ohne Fehler zu einem
  Tag des Woerterbuchs passen. Laeuft zuerst; liest er, zaehlt nur sein Ergebnis.
  Sieht er Streifen, aber keinen Tag, werden Treffer der anderen Versuche
  verworfen, die deutlich kleiner als die Streifenhoehe sind (das waren in den
  Aufnahmen Fehllesungen an den weissen Feldern im Tag).

Rechenzeit: Solange kein Tag in Sicht ist, wird sparsam gesucht (zwei Familien
pro Bild im Wechsel, aufwendige Versuche nur jedes 6. Bild).
"""
import cv2
import numpy as np

# Je Familie die groesste Variante: Die kleineren (z. B. 4X4_50) sind in
# OpenCV Teilmengen davon (geprueft), die IDs bleiben gleich.
FAMILIES = {
    "4X4": cv2.aruco.DICT_4X4_1000,
    "5X5": cv2.aruco.DICT_5X5_1000,
    "6X6": cv2.aruco.DICT_6X6_1000,
    "7X7": cv2.aruco.DICT_7X7_1000,
    "ORIGINAL": cv2.aruco.DICT_ARUCO_ORIGINAL,
    "APRILTAG_36h11": cv2.aruco.DICT_APRILTAG_36h11,
}


# Kleinste Kantenlaenge eines Tags in Pixel. Im Becken liest OpenCV in Fliesen, Toren und Stangen
# gelegentlich winzige "Tags" (Tag-Test 10.12.: ID 37 und 17 mit 12 px). Ein Tag auf dem Display ist
# in Lesedistanz ueber 100 px gross; unter 24 px (4 px je Feld) ist eine Lesung ohnehin nicht belastbar.
MIN_SIDE_PX = 24
# Die Diagonalen eines Rechtecks sind auch schraeg gesehen fast gleich lang. Die Zielscheibe am
# Beckenboden wurde als Raute "gelesen" (ID 37, Diagonalen 82 und 26 px).
MAX_DIAG_RATIO = 1.8


def _family_of(name: str) -> str:
    """Kurzformen wie "4X4_50" oder "DICT_6X6_250" auf die Familie abbilden."""
    name = name.upper().replace("DICT_", "").replace("ARUCO_", "")
    for family in FAMILIES:
        if name.startswith(family.upper()):
            return family
    raise ValueError(f"Unbekanntes ArUco-Woerterbuch: {name}")


def _resolve(name: str):
    """Woerterbuchname -> (Familie, OpenCV-Woerterbuch, exakt?).

    "4X4_50" oder "DICT_4X4_50" liefert genau dieses Woerterbuch, eine reine
    Familie wie "4X4" die groesste Variante.
    """
    family = _family_of(name)
    key = "DICT_" + name.upper().replace("DICT_", "")
    exact = getattr(cv2.aruco, key, None)
    if isinstance(exact, int) and key != "DICT_" + family.upper():
        return family, cv2.aruco.getPredefinedDictionary(exact), True
    return family, cv2.aruco.getPredefinedDictionary(FAMILIES[family]), False


def _params(fine: bool = False, exact: bool = False) -> "cv2.aruco.DetectorParameters":
    """fine=True: viele Schwellwert-Fenster, fuer kleine Ausschnitte (langsam, aber gruendlich).

    Ob ein unscharfer Tag als Viereck gefunden wird, haengt stark von der
    Fenstergroesse ab (im Test fand 5/25/45 einen Tag nicht, den 3/13/23 fand).
    Auf kleinen Ausschnitten kosten viele Fenster kaum Zeit.
    """
    p = cv2.aruco.DetectorParameters()
    if fine:
        p.adaptiveThreshWinSizeMin = 3
        p.adaptiveThreshWinSizeMax = 53
        p.adaptiveThreshWinSizeStep = 10  # 6 Fenster: 3, 13, ... 53
    else:
        p.adaptiveThreshWinSizeMin = 5
        p.adaptiveThreshWinSizeMax = 45
        p.adaptiveThreshWinSizeStep = 20  # 3 Fenster: 5, 25, 45
    p.minMarkerPerimeterRate = 0.05       # Tag-Kante ab ca. 8 px bei 640 px Breite
    p.polygonalApproxAccuracyRate = 0.05  # unscharfe Ecken tolerieren
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.perspectiveRemovePixelPerCell = 8
    p.perspectiveRemoveIgnoredMarginPerCell = 0.2  # Zellraender ignorieren (Unschaerfe)
    # OpenCV korrigiert int(maxCorrectionBits * Rate) Bits. Beim exakten kleinen
    # Woerterbuch (4X4_50: 1 Bit) wird mit 1.0 genau ein Bit korrigiert; bei den
    # grossen Familien-Woerterbuechern bleibt es bei der vorsichtigen Einstellung.
    p.errorCorrectionRate = 1.0 if exact else 0.6
    return p


class ArucoFinder:
    def __init__(self, dictionary: str = "auto", lock_after: int = 4) -> None:
        if dictionary == "auto":
            families = list(FAMILIES)
            dicts = {f: cv2.aruco.getPredefinedDictionary(FAMILIES[f]) for f in families}
            exact = False
        else:
            family, dict_obj, exact = _resolve(dictionary)
            families, dicts = [family], {family: dict_obj}
        self.exact = exact
        self.n_ids = {f: int(d.bytesList.shape[0]) for f, d in dicts.items()}
        self.detectors = {f: cv2.aruco.ArucoDetector(dicts[f], _params(exact=exact)) for f in families}
        self.detectors_fine = {f: cv2.aruco.ArucoDetector(dicts[f], _params(fine=True, exact=exact))
                               for f in families}
        self.locked = families[0] if len(families) == 1 else None
        self.lock_after = lock_after
        self._streak = {}       # Familie -> (id, aufeinanderfolgende Treffer)
        self._last_quad = None  # letzte Tag-Ecken (Ausschnitt-Suche, Weiss-Erkennung)
        self._last_seen = 0
        self._frame = 0
        self._rr = 0            # Reihum-Zaehler fuer die Familien
        self._rr_heavy = 0      # eigener Zaehler fuer die aufwendigen Versuche
        self.idle_every = 6     # aufwendige Versuche ohne Tag in Sicht nur jedes n-te Bild
        self._last_pass = None  # welcher Zusatzversuch zuletzt Erfolg hatte (wird zuerst probiert)
        self.clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
        # Streifen-Pass nur mit genau einem, exakt benannten Woerterbuch (z. B. 4X4_50)
        self._codes = None
        self._strip_h = 0.0     # Hoehe des groessten weissen Streifens im aktuellen Bild
        if exact and len(families) == 1:
            d = dicts[families[0]]
            m = int(d.markerSize)
            self._code_cells = m + 2
            self._codes = np.array([
                (cv2.aruco.generateImageMarker(d, i, m + 2, borderBits=1)[1:m + 1, 1:m + 1] > 127)
                for i in range(int(d.bytesList.shape[0]))], np.uint8)

    # -- einzelne Erkennungsversuche -------------------------------------
    def _run(self, gray, families, fine: bool = False):
        found = []
        detectors = self.detectors_fine if fine else self.detectors
        for name in families:
            corners, ids, _ = detectors[name].detectMarkers(gray)
            if ids is None:
                continue
            for c, i in zip(corners, ids.ravel()):
                found.append((name, int(i), c.reshape(4, 2).astype(np.float32)))
        return found

    def _roi_pass(self, gray, families):
        """Ausschnitt um die letzte Position 2x vergroessern (kleine/ferne Tags)."""
        if self._last_quad is None or self._frame - self._last_seen > 90:
            return []
        h, w = gray.shape[:2]
        q = self._last_quad
        cx, cy = q[:, 0].mean(), q[:, 1].mean()
        half = max(40.0, 1.6 * max(np.ptp(q[:, 0]), np.ptp(q[:, 1])))
        x0, y0 = int(max(0, cx - half)), int(max(0, cy - half))
        x1, y1 = int(min(w, cx + half)), int(min(h, cy + half))
        if x1 - x0 < 16 or y1 - y0 < 16:
            return []
        roi = cv2.resize(gray[y0:y1, x0:x1], None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
        roi = self.clahe.apply(roi)
        out = []
        for name, i, c in self._run(roi, families, fine=True):
            out.append((name, i, c / 2.0 + np.array([x0, y0], np.float32)))
        return out

    # -- Streifen-Pass ---------------------------------------------------
    @staticmethod
    def _order(box):
        """4 Ecken -> oben links, oben rechts, unten rechts, unten links."""
        box = box[np.argsort(box[:, 0])]
        left, right = box[:2], box[2:]
        left = left[np.argsort(left[:, 1])]
        right = right[np.argsort(right[:, 1])]
        return np.array([left[0], right[0], right[1], left[1]], np.float32)

    def _strips(self, val, sat, v_thr):
        """Hohe weisse Rechtecke: [(Hoehe, Ecken)], groesste zuerst."""
        white = ((sat < 90) & (val >= v_thr)).astype(np.uint8) * 255
        white = cv2.morphologyEx(white, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        h, w = white.shape
        out = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < 0.002 * h * w:
                continue
            box = self._order(cv2.boxPoints(cv2.minAreaRect(c)))
            hgt = 0.5 * (np.linalg.norm(box[3] - box[0]) + np.linalg.norm(box[2] - box[1]))
            wid = 0.5 * (np.linalg.norm(box[1] - box[0]) + np.linalg.norm(box[2] - box[3]))
            if wid < 4 or hgt < 1.25 * wid or area < 0.80 * hgt * wid:
                continue
            out.append((float(hgt), box))
        return sorted(out, key=lambda s: -s[0])[:4]

    def _read_quad(self, gray, quad):
        """Flaeche zwischen den Streifen als Tag lesen -> ID oder None (nur fehlerfrei)."""
        h, w = gray.shape[:2]
        if quad[:, 0].min() < -2 or quad[:, 1].min() < -2 or quad[:, 0].max() > w + 1 or quad[:, 1].max() > h + 1:
            return None
        n, k = 16, self._code_cells
        m = cv2.getPerspectiveTransform(quad.astype(np.float32),
                                        np.array([[0, 0], [k * n, 0], [k * n, k * n], [0, k * n]], np.float32))
        flat = cv2.warpPerspective(gray, m, (k * n, k * n))
        q = n // 4                                    # nur die Feldmitte zaehlt (Raender ueberstrahlen)
        cells = np.array([[flat[r * n + q:(r + 1) * n - q, c * n + q:(c + 1) * n - q].mean()
                           for c in range(k)] for r in range(k)])
        border = np.concatenate([cells[0], cells[-1], cells[1:-1, 0], cells[1:-1, -1]])
        lo, hi = float(np.median(border)), float(cells[1:-1, 1:-1].max())
        if hi - lo < 40:
            return None                               # weisser oder dunkler Bildschirm
        mid = 0.5 * (lo + hi)
        if (border > mid).sum() > 1:
            return None                               # der schwarze Rand muss schwarz sein
        bits = (cells[1:-1, 1:-1] > mid).astype(np.uint8)
        hit = np.where((self._codes != bits).reshape(len(self._codes), -1).sum(axis=1) == 0)[0]
        return int(hit[0]) if len(hit) else None

    def _strip_pass(self, img, gray):
        """Tag ueber die weissen Streifen links und rechts lesen. Setzt self._strip_h."""
        self._strip_h = 0.0
        if self._codes is None or img.ndim != 3:
            return []
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        sat, val = hsv[:, :, 1], hsv[:, :, 2]
        name = next(iter(self.detectors))
        for v_thr in (190, 225, 245, 253):            # bei Ueberstrahlung trennt erst eine hohe Schwelle
            strips = self._strips(val, sat, v_thr)
            if not strips:
                continue
            self._strip_h = max(self._strip_h, strips[0][0])
            quads = []
            for i, (hl, bl) in enumerate(strips):     # zwei Streifen: der Tag liegt dazwischen
                for j, (hr, br) in enumerate(strips):
                    if i == j or bl[:, 0].mean() >= br[:, 0].mean() or min(hl, hr) < 0.7 * max(hl, hr):
                        continue
                    hm = 0.5 * (hl + hr)
                    gap = 0.5 * ((br[0][0] - bl[1][0]) + (br[3][0] - bl[2][0]))
                    if 0.6 * hm < gap < 1.5 * hm and abs(bl[:, 1].mean() - br[:, 1].mean()) <= 0.35 * hm:
                        quads.append(np.array([bl[1], br[0], br[3], bl[2]], np.float32))
            for _, b in strips:                       # nur ein Streifen im Bild: Quadrat mit Streifenhoehe daneben
                u = (b[1] - b[0]) + (b[2] - b[3])
                u = u / (np.linalg.norm(u) + 1e-6)
                s = 0.5 * (np.linalg.norm(b[2] - b[1]) + np.linalg.norm(b[3] - b[0]))
                quads.append(np.array([b[1], b[1] + s * u, b[2] + s * u, b[2]], np.float32))
                quads.append(np.array([b[0] - s * u, b[0], b[3], b[3] - s * u], np.float32))
            for quad in quads:
                tag_id = self._read_quad(gray, quad)
                if tag_id is not None:
                    return [(name, tag_id, quad)]
        return []

    def _display_pass(self, img, gray, families):
        """Display ueber weisse Flaechen finden, ausserhalb weiss fuellen, dort suchen.

        Die weissen Streifen links und rechts vom Tag haben die Hoehe des
        Displays. Ihre gemeinsame konvexe Huelle ist die Displayflaeche; alles
        ausserhalb wird weiss gefuellt. Die Streifen werden ueber ein waagerechtes
        Schliessen verbunden - in drei Breiten, weil der Abstand unbekannt ist.
        """
        if img.ndim != 3:
            return []
        # Ist die Position bekannt, nur dort suchen (spart auf dem Pi den Grossteil der Zeit).
        if self._last_quad is not None and self._frame - self._last_seen < 40:
            q = self._last_quad
            side = max(np.ptp(q[:, 0]), np.ptp(q[:, 1]), 24.0)
            cx, cy = q[:, 0].mean(), q[:, 1].mean()
            H, W = gray.shape[:2]
            ax0, ay0 = int(max(0, cx - 2.4 * side)), int(max(0, cy - 1.6 * side))
            ax1, ay1 = int(min(W, cx + 2.4 * side)), int(min(H, cy + 1.6 * side))
            if ax1 - ax0 >= 60 and ay1 - ay0 >= 40 and (ax1 - ax0 < W or ay1 - ay0 < H):
                near = self._display_search(img[ay0:ay1, ax0:ax1], gray[ay0:ay1, ax0:ax1], families)
                if near:
                    off = np.array([ax0, ay0], np.float32)
                    return [(name, i, c + off) for name, i, c in near]
        return self._display_search(img, gray, families)

    def _display_search(self, img, gray, families):
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        sat, val = hsv[:, :, 1], hsv[:, :, 2]
        s_thr = min(120.0, cv2.threshold(sat, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[0])
        v_thr = max(110.0, 0.6 * float(np.percentile(val, 99)))
        white = ((sat < s_thr) & (val > v_thr)).astype(np.uint8) * 255
        white = cv2.morphologyEx(white, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        h, w = gray.shape[:2]
        tried = set()
        for kx in ((w // 14) | 1, (w // 7) | 1, (w // 4) | 1):
            merged = cv2.morphologyEx(white, cv2.MORPH_CLOSE, np.ones((9, kx), np.uint8))
            n, labels, stats, _ = cv2.connectedComponentsWithStats(merged, 8)
            cands = []
            for lab in range(1, n):
                x, y, bw, bh, area = stats[lab]
                if bw < 40 or bh < 20 or (bw > 0.95 * w and bh > 0.95 * h):
                    continue
                if not 1.2 < bw / bh < 3.2:   # Display 15:8, mit Perspektive
                    continue
                cands.append((int(bw) * int(bh), int(x), int(y), int(bw), int(bh), lab))
            for _, x, y, bw, bh, lab in sorted(cands, reverse=True)[:2]:
                key = (x // 8, y // 8, bw // 8, bh // 8)
                if key in tried:
                    continue
                tried.add(key)
                m = int(0.15 * max(bw, bh))
                x0, y0, x1, y1 = max(0, x - m), max(0, y - m), min(w, x + bw + m), min(h, y + bh + m)
                own = (white[y0:y1, x0:x1] > 0) & (labels[y0:y1, x0:x1] == lab)
                pts = cv2.findNonZero(own.astype(np.uint8))
                if pts is None or len(pts) < 50:
                    continue
                inside = np.zeros((y1 - y0, x1 - x0), np.uint8)
                cv2.fillConvexPoly(inside, cv2.convexHull(pts), 255)
                roi = gray[y0:y1, x0:x1].copy()
                fill = int(np.percentile(roi[own], 60))
                roi[inside == 0] = fill             # ausserhalb des Displays: weiss
                scale = min(3.0, max(1.0, 300.0 / bw))
                if scale > 1.05:
                    roi = cv2.resize(roi, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
                pad = 12
                roi = cv2.copyMakeBorder(roi, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=fill)
                out = [(name, i, (corners - pad) / scale + np.array([x0, y0], np.float32))
                       for name, i, corners in self._run(roi, families, fine=True)]
                if out:
                    return out
        return []

    def _families_for_frame(self):
        """Ohne Festlegung: Familien mit laufender Trefferserie immer, sonst zwei reihum."""
        if self.locked:
            return [self.locked]
        names = list(self.detectors)
        focus = [n for n in names if n in self._streak]
        rest = [n for n in names if n not in focus]
        picked = []
        for _ in range(min(2, len(rest))):
            picked.append(rest[self._rr % len(rest)])
            self._rr += 1
        return focus + [p for p in dict.fromkeys(picked)]

    # -- oeffentliche Schnittstelle --------------------------------------
    def detect(self, img):
        """Liste von dicts: dict, id, cx, cy, size (Kantenlaenge in Pixel), corners."""
        self._frame += 1
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        families = self._families_for_frame()
        recently = self._last_quad is not None and self._frame - self._last_seen < 100
        heavy = recently or bool(self._streak) or self._frame % self.idle_every == 0

        raw = self._strip_pass(img, gray)
        by_strips = bool(raw)
        if not raw:
            raw = self._run(gray, families)
        if not raw and heavy:
            fams = families
            if self.locked is None and not self._streak and not recently:
                # Ohne Anhaltspunkt: je aufwendigem Bild zwei Familien, mit eigenem Zaehler.
                # (Mit dem Zaehler der einfachen Suche traf jedes 6. Bild immer dieselben
                # zwei Familien - die anderen kamen in den aufwendigen Versuchen nie dran.)
                names = list(self.detectors)
                k = self._rr_heavy % len(names)
                fams = list(dict.fromkeys([names[k], names[(k + 1) % len(names)]]))
                self._rr_heavy += 2
            passes = {
                "clahe": lambda: self._run(self.clahe.apply(gray), fams),
                "roi": lambda: self._roi_pass(gray, fams),
                "display": lambda: self._display_pass(img, gray, fams),
            }
            order = sorted(passes, key=lambda k: k != self._last_pass)  # letzter Erfolg zuerst
            for key in order:
                raw = passes[key]()
                if raw:
                    self._last_pass = key
                    break

        # Familie festlegen: derselbe Tag mehrmals hintereinander.
        if self.locked is None:
            seen = {}
            for name, i, c in raw:
                seen.setdefault(name, i)
            for name in list(self._streak):
                if name not in seen and (name in families or heavy):
                    last_id, n = self._streak[name]
                    # ein verpasstes Bild verzeihen, dann Serie beenden
                    if n < 0:
                        del self._streak[name]
                    else:
                        self._streak[name] = (last_id, -n)
            for name, i in seen.items():
                last_id, n = self._streak.get(name, (None, 0))
                self._streak[name] = (i, abs(n) + 1)   # Tags wechseln jede Sekunde: Familie zaehlt, nicht die ID
                if self._streak[name][1] >= self.lock_after and self.locked is None:
                    self.locked = name
            if self.locked:
                raw = [r for r in raw if r[0] == self.locked]

        found = []
        for name, i, pts in raw:
            sides = [float(np.linalg.norm(pts[k] - pts[(k + 1) % 4])) for k in range(4)]
            if min(sides) < MIN_SIDE_PX or max(sides) > 2.2 * min(sides):
                continue  # zu klein oder zu verzerrt -> wahrscheinlich Fehlalarm
            diag = sorted((float(np.linalg.norm(pts[0] - pts[2])), float(np.linalg.norm(pts[1] - pts[3]))))
            if diag[1] > MAX_DIAG_RATIO * max(diag[0], 1e-6):
                continue  # Raute statt Rechteck: so sieht kein Display aus (z. B. die Zielscheibe von schraeg oben)
            if not by_strips and self._strip_h > 0 and float(np.mean(sides)) < 0.55 * self._strip_h:
                continue  # Display mit Streifen im Bild, Treffer aber viel kleiner: weisse Felder im Tag gelesen
            found.append({"dict": name, "id": i, "cx": float(pts[:, 0].mean()),
                          "cy": float(pts[:, 1].mean()), "size": round(float(np.mean(sides)), 1),
                          "corners": pts.round(1).tolist()})
        if found:
            best = max(found, key=lambda t: t["size"])
            self._last_quad = np.array(best["corners"], np.float32)
            self._last_seen = self._frame
        return found

    def display_levels(self, img):
        """Helligkeit im Bereich des zuletzt gesehenen Tags: (dunkel p10, hell p90).

        Dient der Erkennung des weissen Bildschirms (Zyklusstart): Bei Weiss
        liegt auch der dunkle Wert hoch. None, wenn noch kein Tag gesehen wurde
        oder die Position zu alt ist.
        """
        if self._last_quad is None or self._frame - self._last_seen > 75:
            return None
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        q = self._last_quad
        c = q.mean(axis=0)
        inner = (c + 0.8 * (q - c)).astype(np.int32)  # etwas kleiner als der Tag
        mask = np.zeros(gray.shape[:2], np.uint8)
        cv2.fillConvexPoly(mask, inner, 255)
        px = gray[mask > 0]
        if px.size < 30:
            return None
        return float(np.percentile(px, 10)), float(np.percentile(px, 90))
