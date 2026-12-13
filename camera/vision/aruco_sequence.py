"""Task 1 (Dynamic Inspection): Reihenfolge der ArUco-Tags auf dem Display bestimmen.

Regeln laut finalem Project Plan: 10 verschiedene Tags (DICT_4X4_50), jeder 2 s
sichtbar; der Zyklus beginnt mit 2 s weissem Bildschirm (ein Zyklus = 22 s).
Gesucht ist die Folge der 10 IDs. Die Platzdauer ist einstellbar (slot_s).

Am 10.12. im Pool gemessen: Das Display zeigte jeden Tag 3 s (Zyklus 33 s), nicht
2 s. Deshalb wird die Platzdauer im ganzen Bereich slot_range (1,7 bis 3,6 s) aus
den Wechseln geschaetzt; slot_s ist nur noch der Startwert, der bei zu wenigen
Wechseln den Ausschlag gibt.

Vorgehen:
1. Pro Bild ein Etikett: Tag-ID, "W" (weisser Bildschirm) oder nichts.
2. Aufeinanderfolgende gleiche Etiketten bilden Abschnitte. Wo zwei Abschnitte
   direkt aneinandergrenzen, liegt ein Wechsel des Displays.
3. Die Wechsel liegen auf einem festen Zeitraster (Platzdauer ca. slot_s = 2 s). Raster
   und Platzdauer werden aus allen Wechseln gemeinsam geschaetzt; Wechsel, die
   nicht aufs Raster passen (Fehllesungen), fallen heraus.
4. Jedes Bild wird ueber seine Zeit einem Platz im Raster zugeordnet. Pro Platz
   gewinnt das haeufigste Etikett; einzelne Fehllesungen werden ueberstimmt.
5. Platznummer modulo 11 = Position im Zyklus. Ueber mehrere Zyklen wird je
   Position abgestimmt; fehlende Tags fuellt ein spaeterer Zyklus auf.
6. Die Position des weissen Bildschirms legt den Anfang fest. Wurde Weiss nicht
   direkt erkannt, ist es die einzige Position ohne Tag.

Wertung: +0,5 je richtige ID, -0,5 je falsche, +2 fuer die richtige
Reihenfolge. Deshalb werden unsichere Plaetze lieber ausgelassen als geraten
("report" enthaelt nur sichere IDs).
"""
import math
from collections import Counter, defaultdict
from statistics import median

import numpy as np

WHITE = "W"


class TagSequenceDecoder:
    def __init__(self, n_tags: int = 10, slot_s: float = 2.0, white_slots: int = 1,
                 min_frames: int = 3, bridge_s: float = 0.30, slot_range=(1.7, 3.6)) -> None:
        self.n_tags = n_tags
        self.slot_s = slot_s
        self.slot_range = (min(slot_range[0], 0.9 * slot_s), max(slot_range[1], 1.1 * slot_s))
        self.period = n_tags + white_slots
        self.min_frames = min_frames
        self.bridge_s = bridge_s
        self.reset()

    def reset(self) -> None:
        self.runs = []          # [label, t_start, t_end, n_frames]
        self.log = []           # (t, label) je Bild mit Etikett
        self._levels = []       # (dunkel, hell) aus Bildern mit Tag
        self.frames = 0

    # -- Eingabe ----------------------------------------------------------
    def classify_white(self, levels) -> bool:
        """levels = (p10, p90) im Tag-Bereich eines Bildes ohne erkannten Tag."""
        if levels is None or len(self._levels) < 5:
            return False
        dark = median(l[0] for l in self._levels[-60:])
        bright = median(l[1] for l in self._levels[-60:])
        span = bright - dark
        if span < 25:
            return False
        p10, p90 = levels
        return p10 > dark + 0.6 * span and p90 > bright - 0.35 * span

    def feed(self, t: float, tag_id=None, levels=None) -> None:
        """Ein Kamerabild: t in Sekunden, tag_id oder None, levels = Helligkeit im Tag-Bereich."""
        self.frames += 1
        if tag_id is not None:
            label = int(tag_id)
            if levels is not None:
                self._levels.append(levels)
                if len(self._levels) > 200:
                    del self._levels[:100]
        elif self.classify_white(levels):
            label = WHITE
        else:
            return
        self.log.append((t, label))
        if len(self.log) > 24000:            # ca. 13 min bei 30 Bildern/s: Aeltestes verwerfen
            cut = self.log[6000][0]
            del self.log[:6000]
            self.runs = [r for r in self.runs if r[2] >= cut]
        for run in reversed(self.runs[-2:]):
            if run[0] == label and t - run[2] <= self.bridge_s:
                run[2] = t
                run[3] += 1
                return
        self.runs.append([label, t, t, 1])

    # -- Auswertung -------------------------------------------------------
    def _valid_runs(self):
        runs = [r for r in self.runs if r[3] >= self.min_frames]
        return sorted(runs, key=lambda r: r[1])

    def _boundaries(self, runs):
        """Zeitpunkte, an denen ein Abschnitt direkt in einen anderen uebergeht."""
        out = []
        for prev, cur in zip(runs, runs[1:]):
            gap = cur[1] - prev[2]
            if prev[0] != cur[0] and -0.1 * self.slot_s <= gap <= 0.3 * self.slot_s:
                out.append(0.5 * (prev[2] + cur[1]))
        return np.array(out, float)

    def _fit_raster(self, bounds):
        """(Anfang, Platzdauer) des Rasters aus den Wechseln, robust gegen Ausreisser.

        Probiert alle Platzdauern in slot_range und nimmt die, bei der die
        meisten Wechsel auf ein gemeinsames Raster fallen; danach Ausgleichsgerade
        ueber diese Wechsel (gleicht auch eine leicht abweichende Dauer aus).
        Passen mehrere Dauern gleich gut (wenige Wechsel), gewinnt die naechste
        an slot_s.
        """
        if len(bounds) == 0:
            return None
        if len(bounds) == 1:
            return float(bounds[0]), self.slot_s
        tol = 0.12
        cand_idx = np.linspace(0, len(bounds) - 1, min(40, len(bounds))).astype(int)
        tried = []
        for slot in np.arange(self.slot_range[0], self.slot_range[1] + 1e-6, 0.01):
            frac = (bounds / slot) % 1.0                         # Lage im Raster, 0..1
            d = np.abs(frac[None, :] - frac[cand_idx][:, None])
            d = np.minimum(d, 1.0 - d)                           # Abstand auf dem Kreis
            inl = d < tol
            counts = inl.sum(axis=1)
            j = int(np.argmax(counts))
            tried.append((int(counts[j]), float(d[j][inl[j]].mean()), float(slot), inl[j].copy()))
        # mehr passende Wechsel gewinnt; dann die engere Streuung; fast gleich eng: naeher an slot_s
        top = max(t[0] for t in tried)
        tight = min(t[1] for t in tried if t[0] == top)
        _, _, slot, inl = min((t for t in tried if t[0] == top and t[1] <= tight + 0.02),
                              key=lambda t: abs(t[2] - self.slot_s))
        slot0 = slot
        b = bounds[inl]
        if len(b) < 2:
            return float(b[0]) if len(b) else float(bounds[0]), self.slot_s
        phase = float(b[0])
        for _ in range(2):                                       # Ausgleichsgerade t = phase + slot * n
            n = np.round((b - phase) / slot)
            if np.ptp(n) >= 3:
                slot_fit, phase_fit = np.polyfit(n, b, 1)
                if 0.88 * slot0 <= slot_fit <= 1.12 * slot0:
                    slot, phase = float(slot_fit), float(phase_fit)
                else:
                    phase = float(np.mean(b - n * slot))
            else:
                phase = float(np.mean(b - n * slot))
        return phase, slot

    def result(self) -> dict:
        out = {"sequence": [None] * self.n_tags, "confident": [False] * self.n_tags,
               "start_known": False, "complete": False, "cycles": 0.0,
               "report": [], "ids_seen": [], "slot_s": self.slot_s, "frames": self.frames}
        runs = self._valid_runs()
        if not runs:
            return out
        fit = self._fit_raster(self._boundaries(runs))
        if fit is None:
            # noch kein Wechsel gesehen: laengster Abschnitt beginnt etwa am Rasteranfang
            longest = max(runs, key=lambda r: r[2] - r[1])
            fit = (longest[1], self.slot_s)
        phase, slot = fit
        out["slot_s"] = round(slot, 3)

        # Bilder den Plaetzen zuordnen; Bilder direkt an einer Grenze zaehlen nicht
        per_slot = defaultdict(Counter)
        for t, label in self.log:
            pos = (t - phase) / slot
            k = math.floor(pos)
            if not 0.06 <= pos - k <= 0.94:
                continue
            per_slot[k][label] += 1
        if not per_slot:
            return out
        k_min, k_max = min(per_slot), max(per_slot)
        out["cycles"] = round((k_max - k_min + 1) / self.period, 2)

        wins = defaultdict(Counter)      # Zyklusposition -> Etikett -> gewonnene Plaetze
        weight = defaultdict(Counter)    # Zyklusposition -> Etikett -> Bilder
        strong = defaultdict(Counter)    # Plaetze, die deutlich gewonnen wurden
        for k, counter in per_slot.items():
            (label, n_win), = counter.most_common(1)
            total = sum(counter.values())
            if n_win < self.min_frames or n_win < 0.6 * total:
                continue
            p = (k - k_min) % self.period
            wins[p][label] += 1
            weight[p][label] += n_win
            if n_win >= 2 * self.min_frames and n_win >= 0.75 * total:
                strong[p][label] += 1

        tag_frames = Counter()
        for p, counter in weight.items():
            for label, n in counter.items():
                if label != WHITE:
                    tag_frames[label] += n
        out["ids_seen"] = [i for i, _ in tag_frames.most_common()]

        def ranked(p):
            """Etiketten einer Position, bestes zuerst (gewonnene Plaetze, dann Bilder)."""
            return sorted(wins[p], key=lambda l: (wins[p][l], weight[p][l]), reverse=True)

        # Position des weissen Bildschirms
        white_pos = None
        white_cands = [p for p in wins if ranked(p) and ranked(p)[0] == WHITE]
        if white_cands:
            white_pos = max(white_cands, key=lambda p: (wins[p][WHITE], weight[p][WHITE]))
        else:
            occupied = {p for p in wins if any(l != WHITE for l in wins[p])}
            empty = [p for p in range(self.period) if p not in occupied]
            if len(empty) == 1 and k_max - k_min + 1 >= self.period:
                white_pos = empty[0]
        start = (white_pos + 1) if white_pos is not None else 0
        out["start_known"] = white_pos is not None

        # je Position das beste Tag; kommt eine ID an zwei Positionen vor, behaelt die staerkere sie
        choice = {}
        for i in range(self.n_tags):
            p = (start + i) % self.period
            tags = [l for l in ranked(p) if l != WHITE]
            if tags:
                choice[i] = tags
        changed = True
        while changed:
            changed = False
            owner = {}
            for i, tags in list(choice.items()):
                if not tags:
                    del choice[i]
                    changed = True
                    continue
                best = tags[0]
                p = (start + i) % self.period
                score = (wins[p][best], weight[p][best])
                if best in owner and owner[best][1] >= score:
                    tags.pop(0)
                    changed = True
                elif best in owner:
                    choice[owner[best][0]].pop(0)
                    owner[best] = (i, score)
                    changed = True
                else:
                    owner[best] = (i, score)
        for i, tags in choice.items():
            p = (start + i) % self.period
            best = tags[0]
            out["sequence"][i] = best
            others = max([wins[p][l] for l in wins[p] if l not in (best, WHITE)], default=0)
            n = wins[p][best]
            # sicher: in zwei Zyklen gewonnen und kaum Widerspruch, oder einmal sehr deutlich ohne Widerspruch
            out["confident"][i] = bool((n >= 2 and others <= n // 3) or
                                       (n == 1 and others == 0 and strong[p][best] == 1))

        out["complete"] = out["start_known"] and all(s is not None for s in out["sequence"])
        # Meldung an die Jury: nur sichere IDs, in Reihenfolge
        out["report"] = [s for s, ok in zip(out["sequence"], out["confident"]) if ok and s is not None]
        return out
