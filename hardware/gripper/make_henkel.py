#!/usr/bin/env python3
"""Henkel fuer den PVC-Rahmen als STL erzeugen.

Der Henkel ist ein hohles Rohr (wie das Rahmenrohr), das mit beiden Enden von
oben in die Rohradapter einer Laengsseite gesteckt wird. Dazwischen laeuft er
als Buegel: aus dem Adapter senkrecht heraus, dann schraeg nach aussen und oben,
oben waagerecht von Adapter zu Adapter. Der waagerechte Teil liegt um den
Versatz weiter aussen als die Adapter und laesst so Platz fuer die Box.
Entlueftungsloecher sitzen oben im waagerechten Teil; das Wasser laeuft durch
die offenen Enden in den Rahmen ab.

Der Henkel ist spiegelsymmetrisch, dasselbe Teil passt links und rechts.

Ist der Henkel laenger als das Druckbett, wird er im waagerechten Teil geteilt:
Teil A (kurz) traegt einen Zapfen, der in die Bohrung von Teil B (lang) passt.
Zapfen einkleben; ein Querloch nimmt zusaetzlich eine M3-Schraube auf.

Druck: Der Buegel (ohne die Steckenden) liegt in einer Ebene. Die STL liegt mit
dieser Ebene auf dem Druckbett (Innenseite des Buegels nach unten), dort ist das
Rohr abgeflacht. Nur die Steckenden und der Zapfen heben wenige Millimeter ab
und brauchen Stuetzen vom Druckbett.

Koordinaten im Einbau (mm): x = nach aussen, y = entlang der Laengsseite,
z = nach oben; Oberkante der Adapter bei z = 0, Adaptermitten bei y = 0 und
y = Abstand.

    python make_henkel.py --abstand 310          Henkel-A.stl und Henkel-B.stl (geteilt)
    python make_henkel.py --abstand 200          Henkel.stl (passt in einem Stueck)
    python make_henkel.py --abstand 310 --teilung 0     in einem Stueck erzwingen

Masse vom 2026-12-08: Adapter innen 20 mm, 20 mm tief; ueber beide Adapter
aussen gemessen 334 mm, Adapter aussen ca. 24 mm -> Mittenabstand 310 mm.
Drucker Bambu Lab P1S (Bett 256 x 256 mm).
"""
import argparse
import struct
from pathlib import Path

import numpy as np


def parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--abstand", type=float, required=True, help="Mittenabstand der beiden Adapter-Oeffnungen")
    p.add_argument("--hoehe", type=float, default=42.0, help="Oberkante Adapter bis Unterkante des waagerechten Rohrs")
    p.add_argument("--versatz", type=float, default=10.0, help="waagerechter Teil liegt so weit aussen")
    p.add_argument("--einstecktiefe", type=float, default=20.0, help="so tief steckt das Ende im Adapter")
    p.add_argument("--durchmesser", type=float, default=20.0, help="Aussendurchmesser des Rohrs")
    p.add_argument("--stecker-d", type=float, default=19.9, help="Aussendurchmesser der Steckenden")
    p.add_argument("--wand", type=float, default=2.0, help="Wandstaerke")
    p.add_argument("--radius", type=float, default=25.0, help="Biegeradius der oberen Ecken (Rohrmitte)")
    p.add_argument("--knick-hoehe", type=float, default=8.0, help="ab hier ueber dem Adapter laeuft das Rohr schraeg nach aussen")
    p.add_argument("--knick-radius", type=float, default=15.0)
    p.add_argument("--flach", type=float, default=12.0, help="Breite der Abflachung auf dem Druckbett (0 = keine)")
    p.add_argument("--loecher", type=int, default=3, help="Anzahl Entlueftungsloecher oben im waagerechten Teil")
    p.add_argument("--loch-d", type=float, default=4.0)
    p.add_argument("--teilung", type=float, default=-1.0,
                   help="Teilstelle, gemessen ab der ersten Adaptermitte (0 = ein Stueck, -1 = automatisch)")
    p.add_argument("--bett", type=float, default=256.0, help="Kantenlaenge des Druckbetts")
    p.add_argument("--zapfen", type=float, default=35.0, help="Laenge des Zapfens")
    p.add_argument("--zapfen-wand", type=float, default=3.0)
    p.add_argument("--zapfen-luft", type=float, default=0.25, help="Luft zwischen Zapfen und Bohrung (Radius)")
    p.add_argument("--schraube-d", type=float, default=3.4, help="Querloch durch die Steckverbindung (0 = keins)")
    p.add_argument("--raster", type=float, default=0.6, help="Maschenweite laengs")
    p.add_argument("--umfang", type=int, default=80, help="Teilung um das Rohr")
    p.add_argument("--name", default="Henkel")
    return p


def unit(v):
    return v / np.linalg.norm(v)


class Henkel:
    def __init__(self, a):
        self.a = a
        self.R = a.durchmesser / 2
        zc = a.hoehe + self.R                               # Rohrmitte des waagerechten Teils
        L = a.abstand
        pts = np.array([[0, 0, -a.einstecktiefe], [0, 0, a.knick_hoehe], [a.versatz, 0, zc],
                        [a.versatz, L, zc], [0, L, a.knick_hoehe], [0, L, -a.einstecktiefe]], float)
        radii = [a.knick_radius, a.radius, a.radius, a.knick_radius]
        self.run_dir = np.array([0.0, 1.0, 0.0])
        self.riser_dir = unit(pts[2] - pts[1])
        self.nb = np.array([-self.riser_dir[2], 0.0, self.riser_dir[0]])   # Normale zum Druckbett: Innenseite des Buegels
        cut = self.R - np.sqrt(max(self.R ** 2 - (a.flach / 2) ** 2, 0.0)) if a.flach > 0 else -1.0
        self.cut = cut
        self.d_bed = pts[2] @ self.nb + self.R - cut
        self._centerline(pts, radii)
        # Teilung
        split = a.teilung
        if split < 0:
            split = 0.0 if L + 2 * self.R <= a.bett - 10 else round(L / 3)
        self.split_y = split
        self.s_split = self.s_run0 + (split - a.radius) if split > 0 else None
        if split > 0:
            if not (a.radius + 8 <= split and split + a.zapfen <= L - a.radius - 8):
                raise SystemExit("Teilstelle und Zapfen muessen im geraden waagerechten Teil liegen.")
            self.parts = {"A": (0.0, self.s_split + a.zapfen), "B": (self.s_split, self.S)}
        else:
            self.parts = {"": (0.0, self.S)}
        # Loecher: (s, Winkel, Durchmesser, Bezugsradius)
        self.holes = []
        up = np.array([0.0, 0.0, 1.0])
        if a.loecher > 0:
            y0, y1 = a.radius + 12.0, L - a.radius - 12.0
            ys = [L / 2] if a.loecher == 1 else np.linspace(y0, y1, a.loecher)
            for y in ys:
                if split > 0 and split - 6 < y < split + a.zapfen + 6:
                    y = split + a.zapfen + 12                # nicht in die Steckverbindung
                s = self.s_run0 + (y - a.radius)
                self.holes.append((s, self.angle(s, up), a.loch_d, self.R))
        if split > 0 and a.schraube_d > 0:
            s = self.s_split + a.zapfen / 2
            for w in (self.nb, -self.nb):
                self.holes.append((s, self.angle(s, w), a.schraube_d, self.R - a.wand))

    def angle(self, s, w):
        _, _, n1, n2 = self.frame(np.array([s]))
        return float(np.arctan2(w @ n2[0], w @ n1[0]))

    def _centerline(self, pts, radii):
        a = self.a
        dense = [pts[0]]
        marks = []
        for i in range(1, len(pts) - 1):
            d_in, d_out = unit(pts[i] - pts[i - 1]), unit(pts[i + 1] - pts[i])
            phi = np.arccos(np.clip(d_in @ d_out, -1, 1))
            r = radii[i - 1]
            t = r * np.tan(phi / 2)
            A = pts[i] - d_in * t
            if np.linalg.norm(A - dense[-1]) < 0.5 or (A - dense[-1]) @ d_in < 0:
                raise SystemExit("Die Boegen passen nicht: Hoehe groesser oder Radius kleiner waehlen.")
            w = unit(d_out - (d_out @ d_in) * d_in)
            O = A + r * w
            n = max(int(np.ceil(np.linalg.norm(A - dense[-1]) / 0.1)), 2)
            dense += [dense[-1] + (A - dense[-1]) * k / n for k in range(1, n + 1)]
            marks.append(len(dense) - 1)
            m = max(int(np.ceil(r * phi / 0.1)), 2)
            dense += [O + r * (-w * np.cos(al) + d_in * np.sin(al)) for al in np.linspace(0, phi, m + 1)[1:]]
            marks.append(len(dense) - 1)
        n = max(int(np.ceil(np.linalg.norm(pts[-1] - dense[-1]) / 0.1)), 2)
        dense += [dense[-1] + (pts[-1] - dense[-1]) * k / n for k in range(1, n + 1)]
        D = np.array(dense)
        cum = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(D, axis=0), axis=1))])
        self.S = float(cum[-1])
        self.s_run0 = float(cum[marks[3]])               # Beginn des geraden waagerechten Teils
        h = 0.25
        k = int(np.ceil(self.S / h))
        self.ss = np.linspace(0, self.S, k + 1)
        C = np.column_stack([np.interp(self.ss, cum, D[:, j]) for j in range(3)])
        T = np.gradient(C, self.ss, axis=0)
        T /= np.linalg.norm(T, axis=1, keepdims=True)
        n1 = np.zeros_like(C)
        v = np.array([1.0, 0.0, 0.0])
        for i in range(len(C)):                          # Parallelverschiebung: Rahmen ohne Verdrehung
            v = unit(v - (v @ T[i]) * T[i])
            n1[i] = v
        self.C, self.T, self.N1 = C, T, n1

    def frame(self, s):
        s = np.clip(s, 0, self.S)
        c = np.column_stack([np.interp(s, self.ss, self.C[:, j]) for j in range(3)])
        T = np.column_stack([np.interp(s, self.ss, self.T[:, j]) for j in range(3)])
        n1 = np.column_stack([np.interp(s, self.ss, self.N1[:, j]) for j in range(3)])
        T /= np.linalg.norm(T, axis=1, keepdims=True)
        n1 -= (n1 * T).sum(1, keepdims=True) * T
        n1 /= np.linalg.norm(n1, axis=1, keepdims=True)
        return c, T, n1, np.cross(T, n1)

    def radius_outer(self, s):
        a = self.a
        e = np.minimum(s, self.S - s)                     # Abstand vom naechsten Ende
        t = np.clip((e - a.einstecktiefe - 1.0) / 3.0, 0, 1)
        t = t * t * (3 - 2 * t)
        fase = 0.6 * np.clip(1 - e / 1.5, 0, 1)             # Einfuehrfase am Steckende
        return a.stecker_d / 2 + (self.R - a.stecker_d / 2) * t - fase

    def surface(self, s, th, part=""):
        """Aussen- und Innenpunkte des Rohrs fuer Laenge s und Winkel th (Einbaukoordinaten)."""
        c, T, n1, n2 = self.frame(s)
        d = np.cos(th)[:, None] * n1 + np.sin(th)[:, None] * n2
        ro = self.radius_outer(s)
        ri = ro - self.a.wand
        if self.cut > 0:
            dn = d @ self.nb
            room = self.d_bed - c @ self.nb
            safe = np.where(dn > 1e-6, dn, 1.0)
            ro = np.where(dn > 1e-6, np.minimum(ro, room / safe), ro)
            ri = np.where(dn > 1e-6, np.minimum(ri, (room - self.a.wand) / safe), ri)
        if part == "A":                                     # Zapfen: passt in die Bohrung von Teil B
            a = self.a
            k = np.clip((s - (self.s_split - 7.0)) / 5.0, 0, 1)
            ro = np.where(s > self.s_split, ri - a.zapfen_luft, ro)
            ri = ri - (a.zapfen_luft + a.zapfen_wand) * k
        elif part == "B":                                   # kleine Fase am Eingang der Bohrung
            ri = ri + np.clip(0.8 - (s - self.s_split), 0, 0.8)
        return c + ro[:, None] * d, c + ri[:, None] * d, ro - ri

    def mask(self, s, th, part=""):
        """< 0 = Wand vorhanden."""
        s0, s1 = self.parts[part]
        f = np.maximum(s0 - s, s - s1)
        for hs, hth, hd, hr in self.holes:
            dth = (th - hth + np.pi) % (2 * np.pi) - np.pi
            f = np.maximum(f, hd / 2 - np.hypot(s - hs, hr * dth))
        return f

    def to_print(self, P):
        """Einbaukoordinaten -> Drucklage (Druckbett bei z = 0)."""
        return np.column_stack([P @ self.run_dir, P @ self.riser_dir, self.d_bed - P @ self.nb])


def build_mesh(h, part=""):
    a = h.a
    s0, s1 = h.parts[part]
    ns = int(np.ceil((s1 - s0) / a.raster))
    ds = (s1 - s0) / ns
    s_nodes = s0 + (np.arange(ns + 2) - 0.5) * ds
    N = a.umfang
    th_nodes = np.arange(N + 1) * 2 * np.pi / N
    Sg, Tg = np.meshgrid(s_nodes, th_nodes, indexing="ij")
    F = h.mask(Sg, Tg, part)
    F = np.where(F == 0, 1e-9, F)
    inside = F < 0

    ids = {}
    params = []

    def vid(key, s, th):
        k = ids.get(key)
        if k is None:
            k = len(params)
            ids[key] = k
            params.append((s, th))
        return k

    def node(i, j):
        return vid(("n", i, j % N), s_nodes[i], th_nodes[j])

    def cross(i0, j0, i1, j1):
        if (i0, j0) > (i1, j1):
            i0, j0, i1, j1 = i1, j1, i0, j0
        f0, f1 = F[i0, j0], F[i1, j1]
        t = f0 / (f0 - f1)
        key = ("s", i0, j0 % N) if i1 != i0 else ("t", i0, j0 % N)
        return vid(key, s_nodes[i0] + t * (s_nodes[i1] - s_nodes[i0]), th_nodes[j0] + t * (th_nodes[j1] - th_nodes[j0]))

    faces, walls = [], []
    for i in range(ns + 1):
        for j in range(N):
            corners = ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))
            ins = [inside[c] for c in corners]
            n_in = sum(ins)
            if n_in == 0:
                continue
            if n_in == 4:
                k = [node(*c) for c in corners]
                faces.append((k[0], k[1], k[2]))
                faces.append((k[0], k[2], k[3]))
                continue
            if n_in == 2 and ins[0] == ins[2]:
                for q in range(4):
                    if ins[q]:
                        c, cn, cp = corners[q], corners[(q + 1) % 4], corners[(q - 1) % 4]
                        k0, k1, k2 = node(*c), cross(*c, *cn), cross(*c, *cp)
                        faces.append((k0, k1, k2))
                        walls.append((k1, k2))
                continue
            poly = []
            for q in range(4):
                c, cn = corners[q], corners[(q + 1) % 4]
                if ins[q]:
                    poly.append((node(*c), False))
                if ins[q] != ins[(q + 1) % 4]:
                    poly.append((cross(*c, *cn), True))
            for q in range(1, len(poly) - 1):
                faces.append((poly[0][0], poly[q][0], poly[q + 1][0]))
            for q in range(len(poly)):
                p0, p1 = poly[q], poly[(q + 1) % len(poly)]
                if p0[1] and p1[1]:
                    walls.append((p0[0], p1[0]))

    prm = np.array(params)
    outer, inner, thick = h.surface(prm[:, 0], prm[:, 1], part)
    n = len(prm)
    V = np.vstack([outer, inner])
    faces = np.array([t for t in faces if len(set(t)) == 3])
    walls = np.array([w for w in walls if w[0] != w[1]])
    wa, wb = walls[:, 0], walls[:, 1]
    T = np.vstack([faces, faces[:, ::-1] + n,
                   np.column_stack([wa, wa + n, wb + n]), np.column_stack([wa, wb + n, wb])])
    tri = V[T]
    if np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() < 0:
        T = T[:, ::-1]
    return V, T, float(thick.min())


def check(V, T):
    e = np.vstack([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]])
    key = np.sort(e, axis=1)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    direction = np.where(e[:, 0] < e[:, 1], 1, -1)
    balance = np.bincount(inv.ravel(), weights=direction, minlength=len(cnt))
    tri = V[T]
    vol = np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() / 6
    return int((cnt == 1).sum()), int((cnt > 2).sum()), int((balance != 0).sum()), float(vol)


def write_stl(path, V, T, name):
    tri = V[T].astype("<f4")
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(nrm, axis=1, keepdims=True)
    rec = np.zeros(len(tri), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = (nrm / np.where(ln == 0, 1, ln)).astype("<f4"), tri
    with open(path, "wb") as fh:
        fh.write(name.encode()[:80].ljust(80, b" "))
        fh.write(struct.pack("<I", len(tri)))
        fh.write(rec.tobytes())


def main():
    a = parser().parse_args()
    h = Henkel(a)
    out = Path(__file__).resolve().parent
    for part in h.parts:
        V, T, tmin = build_mesh(h, part)
        P = h.to_print(V)
        P[:, 0] -= P[:, 0].min()
        P[:, 1] -= P[:, 1].min()
        offen, mehrfach, orient, vol = check(P, T)
        name = f"{a.name}-{part}" if part else a.name
        path = out / f"{name}.stl"
        write_stl(path, P, T, name)
        ext = P.max(0) - P.min(0)
        print(f"{path.name}: Drucklage {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm (tiefster Punkt {P[:, 2].min():.2f}), "
              f"{len(T)} Dreiecke, offene Kanten {offen}, mehrfache {mehrfach}, Orientierungsfehler {orient}, "
              f"Material {vol / 1000:.1f} cm3, duennste Wand {tmin:.2f} mm")
    tilt = np.degrees(np.arctan2(h.riser_dir[0], h.riser_dir[2]))
    print(f"Rohr {a.durchmesser:.1f} mm, Steckenden {a.stecker_d:.1f} mm x {a.einstecktiefe:.0f} mm tief, Wand {a.wand:.1f} mm")
    print(f"waagerechter Teil: Unterkante {a.hoehe:.0f} mm ueber dem Adapter, {a.versatz:.0f} mm nach aussen, "
          f"Schraege {tilt:.1f} Grad, gerade Laenge {a.abstand - 2 * a.radius:.0f} mm")
    vents = sum(1 for x in h.holes if x[2] == a.loch_d)
    print(f"Abflachung {a.flach:.0f} mm breit ({h.cut:.1f} mm tief); {vents} Entlueftungsloecher {a.loch_d:.0f} mm oben")
    if h.split_y > 0:
        print(f"Teilung {h.split_y:.0f} mm hinter der ersten Adaptermitte; Zapfen {a.zapfen:.0f} mm lang, "
              f"Wand {a.zapfen_wand:.1f} mm, Luft {a.zapfen_luft:.2f} mm, Querloch {a.schraube_d:.1f} mm in der Zapfenmitte")


if __name__ == "__main__":
    main()
