#!/usr/bin/env python3
"""Rohrhalter fuer den Greifer am PVC-Rahmen als STL erzeugen (Final Demo, Task 2).

Zweiteilige Rohrschelle, die ein waagerechtes Rahmenrohr umfasst:

    Halter-Vorn    Sattel mit ebener Vorderseite. Auf die Vorderseite wird die
                   Rueckplatte des Greifers geschraubt (4 Langloecher fuer die
                   vier 4-mm-Loecher der Platte). Die Schraubenkoepfe sitzen
                   versenkt im Sattel, also zuerst den Greifer anschrauben und
                   erst dann den Halter ans Rohr setzen.
    Halter-Hinten  Gegenstueck. Vier M3-Schrauben von hinten ziehen beide
                   Haelften ums Rohr; die M3-Muttern stecken in Sechskant-
                   taschen der Vorderseite und werden von der Greiferplatte
                   gehalten.

Zwischen den Haelften bleibt ein Spalt, deshalb klemmt die Schelle auf 20,0 mm
(metrisches PVC-U-Rohr dn20) ebenso wie auf 21,3 mm (Zollrohr 1/2"). Die
Schelle laesst sich ums Rohr drehen: so wird die Neigung des Greifers
eingestellt.

Koordinaten (Masse in mm): y = entlang des Rohrs, z = nach oben, x = nach vorn
(Greiferachse), Rohrachse bei x = z = 0. Beide Teile liegen in der STL in
Druckrichtung: die ebene Aussenseite auf dem Druckbett, keine Stuetzen.

    python make_halter.py                        Halter-Vorn.stl, Halter-Hinten.stl
    python make_halter.py --rohr 21.3            fuer Zollrohr 1/2"
    python make_halter.py --loch-min 23 --loch-max 24   engere Langloecher

Masse vom 2026-12-05: Greiferplatte 39 x 39 mm (mit Lasche 47 mm hoch), vier
4-mm-Loecher als Kreuz um die Plattenmitte. Mittenabstand gegenueberliegender
Loecher laut Foto ca. 23,5 mm, laut Skizze evtl. 19 mm; die Langloecher decken
19 bis 25 mm ab.
"""
import argparse
import struct
from pathlib import Path

import numpy as np


def parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--rohr", type=float, default=20.0, help="Aussendurchmesser des Rohrs")
    p.add_argument("--rohr-luft", type=float, default=0.6, help="Zugabe auf den Durchmesser der Bohrung")
    p.add_argument("--spalt", type=float, default=2.0, help="Spalt zwischen den Haelften (Klemmweg)")
    p.add_argument("--breite", type=float, default=40.0, help="Breite entlang des Rohrs")
    p.add_argument("--wand", type=float, default=5.2, help="Wand der hinteren Haelfte hinter dem Rohr")
    p.add_argument("--ecke", type=float, default=3.0, help="Eckenradius des Umrisses")
    # Verschraubung mit der Greiferplatte
    p.add_argument("--loch-min", type=float, default=19.0, help="kleinster Mittenabstand gegenueberliegender Plattenloecher")
    p.add_argument("--loch-max", type=float, default=25.0, help="groesster Mittenabstand gegenueberliegender Plattenloecher")
    p.add_argument("--loch-d", type=float, default=4.4, help="Breite der Langloecher (M4 mit Luft)")
    p.add_argument("--kopf-d", type=float, default=9.0, help="Senkung fuer Schraubenkopf oder Scheibe")
    p.add_argument("--kopf-h", type=float, default=4.3, help="Tiefe, die der Kopf braucht (M4-Zylinderkopf: 4,0)")
    p.add_argument("--auflage", type=float, default=5.4, help="Material unter dem Schraubenkopf")
    # Klemmschrauben
    p.add_argument("--klemm-y", type=float, default=13.5, help="Klemmschrauben: Abstand von der Mitte entlang des Rohrs")
    p.add_argument("--klemm-rand", type=float, default=5.7, help="Klemmschrauben: Abstand der Achse von der Bohrung")
    p.add_argument("--klemm-d", type=float, default=3.4, help="Bohrung fuer M3 mit Luft")
    p.add_argument("--klemm-kopf-d", type=float, default=6.4, help="Senkung fuer den M3-Zylinderkopf")
    p.add_argument("--mutter-sw", type=float, default=6.0, help="Sechskanttasche: Schluesselweite (M3-Mutter 5,5)")
    p.add_argument("--klemm-sitz", type=float, default=5.5, help="Kopfauflage und Mutternauflage: Abstand von der Rohrmitte")
    p.add_argument("--raster", type=float, default=0.2)
    p.add_argument("--name", default="Halter")
    return p


# ---------------------------------------------------------------- 2D-Formen

def sd_rrect(y, z, hy, hz, r):
    qy = np.abs(y) - (hy - r)
    qz = np.abs(z) - (hz - r)
    return np.hypot(np.maximum(qy, 0), np.maximum(qz, 0)) + np.minimum(np.maximum(qy, qz), 0) - r


def sd_circle(y, z, cy, cz, r):
    return np.hypot(y - cy, z - cz) - r


def sd_capsule(y, z, a, b, r):
    """Abstand zum Langloch um die Strecke a-b mit Radius r."""
    ay, az = a
    by, bz = b
    dy, dz = by - ay, bz - az
    t = np.clip(((y - ay) * dy + (z - az) * dz) / (dy * dy + dz * dz), 0, 1)
    return np.hypot(y - (ay + t * dy), z - (az + t * dz)) - r


def sd_hex(y, z, cy, cz, sw):
    """Sechskant mit Schluesselweite sw, zwei Flaechen parallel zu y."""
    py, pz = np.abs(y - cy), np.abs(z - cz)
    return np.maximum(pz, 0.5 * pz + 0.8660254 * py) - sw / 2


class Halter:
    def __init__(self, a):
        self.a = a
        self.R = (a.rohr + a.rohr_luft) / 2            # Radius der Bohrung
        self.g = a.spalt / 2                           # Trennflaechen bei x = +-g
        self.kz = self.R + a.klemm_rand                # Hoehe der Klemmschrauben
        self.hy = a.breite / 2
        self.hz = self.kz + 5.5
        self.x_kopf = self.R + a.kopf_h                # Boden der Kopfsenkung (x)
        self.xf = self.x_kopf + a.auflage              # Vorderseite = Anlage der Greiferplatte
        self.xr = self.R + a.wand                      # Rueckseite der hinteren Haelfte
        c1, c2 = a.loch_min / 2, a.loch_max / 2
        self.slots = [((c1, 0), (c2, 0)), ((-c1, 0), (-c2, 0)), ((0, c1), (0, c2)), ((0, -c1), (0, -c2))]
        self.klemm = [(sy * a.klemm_y, sz * self.kz) for sy in (1, -1) for sz in (1, -1)]
        self.tasche = self.xf - a.klemm_sitz           # Tiefe der Mutterntasche ab Vorderseite
        self.senkung = self.xr - a.klemm_sitz          # Tiefe der Kopfsenkung ab Rueckseite

    def bore(self, z):
        return np.maximum(self.g, np.sqrt(np.maximum(self.R ** 2 - z ** 2, 0)))

    # jede Haelfte: f(y,z) < 0 = Material, unten(y,z) / oben(y,z) = Dicke ab Druckbett
    def vorn(self):
        a = self.a

        def f(y, z):
            v = sd_rrect(y, z, self.hy, self.hz, a.ecke)
            for s in self.slots:
                v = np.maximum(v, -sd_capsule(y, z, s[0], s[1], a.loch_d / 2))
            for cy, cz in self.klemm:
                v = np.maximum(v, -sd_circle(y, z, cy, cz, a.klemm_d / 2))
            return v

        def oben(y, z):
            h = self.xf - self.bore(z)
            for s in self.slots:
                h = np.where(sd_capsule(y, z, s[0], s[1], a.kopf_d / 2) < 0, np.minimum(h, a.auflage), h)
            return h

        def unten(y, z):
            h = np.zeros_like(y)
            for cy, cz in self.klemm:
                h = np.where(sd_hex(y, z, cy, cz, a.mutter_sw) < 0, self.tasche, h)
            return h

        return f, unten, oben

    def hinten(self):
        a = self.a

        def f(y, z):
            v = sd_rrect(y, z, self.hy, self.hz, a.ecke)
            for cy, cz in self.klemm:
                v = np.maximum(v, -sd_circle(y, z, cy, cz, a.klemm_d / 2))
            return v

        def oben(y, z):
            return self.xr - self.bore(z)

        def unten(y, z):
            h = np.zeros_like(y)
            for cy, cz in self.klemm:
                h = np.where(sd_circle(y, z, cy, cz, a.klemm_kopf_d / 2) < 0, self.senkung, h)
            return h

        return f, unten, oben


# ---------------------------------------------------------------- Netz

def build_mesh(f, unten, oben, hy, hz, step):
    """Koerper zwischen unten(y,z) und oben(y,z) ueber dem Gebiet f < 0.

    Der Umriss entsteht per Marching Squares aus f, dadurch sind Kreise und
    Langloecher glatt. Liefert (Punkte, Dreiecke) mit gemeinsamen Punkten.
    """
    ny = int(np.ceil((2 * hy + 2 * step) / step))
    nz = int(np.ceil((2 * hz + 2 * step) / step))
    gy = -hy - step + step * np.arange(ny + 1)
    gz = -hz - step + step * np.arange(nz + 1)
    Y, Z = np.meshgrid(gy, gz, indexing="ij")
    F = f(Y, Z)
    F = np.where(F == 0, 1e-9, F)

    pts = {}
    plist = []

    def vid(y, z):
        key = (round(y * 1e5), round(z * 1e5))
        k = pts.get(key)
        if k is None:
            k = len(plist)
            pts[key] = k
            plist.append((y, z))
        return k

    def cross(i0, j0, i1, j1):
        f0, f1 = F[i0, j0], F[i1, j1]
        if (i0, j0) > (i1, j1):                        # unabhaengig von der Laufrichtung
            i0, j0, i1, j1, f0, f1 = i1, j1, i0, j0, f1, f0
        t = f0 / (f0 - f1)
        return vid(gy[i0] + t * (gy[i1] - gy[i0]), gz[j0] + t * (gz[j1] - gz[j0])), True

    faces = []       # Dreiecke der Deckflaeche (Punktnummern, gegen den Uhrzeigersinn in y,z)
    walls = []       # Randstrecken (a, b), Material links davon
    inside = F < 0
    for i in range(ny):
        for j in range(nz):
            corners = ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))
            ins = [inside[c] for c in corners]
            n_in = sum(ins)
            if n_in == 0:
                continue
            if n_in == 4:
                k = [vid(gy[c[0]], gz[c[1]]) for c in corners]
                faces.append((k[0], k[1], k[2]))
                faces.append((k[0], k[2], k[3]))
                continue
            if n_in == 2 and ins[0] == ins[2]:
                # Sattel: zwei getrennte Ecken, jede als eigenes Dreieck
                for q in range(4):
                    if ins[q]:
                        c, cn, cp = corners[q], corners[(q + 1) % 4], corners[(q - 1) % 4]
                        k0 = vid(gy[c[0]], gz[c[1]])
                        k1 = cross(*c, *cn)[0]
                        k2 = cross(*c, *cp)[0]
                        faces.append((k0, k1, k2))
                        walls.append((k1, k2))
                continue
            poly = []                                   # (Punkt, ist Schnittpunkt)
            for q in range(4):
                c, cn = corners[q], corners[(q + 1) % 4]
                if ins[q]:
                    poly.append((vid(gy[c[0]], gz[c[1]]), False))
                if ins[q] != ins[(q + 1) % 4]:
                    poly.append(cross(*c, *cn))
            for q in range(1, len(poly) - 1):
                faces.append((poly[0][0], poly[q][0], poly[q + 1][0]))
            for q in range(len(poly)):
                p0, p1 = poly[q], poly[(q + 1) % len(poly)]
                if p0[1] and p1[1]:
                    walls.append((p0[0], p1[0]))

    P = np.array(plist)
    n = len(P)
    lo = unten(P[:, 0], P[:, 1])
    hi = oben(P[:, 0], P[:, 1])
    V = np.vstack([np.column_stack([P, hi]), np.column_stack([P, lo])])
    faces = np.array([t for t in faces if len(set(t)) == 3])
    walls = np.array([w for w in walls if w[0] != w[1]])
    top = faces
    bottom = faces[:, ::-1] + n
    a, b = walls[:, 0], walls[:, 1]
    # Material liegt links von a->b, die Wand zeigt nach rechts
    side = np.vstack([np.column_stack([a, a + n, b + n]), np.column_stack([a, b + n, b])])
    T = np.vstack([top, bottom, side])
    return V, T, float((hi - lo).min())


def check(V, T):
    """(offene Kanten, mehrfach belegte Kanten, falsch orientierte Kanten, Volumen in mm3)."""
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
    nrm = (nrm / np.where(ln == 0, 1, ln)).astype("<f4")
    rec = np.zeros(len(tri), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = nrm, tri
    with open(path, "wb") as fh:
        fh.write(name.encode()[:80].ljust(80, b" "))
        fh.write(struct.pack("<I", len(tri)))
        fh.write(rec.tobytes())


def main():
    a = parser().parse_args()
    h = Halter(a)
    out = Path(__file__).resolve().parent
    report = []
    for part, (f, unten, oben) in (("Vorn", h.vorn()), ("Hinten", h.hinten())):
        V, T, dmin = build_mesh(f, unten, oben, h.hy, h.hz, a.raster)
        V[:, 0] -= V[:, 0].min()
        V[:, 1] -= V[:, 1].min()
        offen, mehrfach, orient, vol = check(V, T)
        path = out / f"{a.name}-{part}.stl"
        write_stl(path, V, T, f"{a.name}-{part}")
        ext = V.max(0) - V.min(0)
        report.append(f"{path.name}: {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm, {len(T)} Dreiecke, "
                      f"offene Kanten {offen}, mehrfache {mehrfach}, Orientierungsfehler {orient}, "
                      f"Volumen {vol / 1000:.1f} cm3, duennste Stelle {dmin:.1f} mm")
    print("\n".join(report))
    grip = 2 * a.klemm_sitz + 2.4
    print(f"Bohrung {2 * h.R:.1f} mm fuer Rohr {a.rohr:.1f} mm, Spalt {a.spalt:.1f} mm "
          f"(klemmt Rohre von etwa {2 * h.R - a.spalt + 0.4:.1f} bis {2 * h.R + 1.0:.1f} mm)")
    print(f"Greiferplatte liegt {h.xf:.1f} mm vor der Rohrmitte; Langloecher {a.loch_d:.1f} mm breit "
          f"fuer Mittenabstand {a.loch_min:.0f}-{a.loch_max:.0f} mm, {a.auflage:.1f} mm Material unter dem Kopf")
    print(f"Klemmschrauben M3 bei y = +-{a.klemm_y:.1f}, z = +-{h.kz:.1f}: Kopfsenkung {h.senkung:.1f} mm tief, "
          f"Mutterntasche {h.tasche:.1f} mm tief; Schraubenlaenge {np.ceil(grip):.0f} bis "
          f"{np.floor(2 * a.klemm_sitz + h.tasche - 1):.0f} mm")


if __name__ == "__main__":
    main()
