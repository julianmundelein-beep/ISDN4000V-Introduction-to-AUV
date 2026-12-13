#!/usr/bin/env python3
"""Anschraubbare Greifbacke fuer den Golfball (Final Demo, Task 2) als STL erzeugen.

Ersetzt den blauen Finger des Taobao-Greifers: Der Fuss steckt wie der Finger im
orangen Halter und wird mit den beiden aeusseren M3-Schrauben geklemmt. Darueber
umgreift ein C-foermiger Haken mit Kugelmulde den Ball von der Seite. Zwei
Backen (links/rechts) schliessen den Ball formschluessig ein, sobald die Halter
parallel stehen; ziehen nach hinten nimmt den Ball mit.

Der Fuss ist so dick wie der blaue Finger (18 mm, mit Luft), der Haken ist
dicker (24 mm), damit der Ball auch nach oben und unten sicher gehalten wird.
Eine Seite ist durchgehend flach: mit dieser Seite aufs Druckbett, keine
Stuetzen. Es entstehen zwei gespiegelte Teile (A und B); beide mit der flachen
Seite auf dieselbe Seite des Greifers einbauen.

Koordinaten (Parallelstellung des Greifers, Masse in mm):
    u = Abstand von der Mittelachse des Greifers (Ballmitte bei u = 0)
    z = nach vorn, gemessen ab dem Drehpunkt des Halters (innere untere Schraube)
    d = Dicke ab der flachen Seite (im Einsatz senkrecht)

    python make_backe.py                         Greifbacke-A.stl und Greifbacke-B.stl
    python make_backe.py --spiel 1.0 --name Greifbacke-weit

Masse vom 2026-12-05: Finger 18 mm dick, aeussere Loecher 21 mm ueber die
Aussenkanten (= 18 mm Mitte-Mitte), Lochmitte 5,5 mm unter der Halter-Oberkante.
"""
import argparse
import struct
from pathlib import Path

import numpy as np


def parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    # gemessen (Skizze 2026-12-05)
    p.add_argument("--spitzenabstand", type=float, default=58.0, help="Abstand der Finger-Mittellinien bei parallelen Haltern")
    p.add_argument("--fuss-breite", type=float, default=30.5, help="Breite des Fusses (Finger: 31, mit Luft)")
    p.add_argument("--dicke", type=float, default=17.6, help="Dicke des Fusses (Finger: 18, mit 0,4 Luft)")
    p.add_argument("--haken-dicke", type=float, default=24.0, help="Dicke im Bereich des Hakens")
    p.add_argument("--loch-aussen", type=float, default=18.0, help="Mittenabstand der beiden aeusseren Loecher")
    p.add_argument("--loch-d", type=float, default=3.6, help="Bohrung fuer M3 mit Luft")
    p.add_argument("--langloch", type=float, default=2.0, help="Langloch-Zugabe entlang u (gleicht Messfehler im Lochabstand aus)")
    p.add_argument("--loch-unter-oberkante", type=float, default=5.5, help="Lochmitte unter der Oberkante des Halters")
    p.add_argument("--fuss-unter-loch", type=float, default=5.0, help="Fuss reicht so weit unter die Lochmitte")
    p.add_argument("--halter-luft", type=float, default=1.5, help="Luft zwischen Halter-Oberkante und dem dickeren Teil")
    # aus den Fotos abgeleitet (nur fuer die Vorschau der Stellungen wichtig)
    p.add_argument("--drehpunkt-u", type=float, default=17.5, help="Drehpunkt des Halters: Abstand von der Mittelachse")
    p.add_argument("--halter-oben", type=float, default=19.5, help="Oberkante des Halters ueber dem Drehpunkt")
    p.add_argument("--winkel-offen", type=float, default=18.7)
    p.add_argument("--winkel-zu", type=float, default=-18.3)
    # Ball und Mulde
    p.add_argument("--ball", type=float, default=42.7)
    p.add_argument("--spiel", type=float, default=0.8, help="Luft zwischen Ball und Mulde (Radius)")
    p.add_argument("--umgriff", type=float, default=57.0, help="Haken umfasst den Ball bis zu diesem Winkel nach vorn und hinten")
    p.add_argument("--wand", type=float, default=5.0, help="Wandstaerke des Hakens")
    p.add_argument("--ball-abstand", type=float, default=5.0, help="Luft zwischen Ball und Oberkante des Halters")
    p.add_argument("--raster", type=float, default=0.2)
    p.add_argument("--name", default="Greifbacke")
    return p


class Jaw:
    def __init__(self, a):
        self.a = a
        self.R = a.ball / 2 + a.spiel
        self.R_out = self.R + a.wand
        self.zc = a.halter_oben + a.ball_abstand + self.R         # Ballmitte
        self.u_mid = a.spitzenabstand / 2                         # Mittellinie des Fusses
        self.z_hole = a.halter_oben - a.loch_unter_oberkante
        self.z_foot = self.z_hole - a.fuss_unter_loch
        self.phi = np.radians(a.umgriff)
        self.dc = a.haken_dicke / 2                               # Ballmitte ueber der flachen Seite

    def mask(self, u, z):
        a = self.a
        half = a.fuss_breite / 2
        r = np.hypot(u, z - self.zc)
        alpha = np.arctan2(z - self.zc, u)
        foot = (np.abs(u - self.u_mid) <= half) & (z >= self.z_foot) & (z <= a.halter_oben + 0.01)
        for sign in (-1, 1):
            hu = self.u_mid + sign * a.loch_aussen / 2
            du = np.clip(np.abs(u - hu) - a.langloch / 2, 0, None)
            foot &= np.hypot(du, z - self.z_hole) > a.loch_d / 2
        # Verbindung Fuss -> Haken: innen bis zur Hakenspitze, aussen schraeg zum Haken hin
        u_in = self.R * np.cos(self.phi)
        t = np.clip((z - a.halter_oben) / (self.zc - a.halter_oben), 0, 1)
        u_out = (self.u_mid + half) + t * (self.R_out - (self.u_mid + half))
        body = (z >= a.halter_oben) & (z <= self.zc) & (u >= u_in) & (u <= u_out)
        hook = (r <= self.R_out) & (np.abs(alpha) <= self.phi)
        mid_r = (self.R + self.R_out) / 2
        for sign in (-1, 1):                                       # runde Hakenspitzen
            cu, cz = mid_r * np.cos(self.phi), self.zc + sign * mid_r * np.sin(self.phi)
            hook |= np.hypot(u - cu, z - cz) <= a.wand / 2
        return foot | body | hook

    def height(self, u, z):
        """Dicke an der Stelle (u, z): Fuss duenn, Haken dick, dazwischen 45-Grad-Schraege."""
        a = self.a
        z1 = a.halter_oben + a.halter_luft
        return a.dicke + np.clip(z - z1, 0, a.haken_dicke - a.dicke)

    def cavity(self, u, z):
        """Kugelmulde: Hohlraum zwischen lo und hi (gleich, wo keine Mulde ist)."""
        g = np.sqrt(np.clip(self.R ** 2 - u ** 2 - (z - self.zc) ** 2, 0, None))
        return np.clip(self.dc - g, 0, None), np.minimum(self.dc + g, self.height(u, z)), g


def build_mesh(jaw, step):
    """Koerper: Unterseite d = 0, Oberseite d = height, dazwischen der Hohlraum der Mulde."""
    a = jaw.a
    us = np.arange(0.0, jaw.u_mid + a.fuss_breite / 2 + 1.0, step)
    zs = np.arange(jaw.z_foot - 1.0, jaw.zc + jaw.R_out + a.wand + 1.0, step)
    U, Z = np.meshgrid(us, zs, indexing="ij")
    inside = jaw.mask(U, Z)
    H = jaw.height(U, Z)
    lo, hi, g = jaw.cavity(U, Z)
    cell = inside[:-1, :-1] & inside[1:, :-1] & inside[1:, 1:] & inside[:-1, 1:]
    tris = []
    eps = 1e-9

    def pt(i, j, d):
        return np.stack([U[i, j], Z[i, j], d], axis=-1)

    def emit(nodes, heights, sel, flip):
        if not sel.any():
            return
        p = [pt(n[0][sel], n[1][sel], h[sel]) for n, h in zip(nodes, heights)]
        tris.append(np.stack([p[0], p[2], p[1]] if flip else p, 1))

    ci, cj = np.nonzero(cell)
    corners = [(ci, cj), (ci + 1, cj), (ci + 1, cj + 1), (ci, cj + 1)]
    for tri in ((0, 1, 2), (0, 2, 3)):
        n = [corners[k] for k in tri]
        gs = [g[i, j] for i, j in n]
        los = [lo[i, j] for i, j in n]
        his = [hi[i, j] for i, j in n]
        Hs = [H[i, j] for i, j in n]
        zero = [np.zeros_like(x) for x in gs]
        pocket = (gs[0] > eps) | (gs[1] > eps) | (gs[2] > eps)
        lower = ~((los[0] <= eps) & (los[1] <= eps) & (los[2] <= eps))       # Material unter der Mulde
        upper = ~((his[0] >= Hs[0] - eps) & (his[1] >= Hs[1] - eps) & (his[2] >= Hs[2] - eps))
        emit(n, zero, ~pocket | lower, True)                                 # Unterseite
        emit(n, Hs, ~pocket | upper, False)                                  # Oberseite
        emit(n, los, pocket & lower, False)                                  # Muldenflaeche unten
        emit(n, his, pocket & upper, True)                                   # Muldenflaeche oben

    pad = np.pad(cell, 1)

    def walls(solid_first, edge_a, edge_b):
        ia, ja = edge_a
        ib, jb = edge_b
        full = (g[ia, ja] <= eps) & (g[ib, jb] <= eps)
        zero = np.zeros(len(ia))
        # Rand mit Mulde: je ein Streifen unter und ueber dem Hohlraum
        for a0, b0, b1, a1 in ((zero, zero, lo[ib, jb], lo[ia, ja]), (hi[ia, ja], hi[ib, jb], H[ib, jb], H[ia, ja])):
            sel = ~full
            if not sel.any():
                continue
            quad = [pt(ia[sel], ja[sel], a0[sel]), pt(ib[sel], jb[sel], b0[sel]),
                    pt(ib[sel], jb[sel], b1[sel]), pt(ia[sel], ja[sel], a1[sel])]
            for t in (((0, 1, 2), (0, 2, 3)) if solid_first else ((0, 2, 1), (0, 3, 2))):
                tris.append(np.stack([quad[t[0]], quad[t[1]], quad[t[2]]], 1))
        # Rand ohne Mulde: volle Wand. Die Kanten an den Knoten sind auf Hoehe der Ballmitte
        # geteilt, damit sie zu benachbarten Streifen passen (sonst entstehen offene Kanten).
        sel = full
        if sel.any():
            ia, ja, ib, jb = ia[sel], ja[sel], ib[sel], jb[sel]
            dc = np.full(len(ia), jaw.dc)
            z0 = np.zeros(len(ia))
            loop = [pt(ia, ja, z0), pt(ib, jb, z0), pt(ib, jb, dc), pt(ib, jb, H[ib, jb]),
                    pt(ia, ja, H[ia, ja]), pt(ia, ja, dc)]
            mid = (pt(ia, ja, dc) + pt(ib, jb, dc)) / 2
            for k in range(6):
                v, w = loop[k], loop[(k + 1) % 6]
                tris.append(np.stack([mid, v, w] if solid_first else [mid, w, v], 1))

    c = pad[1:-1, 1:-1]
    i, j = np.nonzero(c & ~pad[1:-1, :-2]);  walls(True, (i, j), (i + 1, j))
    i, j = np.nonzero(c & ~pad[1:-1, 2:]);   walls(False, (i, j + 1), (i + 1, j + 1))
    i, j = np.nonzero(c & ~pad[:-2, 1:-1]);  walls(False, (i, j), (i, j + 1))
    i, j = np.nonzero(c & ~pad[2:, 1:-1]);   walls(True, (i + 1, j), (i + 1, j + 1))

    t = np.concatenate(tris, axis=0)
    area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
    return t[area > 1e-9], (us, zs, inside)


def check(t):
    """Geschlossen (jede Kante genau zweimal) und Volumen."""
    keys = np.round(t.reshape(-1, 3) / 1e-4).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_inverse=True)
    f = idx.reshape(-1, 3)
    edges = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    volume = float(np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6.0)
    return int((counts != 2).sum()), volume


def write_stl(path, t):
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    data = np.zeros(len(t), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    data["n"], data["v"] = n, t
    with open(path, "wb") as handle:
        handle.write(b"Greifbacke ISDN4000V".ljust(80, b" "))
        handle.write(struct.pack("<I", len(t)))
        handle.write(data.tobytes())


def pose(jaw, u, z, deg, side):
    """Punkt der Backe bei Halterwinkel deg (positiv = offen); side = +1 rechts, -1 links."""
    th = np.radians(deg)
    du = u - jaw.a.drehpunkt_u
    return side * (jaw.a.drehpunkt_u + du * np.cos(th) + z * np.sin(th)), -du * np.sin(th) + z * np.cos(th)


def main():
    a = parser().parse_args()
    jaw = Jaw(a)
    t, grid = build_mesh(jaw, a.raster)
    bad, volume = check(t)
    here = Path(__file__).resolve().parent
    out = t.copy()                          # Druckkoordinaten: x = u, y = z, Hoehe = d
    out[..., 0] -= out[..., 0].min()
    out[..., 1] -= out[..., 1].min()
    size = out.reshape(-1, 3).max(axis=0)
    write_stl(here / f"{a.name}-A.stl", out)
    mirrored = out[:, ::-1, :].copy()       # spiegeln: x -> -x, Umlaufsinn umdrehen
    mirrored[..., 0] = size[0] - mirrored[..., 0]
    write_stl(here / f"{a.name}-B.stl", mirrored)
    bad_b, volume_b = check(mirrored)
    lip = a.ball / 2 - np.sqrt(max(jaw.R ** 2 - (a.haken_dicke / 2) ** 2, 0))
    print(f"{a.name}-A.stl / -B.stl: {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm, {len(t)} Dreiecke, "
          f"offene Kanten: {bad}/{bad_b}, Volumen {volume / 1000:.1f} / {volume_b / 1000:.1f} cm3")
    print(f"Fuss {a.fuss_breite:.1f} x {a.dicke:.1f} mm, Langloecher {a.loch_d:.1f} x {a.loch_d + a.langloch:.1f} mm "
          f"bei {a.loch_aussen:.0f} mm Abstand (passt fuer {a.loch_aussen - a.langloch:.0f}-{a.loch_aussen + a.langloch:.0f} mm)")
    print(f"Mulde: Durchmesser {2 * jaw.R:.1f} mm fuer Ball {a.ball:.1f} mm; Ball {jaw.zc - a.halter_oben - a.ball / 2:.1f} mm ueber der Halter-Oberkante")
    print(f"Halt nach oben/unten: Ball steht je Seite {lip:.1f} mm ueber die Oeffnung hinaus; "
          f"Ballmitte {jaw.dc:.1f} mm ueber der flachen Seite (Fussmitte {a.dicke / 2:.1f} mm)")
    tip_u, tip_z = jaw.R * np.cos(jaw.phi), jaw.zc + jaw.R * np.sin(jaw.phi)
    for label, deg in (("ganz offen", a.winkel_offen), ("parallel", 0.0)):
        u1, _ = pose(jaw, tip_u, tip_z, deg, 1)
        print(f"Oeffnung zwischen den vorderen Hakenspitzen, {label}: {2 * u1:.0f} mm")
    touch = np.degrees(np.arcsin(np.clip((tip_u - a.wand / 2) / tip_z, -1, 1)))
    print(f"ohne Ball beruehren sich die Hakenspitzen bei ca. {touch:.0f} Grad nach innen (ganz zu waere {abs(a.winkel_zu):.0f} Grad)")
    return jaw, grid


if __name__ == "__main__":
    main()
