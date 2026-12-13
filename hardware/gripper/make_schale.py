#!/usr/bin/env python3
"""Greifer-Schale fuer den Golfball (Final Demo, Task 2) als STL erzeugen.

Idee: Die weichen Finger des Taobao-Greifers bleiben, auf die Innenseite jedes
Fingers kommt eine Schale mit kugelfoermiger Mulde. Zwei Schalen umschliessen
den Ball (Formschluss) - er kann nicht mehr herausrutschen, auch wenn die
Finger schraeg stehen. Befestigung mit zwei Kabelbindern je Schale: ueber die
flachen Laschen an beiden Enden und durch die Oeffnungen des Fingers.

    python make_schale.py                 Standardmasse -> Greifer-Schale.stl
    python make_schale.py --hoehe 22 --tiefe 11 --name Schale-v2

Drucken: flache Seite aufs Bett, Mulde nach oben, keine Stuetzen. 2x drucken.
Masse in mm. x = entlang des Fingers, y = quer (im Einsatz senkrecht),
z = vom Finger weg zum Ball.
"""
import argparse
import struct
from pathlib import Path

import numpy as np


def height_map(a, step):
    half_x = a.mulde_laenge / 2 + a.lasche
    xs = np.arange(-half_x, half_x + 1e-9, step)
    ys = np.arange(-a.hoehe / 2, a.hoehe / 2 + 1e-9, step)
    x, y = np.meshgrid(xs, ys, indexing="ij")
    radius = a.ball / 2 + a.spiel
    centre_z = a.dicke - a.tiefe + radius            # Kugelmittelpunkt ueber der Platte
    inside = radius ** 2 - x ** 2 - y ** 2
    pocket = centre_z - np.sqrt(np.clip(inside, 0, None))
    z = np.where(inside > 0, np.minimum(a.dicke, pocket), a.dicke)
    # kleine Fase am Muldenrand, damit der Ball beim Schliessen hineinfindet
    rim = np.sqrt(np.clip(x ** 2 + y ** 2, 0, None)) - np.sqrt(radius ** 2 - (radius - a.tiefe) ** 2)
    z = np.where((rim >= 0) & (rim < a.fase), np.minimum(z, a.dicke - (a.fase - rim)), z)
    # Laschen fuer die Kabelbinder, am Ende ein Wulst gegen Abrutschen
    ax = np.abs(x)
    lasche = ax > a.mulde_laenge / 2
    z = np.where(lasche, a.lasche_dicke, z)
    z = np.where(ax > half_x - a.wulst, a.lasche_dicke + a.wulst_hoehe, z)
    return xs, ys, z


def solid_from_height_map(xs, ys, z):
    """Geschlossener Koerper: Unterseite z=0, Oberseite z(x,y), senkrechte Waende."""
    nx, ny = len(xs), len(ys)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    top = np.stack([gx, gy, z], axis=-1).reshape(-1, 3)
    bottom = top.copy()
    bottom[:, 2] = 0.0
    verts = np.vstack([top, bottom])
    idx = np.arange(nx * ny).reshape(nx, ny)
    off = nx * ny
    a, b, c, d = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
    tris = [np.stack([a, b, c], 1), np.stack([a, c, d], 1),                       # oben
            np.stack([a + off, c + off, b + off], 1), np.stack([a + off, d + off, c + off], 1)]  # unten

    def wall(line, flip):
        p, q = line[:-1], line[1:]
        t1 = np.stack([p, p + off, q + off], 1)
        t2 = np.stack([p, q + off, q], 1)
        if flip:
            t1, t2 = t1[:, ::-1], t2[:, ::-1]
        tris.extend([t1, t2])

    wall(idx[:, 0], False)
    wall(idx[:, -1], True)
    wall(idx[0, :], True)
    wall(idx[-1, :], False)
    return verts, np.vstack(tris)


def check(verts, tris):
    edges = np.sort(np.vstack([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]]), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    v0, v1, v2 = verts[tris[:, 0]], verts[tris[:, 1]], verts[tris[:, 2]]
    volume = float(np.einsum("ij,ij->i", v0, np.cross(v1, v2)).sum() / 6.0)
    return bool((counts == 2).all()), volume


def write_stl(path, verts, tris):
    v0, v1, v2 = verts[tris[:, 0]], verts[tris[:, 1]], verts[tris[:, 2]]
    normals = np.cross(v1 - v0, v2 - v0)
    length = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, length, out=np.zeros_like(normals), where=length > 0)
    data = np.zeros(len(tris), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    data["n"] = normals
    data["v"] = np.stack([v0, v1, v2], axis=1)
    with open(path, "wb") as handle:
        handle.write(b"Greifer-Schale ISDN4000V".ljust(80, b" "))
        handle.write(struct.pack("<I", len(tris)))
        handle.write(data.tobytes())


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--ball", type=float, default=42.7, help="Balldurchmesser")
    p.add_argument("--spiel", type=float, default=0.6, help="Luft zwischen Ball und Mulde (Radius)")
    p.add_argument("--tiefe", type=float, default=10.0, help="Tiefe der Mulde")
    p.add_argument("--dicke", type=float, default=14.0, help="Gesamtdicke der Schale")
    p.add_argument("--mulde-laenge", type=float, default=42.0, help="Laenge des Mittelteils mit der Mulde")
    p.add_argument("--hoehe", type=float, default=26.0, help="Breite quer zum Finger (im Einsatz die Hoehe)")
    p.add_argument("--lasche", type=float, default=7.5, help="Laenge jeder Kabelbinder-Lasche")
    p.add_argument("--lasche-dicke", type=float, default=3.0)
    p.add_argument("--wulst", type=float, default=1.6, help="Breite des Endwulstes")
    p.add_argument("--wulst-hoehe", type=float, default=1.6)
    p.add_argument("--fase", type=float, default=1.0)
    p.add_argument("--raster", type=float, default=0.2, help="Aufloesung des Netzes")
    p.add_argument("--name", default="Greifer-Schale")
    a = p.parse_args()

    xs, ys, z = height_map(a, a.raster)
    verts, tris = solid_from_height_map(xs, ys, z)
    closed, volume = check(verts, tris)
    out = Path(__file__).resolve().parent / f"{a.name}.stl"
    write_stl(out, verts, tris)
    radius = a.ball / 2 + a.spiel
    wrap = np.degrees(np.arccos((radius - a.tiefe) / radius))
    gap = a.ball + 2 * (a.dicke - a.tiefe)
    print(f"{out.name}: {xs[-1] - xs[0]:.1f} x {ys[-1] - ys[0]:.1f} x {z.max():.1f} mm, "
          f"{len(tris)} Dreiecke, geschlossen: {'ja' if closed else 'NEIN'}, Volumen {volume / 1000:.1f} cm3")
    print(f"Mulde umfasst den Ball bis {wrap:.0f} Grad; Abstand der Finger-Innenseiten beim Greifen: {gap:.0f} mm; "
          f"dünnste Stelle unter der Mulde: {a.dicke - a.tiefe:.1f} mm")
    return verts, tris


if __name__ == "__main__":
    main()
