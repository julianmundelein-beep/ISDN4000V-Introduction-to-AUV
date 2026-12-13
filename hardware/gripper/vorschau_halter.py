#!/usr/bin/env python3
"""Vorschau des Rohrhalters: Ansichten beider Haelften und Schnitt durch die Mitte."""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Rectangle

import make_halter as mh

a = mh.parser().parse_args()
h = mh.Halter(a)
s = 0.1
y = np.arange(-h.hy - 2, h.hy + 2 + s, s)
z = np.arange(-h.hz - 2, h.hz + 8 + s, s)
Y, Z = np.meshgrid(y, z, indexing="xy")
ext = [y[0], y[-1], z[0], z[-1]]

fig, ax = plt.subplots(1, 4, figsize=(19, 5.6))

f, unten, oben = h.vorn()
m = f(Y, Z) < 0
ax[0].imshow(np.where(m, oben(Y, Z), np.nan), origin="lower", extent=ext, cmap="viridis")
ax[0].set_title("Halter-Vorn, Rohrseite\n(Sattel, 4 Langlöcher mit Kopfsenkung)")
ax[1].imshow(np.where(m, -unten(Y, Z), np.nan), origin="lower", extent=ext, cmap="viridis")
ax[1].set_title("Halter-Vorn, Vorderseite\n(Mutterntaschen M3; Greiferplatte gestrichelt)")
ax[1].plot([-19.5, 19.5, 19.5, 10, 10, -10, -10, -19.5, -19.5],
           [-19.5, -19.5, 19.5, 19.5, 27.5, 27.5, 19.5, 19.5, -19.5], "r--", lw=1.2)
for c, col in ((11.75, "red"), (9.5, "orange")):
    for cy, cz in ((c, 0), (-c, 0), (0, c), (0, -c)):
        ax[1].add_patch(Circle((cy, cz), 2.0, fill=False, color=col, lw=1.2))
ax[1].text(0, -h.hz - 1.6, "rot: Löcher 23,5 mm (Foto), orange: 19 mm", ha="center", fontsize=8)

f, unten, oben = h.hinten()
m = f(Y, Z) < 0
ax[2].imshow(np.where(m, -unten(Y, Z), np.nan), origin="lower", extent=ext, cmap="viridis")
ax[2].set_title("Halter-Hinten, Rückseite\n(Kopfsenkungen M3)")
for k in range(3):
    ax[k].set_xlabel("y entlang des Rohrs [mm]")
    ax[k].set_ylabel("z [mm]")

# Schnitt x-z durch eine Klemmschraube (y = klemm_y) und durch die Mitte
c = ax[3]
zz = np.linspace(-h.hz, h.hz, 600)
b = h.bore(zz)
c.fill_betweenx(zz, b, h.xf, color="#f28e2b", alpha=0.85, label="Halter-Vorn")
c.fill_betweenx(zz, -h.xr, -b, color="#4e79a7", alpha=0.85, label="Halter-Hinten")
c.add_patch(Circle((0, 0), a.rohr / 2, fc="white", ec="gray", lw=1.5))
c.add_patch(Circle((0, 0), a.rohr / 2 - 2, fc="none", ec="gray", lw=0.8))
c.text(0, 0, f"Rohr\nØ{a.rohr:.0f}", ha="center", va="center", fontsize=8)
c.add_patch(Rectangle((h.xf, -19.5), 4.5, 47, fc="#ff7f0e", ec="k", alpha=0.5))
c.text(h.xf + 6, 8, "Greiferplatte", rotation=90, va="center", fontsize=8)
for sz in (1, -1):                                   # Klemmschraube M3
    zc = sz * h.kz
    c.add_patch(Rectangle((-a.klemm_sitz, zc - 1.5), 2 * a.klemm_sitz + 5, 3, fc="silver", ec="k", lw=0.6))
    c.add_patch(Rectangle((-a.klemm_sitz - 3, zc - 2.75), 3, 5.5, fc="silver", ec="k", lw=0.6))
    c.add_patch(Rectangle((a.klemm_sitz, zc - 2.75), 2.4, 5.5, fc="dimgray", ec="k", lw=0.6))
cm = 11.75                                            # Greiferschraube M4 oben
c.add_patch(Rectangle((h.x_kopf - 4, cm - 3.5), 4, 7, fc="gold", ec="k", lw=0.6))
c.add_patch(Rectangle((h.x_kopf, cm - 2), a.auflage + 4.5 + 4, 4, fc="gold", ec="k", lw=0.6))
c.add_patch(Rectangle((h.xf + 4.5, cm - 3.5), 3.2, 7, fc="goldenrod", ec="k", lw=0.6))
c.set_xlim(-h.xr - 4, h.xf + 16)
c.set_ylim(-h.hz - 4, h.hz + 9)
c.set_aspect("equal")
c.set_title("Schnitt (x nach vorn)\nsilber: Klemmschraube M3, gelb: Greiferschraube M4")
c.set_xlabel("x [mm]")
c.legend(loc="lower right", fontsize=8)
fig.tight_layout()
out = Path(__file__).resolve().parent / f"{a.name}-Vorschau.png"
fig.savefig(out, dpi=110)
print(out)
