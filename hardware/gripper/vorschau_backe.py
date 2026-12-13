#!/usr/bin/env python3
"""Vorschau der Greifbacken: Draufsicht in drei Stellungen und 3D-Ansicht einer Backe."""
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, PathPatch
from matplotlib.path import Path as MPath
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

import make_backe as mb

a = mb.parser().parse_args(sys.argv[1:])
jaw = mb.Jaw(a)
_, (us, zs, inside) = mb.build_mesh(jaw, 0.25)

# Schnitt in der Mittelebene (d = 0): dort ist die Kugelmulde am weitesten
UU, ZZ = np.meshgrid(us, zs, indexing="ij")
section = inside & (np.hypot(UU, ZZ - jaw.zc) >= jaw.R)
cs = plt.contour(us, zs, section.T.astype(float), levels=[0.5])
outline = [seg for seg in cs.allsegs[0]]
plt.close()

fig = plt.figure(figsize=(16, 5.2))
poses = [("von oben: ganz offen", a.winkel_offen, False), ("von oben: Ball gefasst (Halter parallel)", 0.0, True)]
for k, (title, deg, with_ball) in enumerate(poses):
    ax = fig.add_subplot(1, 4, k + 1)
    for side in (1, -1):
        holder = np.array([[jaw.u_mid - 15.5, a.halter_oben], [jaw.u_mid + 15.5, a.halter_oben],
                           [jaw.u_mid + 15.5, 4.0], [a.drehpunkt_u + 6, -5.0], [a.drehpunkt_u - 5, -5.0],
                           [jaw.u_mid - 15.5, 6.0]])
        hu, hz = mb.pose(jaw, holder[:, 0], holder[:, 1], deg, side)
        ax.fill(hu, hz, color="#f28c28", alpha=0.55, zorder=1)
        verts, codes = [], []
        for seg in outline:
            su, sz = mb.pose(jaw, seg[:, 0], seg[:, 1], deg, side)
            verts += list(zip(su, sz))
            codes += [MPath.MOVETO] + [MPath.LINETO] * (len(seg) - 2) + [MPath.CLOSEPOLY]
        ax.add_patch(PathPatch(MPath(verts, codes), facecolor="#2f6fb7", edgecolor="#17365c", lw=1.0, zorder=3))
        pu, pz = mb.pose(jaw, a.drehpunkt_u, 0.0, deg, side)
        ax.plot(pu, pz, "o", color="silver", mec="k", ms=7, zorder=4)
    ball = Circle((0, jaw.zc), a.ball / 2, facecolor="#ffd92f" if with_ball else "none",
                  edgecolor="#b38f00", lw=1.5, ls="-" if with_ball else "--", zorder=2)
    ax.add_patch(ball)
    if not with_ball and k == 0:
        ax.text(0, jaw.zc, "Ball", ha="center", va="center", color="#806600")
    ax.set_aspect("equal"); ax.set_xlim(-75, 75); ax.set_ylim(-10, 85)
    ax.set_title(title, fontsize=10); ax.set_xlabel("mm"); ax.grid(alpha=0.25)
    ax.axvline(0, color="gray", lw=0.5, ls=":")

# Schnitt quer durch die Ballmitte: zeigt, wie der Ball nach oben und unten gehalten wird
ax = fig.add_subplot(1, 4, 3)
uu = np.arange(0, 50, 0.1)
ok = jaw.mask(uu, np.full_like(uu, jaw.zc))
lo, hi, _ = jaw.cavity(uu, np.full_like(uu, jaw.zc))
Hh = jaw.height(uu, np.full_like(uu, jaw.zc))
for side in (1, -1):
    ax.fill_between(side * uu, 0, lo, where=ok, color="#2f6fb7")
    ax.fill_between(side * uu, hi, Hh, where=ok, color="#2f6fb7")
ax.add_patch(Circle((0, jaw.dc), a.ball / 2, facecolor="#ffd92f", edgecolor="#b38f00", lw=1.5))
ax.axhline(0, color="k", lw=0.8); ax.text(-48, -3.5, "flache Seite (Druckbett)", fontsize=8)
ax.set_aspect("equal"); ax.set_xlim(-50, 50); ax.set_ylim(-14, 40)
ax.set_title("Schnitt durch die Ballmitte (von vorn)", fontsize=10); ax.set_xlabel("mm"); ax.grid(alpha=0.25)

t, _ = mb.build_mesh(jaw, 0.6)
ax = fig.add_subplot(1, 4, 4, projection="3d")
n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); n /= np.linalg.norm(n, axis=1, keepdims=True)
shade = 0.35 + 0.65 * np.clip(n @ np.array([-0.45, -0.35, 0.82]), 0, 1)
ax.add_collection3d(Poly3DCollection(t, facecolors=np.outer(shade, [0.25, 0.5, 0.85]), edgecolors="none"))
ax.set_xlim(0, 62); ax.set_ylim(8, 70); ax.set_zlim(-19, 43); ax.set_box_aspect((1, 1, 1))
ax.view_init(34, -128); ax.set_title("eine Backe in Drucklage", fontsize=10)
ax.set_xlabel("u"); ax.set_ylabel("z"); ax.set_zlabel("Hoehe")
plt.tight_layout()
plt.savefig("Greifbacke-Vorschau.png", dpi=105)
print("ok")
