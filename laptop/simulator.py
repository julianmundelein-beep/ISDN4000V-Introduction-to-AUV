#!/usr/bin/env python3
"""Fahrsimulator fuer das Final Demo: Becken nach dem Feldplan, Kamerabild, Punkte.

    python3.13 simulator.py                      # nur Simulation
    python3.13 simulator.py --rov 192.168.2.2    # das echte ROV faehrt mit (Thruster, Greifer)

Links das Kamerabild des ROV (mit Greifer und Ball wie auf dem echten Bild),
rechts die Karte von oben, Tiefe und Punktestand nach dem Project Plan.

Controller wie in joystick_pc.py (Logitech F310, Schalter hinten auf D):
    linker Stick   vor/zurueck, quer        rechter Stick  drehen, auf/ab
    Start / Back   ARMED / DISARMED         LB / RB        Tiefe / Kurs halten
    LT / RT        Greifer auf / zu (halten)
Tastatur (geht immer, auch ohne Controller):
    W S  vor/zurueck    A D  quer    Q E  drehen    R F  auf/ab    Umschalt = voller Schub
    G T  Greifer auf/zu    H J  Tiefe/Kurs halten    Enter / Leertaste  ARMED / DISARMED
    N  neuer Task Run    I  Greifhilfe an/aus    Pfeil hoch/runter  Kameraneigung    ESC  Ende

Die Welt (Masse, Regeln, Fahrphysik) steht in sim_world.py. Was der Plan nicht
nennt, ist dort als ANNAHME markiert, z. B. Wassertiefe und Geschwindigkeiten.
"""
import argparse
import math
import time
from typing import List, Optional, Sequence, Tuple

import os

import rov_foxglove
import sim_world as sw
from sim_autopilot import AUTO_KEYS, START_POSES, SimAutopilot
from joystick_pc import (AXIS_INVERT, AXIS_LT, AXIS_MAP, AXIS_RT, BUTTON_BACK, BUTTON_LB, BUTTON_LT,
                         BUTTON_RB, BUTTON_RT, BUTTON_START, DEADZONE, GRIPPER_CLOSED_US,
                         GRIPPER_OPEN_US, GRIPPER_OUTPUT, TCP_PORT, Gripper, PiLink,
                         control_payload, read_joystick, trigger_pressed)

import pygame   # joystick_pc hat schon geprueft, dass pygame da ist

WINDOW = (1280, 760)
VIEW = (800, 600)
SEND_PERIOD_S = 0.05        # 20 Hz an das echte ROV, wie joystick_pc.py
SESSION_S = 15 * 60         # Plan: 15 Minuten je Test Session
KEY_LEVEL = 600             # Schub der Tasten (Umschalt = 1000)

Colour = Tuple[int, int, int]
COL = {
    "rot": (214, 48, 49), "gruen": (39, 174, 96), "blau": (41, 128, 220), "gelb": (241, 196, 15),
    "orange": (243, 130, 32), "lila": (142, 68, 173), "weiss": (236, 240, 241), "schwarz": (28, 28, 32),
}
WATER: Colour = (22, 98, 122)
FLOOR: Colour = (88, 168, 200)
WALL: Colour = (70, 150, 190)
SURFACE: Colour = (160, 215, 228)
PANEL: Colour = (24, 28, 36)
TEXT: Colour = (225, 230, 235)
DIM: Colour = (140, 150, 160)
NEAR = 0.03


def shade(colour: Colour, factor: float) -> Colour:
    return (min(255, int(colour[0] * factor)), min(255, int(colour[1] * factor)),
            min(255, int(colour[2] * factor)))


# ---- Kamerabild ------------------------------------------------------------------
class View3D:
    """Zeichnet die Welt aus Sicht der ROV-Kamera (Maleralgorithmus, Dunst mit der Entfernung)."""

    def __init__(self, size: Tuple[int, int], depth: float, visibility: float) -> None:
        self.w, self.h = size
        self.cx, self.cy = self.w / 2.0, self.h / 2.0
        self.surface = pygame.Surface(size)
        self.visibility = max(0.5, visibility)
        self.depth = depth
        self.tiles = self._make_tiles(depth)
        self.marks = self._make_marks(depth)
        self.queue: list = []
        self.f = 1.0
        self.c = (0.0, 0.0, 0.0)
        self.axes = ((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0))

    # -- feste Geometrie ---------------------------------------------------------
    @staticmethod
    def _make_tiles(depth: float) -> list:
        tiles = []
        nx, ny, nz = 10, 5, 3
        dx, dy, dz = sw.POOL_X / nx, sw.POOL_Y / ny, depth / nz
        for i in range(nx):
            x0, x1 = i * dx, (i + 1) * dx
            for j in range(ny):
                y0, y1 = j * dy, (j + 1) * dy
                k = 1.0 if (i + j) % 2 == 0 else 0.93
                tiles.append((((x0, y0, depth), (x1, y0, depth), (x1, y1, depth), (x0, y1, depth)), shade(FLOOR, k)))
                tiles.append((((x0, y0, 0.0), (x1, y0, 0.0), (x1, y1, 0.0), (x0, y1, 0.0)), shade(SURFACE, k)))
            for n in range(nz):
                z0, z1 = n * dz, (n + 1) * dz
                k = 1.0 if (i + n) % 2 == 0 else 0.93
                for y in (0.0, sw.POOL_Y):
                    tiles.append((((x0, y, z0), (x1, y, z0), (x1, y, z1), (x0, y, z1)), shade(WALL, k)))
        for j in range(ny):
            y0, y1 = j * dy, (j + 1) * dy
            for n in range(nz):
                z0, z1 = n * dz, (n + 1) * dz
                k = 1.0 if (j + n) % 2 == 0 else 0.93
                for x in (0.0, sw.POOL_X):
                    tiles.append((((x, y0, z0), (x, y1, z0), (x, y1, z1), (x, y0, z1)), shade(WALL, k * 0.96)))
        return tiles

    @staticmethod
    def _make_marks(depth: float) -> list:
        """Flache Markierungen am Boden: gestreifte Quadrate und die Zielscheibe."""
        marks = []
        z = depth - 0.002
        half, width, seg = sw.SQUARE / 2.0, 0.04, 0.10
        for cx, cy, col_a, col_b in sw.SQUARES.values():
            for side in range(4):
                for n in range(5):
                    a, b = -half + n * seg, -half + (n + 1) * seg
                    colour = COL[col_a] if n % 2 == 0 else COL[col_b]
                    if side == 0:
                        quad = ((cx + a, cy - half), (cx + b, cy - half), (cx + b, cy - half + width), (cx + a, cy - half + width))
                    elif side == 1:
                        quad = ((cx + a, cy + half - width), (cx + b, cy + half - width), (cx + b, cy + half), (cx + a, cy + half))
                    elif side == 2:
                        quad = ((cx - half, cy + a), (cx - half + width, cy + a), (cx - half + width, cy + b), (cx - half, cy + b))
                    else:
                        quad = ((cx + half - width, cy + a), (cx + half, cy + a), (cx + half, cy + b), (cx + half - width, cy + b))
                    marks.append((tuple((x, y, z) for x, y in quad), colour, 0.0))
        tx, ty = sw.TARGET_POS
        for order, (name, radius) in enumerate(reversed(sw.TARGET_RADII)):      # rot, gelb, blau
            ring = tuple((tx + radius * math.cos(2 * math.pi * k / 24), ty + radius * math.sin(2 * math.pi * k / 24), z)
                         for k in range(24))
            marks.append((ring, COL[name], -0.001 * order))
        return marks

    # -- Projektion ------------------------------------------------------------------
    def begin(self, world: sw.World) -> None:
        self.f = self.cx / math.tan(world.hfov / 2.0)
        self.c, self.axes = world.camera_pose()
        self.queue = []
        self.surface.fill(WATER)

    def cam(self, p: Sequence[float]) -> Tuple[float, float, float]:
        c = self.c
        r, d, f = self.axes
        x, y, z = p[0] - c[0], p[1] - c[1], p[2] - c[2]
        return (x * r[0] + y * r[1] + z * r[2], x * d[0] + y * d[1] + z * d[2], x * f[0] + y * f[1] + z * f[2])

    def _px(self, p: Tuple[float, float, float]) -> Tuple[float, float]:
        s = self.f / p[2]
        return (self.cx + p[0] * s, self.cy + p[1] * s)

    @staticmethod
    def _limit(points: Sequence[Tuple[float, float]]) -> List[Tuple[float, float]]:
        """Sehr grosse Koordinaten (Kanten dicht an der Kamera) begrenzen, pygame mag sie nicht."""
        return [(max(-20000.0, min(20000.0, x)), max(-20000.0, min(20000.0, y))) for x, y in points]

    def fog(self, colour: Colour, dist: float) -> Colour:
        k = math.exp(-max(0.0, dist) / self.visibility)
        return (int(WATER[0] + (colour[0] - WATER[0]) * k), int(WATER[1] + (colour[1] - WATER[1]) * k),
                int(WATER[2] + (colour[2] - WATER[2]) * k))

    def poly(self, verts: Sequence[Sequence[float]], colour: Colour, bias: float = 0.0,
             depth: Optional[float] = None, outline: bool = False, fog: bool = True) -> None:
        pts = [self.cam(v) for v in verts]
        zs = [p[2] for p in pts]
        if max(zs) < NEAR:
            return
        if min(zs) < NEAR:
            clipped = []
            for i, a in enumerate(pts):
                b = pts[(i + 1) % len(pts)]
                if a[2] >= NEAR:
                    clipped.append(a)
                if (a[2] >= NEAR) != (b[2] >= NEAR):
                    t = (NEAR - a[2]) / (b[2] - a[2])
                    clipped.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), NEAR))
            pts = clipped
            if len(pts) < 3:
                return
        proj = [self._px(p) for p in pts]
        xs = [p[0] for p in proj]
        ys = [p[1] for p in proj]
        if max(xs) < 0 or min(xs) > self.w or max(ys) < 0 or min(ys) > self.h:
            return
        dist = sum(p[2] for p in pts) / len(pts) if depth is None else depth
        col = self.fog(colour, dist) if fog else colour
        line = self.fog(shade(colour, 0.86), dist) if outline else None
        self.queue.append((dist + bias, 0, col, self._limit(proj), line))

    def pipe(self, a: Sequence[float], b: Sequence[float], radius: float, colour: Colour) -> None:
        pa, pb = self.cam(a), self.cam(b)
        if pa[2] < NEAR and pb[2] < NEAR:
            return
        if pa[2] < NEAR or pb[2] < NEAR:
            t = (NEAR - pa[2]) / (pb[2] - pa[2])
            mid = (pa[0] + t * (pb[0] - pa[0]), pa[1] + t * (pb[1] - pa[1]), NEAR)
            if pa[2] < NEAR:
                pa = mid
            else:
                pb = mid
        (xa, ya), (xb, yb) = self._px(pa), self._px(pb)
        wa, wb = max(0.7, self.f * radius / pa[2]), max(0.7, self.f * radius / pb[2])
        length = math.hypot(xb - xa, yb - ya)
        if length < 1e-6:
            return
        nx, ny = -(yb - ya) / length, (xb - xa) / length
        quad = [(xa + nx * wa, ya + ny * wa), (xb + nx * wb, yb + ny * wb),
                (xb - nx * wb, yb - ny * wb), (xa - nx * wa, ya - ny * wa)]
        xs = [q[0] for q in quad]
        ys = [q[1] for q in quad]
        if max(xs) < 0 or min(xs) > self.w or max(ys) < 0 or min(ys) > self.h:
            return
        dist = (pa[2] + pb[2]) / 2.0
        self.queue.append((dist, 0, self.fog(colour, dist), self._limit(quad), None))

    def ball(self, center: Sequence[float], radius: float, colour: Colour, fog: bool = True) -> None:
        p = self.cam(center)
        if p[2] < NEAR + radius:
            return
        x, y = self._px(p)
        col = self.fog(colour, p[2]) if fog else colour
        self.queue.append((p[2], 1, col, (x, y, max(1.5, self.f * radius / p[2])), None))

    def ring(self, points: Sequence[Sequence[float]], colour: Colour, depth: float) -> None:
        pts = [self.cam(p) for p in points]
        segments = []
        for i, a in enumerate(pts):
            b = pts[(i + 1) % len(pts)]
            if a[2] >= NEAR and b[2] >= NEAR:
                segments.append(tuple(self._limit((self._px(a), self._px(b)))))
        if segments:
            self.queue.append((depth, 2, self.fog(colour, depth), segments, None))

    def flush(self) -> None:
        self.queue.sort(key=lambda item: -item[0])
        surface = self.surface
        for _, kind, colour, data, line in self.queue:
            if kind == 0:
                pygame.draw.polygon(surface, colour, data)
                if line is not None:
                    pygame.draw.polygon(surface, line, data, 1)
            elif kind == 1:
                x, y, r = data
                pygame.draw.circle(surface, colour, (x, y), r)
                if r > 3:
                    pygame.draw.circle(surface, shade(colour, 0.7), (x, y), r, 1)
                    pygame.draw.circle(surface, shade(colour, 1.18), (x - r * 0.3, y - r * 0.35), r * 0.28)
            else:
                for a, b in data:
                    pygame.draw.line(surface, colour, a, b, 2)
        self.queue = []

    # -- Szene -------------------------------------------------------------------
    def draw(self, world: sw.World) -> pygame.Surface:
        self.begin(world)
        depth = world.depth
        for verts, colour in self.tiles:
            self.poly(verts, colour, outline=True)
        self.flush()
        for verts, colour, bias in self.marks:
            self.poly(verts, colour, bias=bias)
        self.flush()

        # Tore
        for gate in sw.GATES:
            fx, fy = gate.forward
            for (px, py), name in ((gate.red, "rot"), (gate.green, "gruen")):
                for n in range(5):
                    colour = COL[name] if n % 2 == 0 else COL["schwarz"]
                    self.pipe((px, py, depth - 0.1 * n), (px, py, depth - 0.1 * (n + 1)), sw.POST_RADIUS, colour)
                self.pipe((px - fx * 0.12, py - fy * 0.12, depth - 0.012), (px + fx * 0.12, py + fy * 0.12, depth - 0.012),
                          sw.POST_RADIUS, COL["weiss"])
            self.pipe((gate.red[0], gate.red[1], depth - 0.014), (gate.green[0], gate.green[1], depth - 0.014),
                      sw.POST_RADIUS * 1.2, COL[gate.name])
        # Roter Balken hinter T2C, 20 cm ueber dem Boden
        qx, qy = sw.SQUARES["T2C"][0], sw.SQUARES["T2C"][1]
        bx = qx - sw.SQUARE / 2.0 + 0.02
        self.pipe((bx, qy - 0.25, depth - 0.20), (bx, qy + 0.25, depth - 0.20), 0.014, COL["rot"])
        for y in (qy - 0.25, qy + 0.25):
            self.pipe((bx, y, depth), (bx, y, depth - 0.20), 0.012, COL["weiss"])
        # Rack mit Baellen
        rx = sw.RACK_X + 0.06
        rz = depth - sw.RACK_HEIGHT
        self.pipe((rx, sw.RACK_YS[0] - 0.06, rz), (rx, sw.RACK_YS[-1] + 0.06, rz), 0.012, COL["lila"])
        for y in (sw.RACK_YS[0] - 0.06, sw.RACK_YS[-1] + 0.06):
            self.pipe((rx, y, depth), (rx, y, rz), 0.012, COL["weiss"])
        for y in sw.RACK_YS:
            self.pipe((rx, y, rz), (sw.RACK_X + 0.02, y, rz), 0.006, COL["lila"])
        for ball in world.balls:
            if not ball.held:
                self.ball((ball.x, ball.y, ball.z), sw.BALL_R, COL["gelb"])
        # Korbraender der Zielscheibe
        tx, ty = sw.TARGET_POS
        centre_depth = self.cam((tx, ty, depth))[2]
        for name, radius in sw.TARGET_RADII:
            pts = [(tx + radius * math.cos(2 * math.pi * k / 28), ty + radius * math.sin(2 * math.pi * k / 28), depth - 0.06)
                   for k in range(28)]
            self.ring(pts, shade(COL[name], 1.15), centre_depth)
        self._display(world)
        self.flush()
        self._gripper(world)
        self.flush()
        return self.surface

    def _display(self, world: sw.World) -> None:
        dx, dy, dz = world.display_center()
        base = self.cam((dx, dy, dz))[2]
        if base < NEAR:
            return

        def quad(x0: float, x1: float, z0: float, z1: float, y: float, colour: Colour, bias: float) -> None:
            self.poly(((x0, y, z0), (x1, y, z0), (x1, y, z1), (x0, y, z1)), colour, bias=bias, depth=base)

        quad(dx - 0.13, dx + 0.13, dz - 0.09, dz + 0.09, dy, (46, 50, 58), 0.004)       # Gehaeuse
        quad(dx - 0.075, dx + 0.075, dz - 0.04, dz + 0.04, dy, COL["weiss"], 0.003)     # Anzeige 15 x 8 cm
        tag = world.tag_now()
        if tag is None:
            return
        half = sw.TAG_SIZE / 2.0
        cell = sw.TAG_SIZE / 6.0
        quad(dx - half, dx + half, dz - half, dz + half, dy, (8, 8, 8), 0.002)
        for row, bits in enumerate(sw.aruco_cells(tag)):
            for col, bit in enumerate(bits):
                if bit:
                    x0 = dx - half + (col + 1) * cell
                    z0 = dz - half + (row + 1) * cell
                    quad(x0, x0 + cell, z0, z0 + cell, dy, (245, 245, 245), 0.001)

    def _gripper(self, world: sw.World) -> None:
        """Greifer vor der Kamera: orange Halterung, weisse Backen, gelber Ball."""
        ex, ey, ez = world.axes()
        gx, gy, gz = sw.GRAB_POINT

        def w(x: float, y: float, z: float) -> Tuple[float, float, float]:
            bx, by, bz = gx + x, gy + y, gz + z
            return (world.x + bx * ex[0] + by * ey[0] + bz * ez[0],
                    world.y + bx * ex[1] + by * ey[1] + bz * ez[1],
                    world.z + bx * ex[2] + by * ey[2] + bz * ez[2])

        top, bottom = -sw.JAW_HALF_H, sw.JAW_HALF_H
        orange = COL["orange"]
        # Halterung
        self.poly((w(-0.028, -0.055, -0.010), w(-0.028, 0.055, -0.010), w(-0.028, 0.055, 0.022), w(-0.028, -0.055, 0.022)),
                  shade(orange, 0.8), fog=False, depth=3.0)
        self.poly((w(-0.095, -0.055, -0.010), w(-0.028, -0.055, -0.010), w(-0.028, 0.055, -0.010), w(-0.095, 0.055, -0.010)),
                  orange, fog=False, depth=2.9)
        h = world.jaw_gap() / 2.0
        outline = ((-0.030, 0.024), (-0.008, h + 0.004), (0.018, h * 0.85 + 0.002), (0.034, h * 0.75),
                   (0.036, h * 0.75 + 0.011), (0.014, h + 0.024), (-0.012, h + 0.028), (-0.030, 0.046))
        white = (238, 238, 236)
        for sign in (-1.0, 1.0):
            pts = [(x, sign * y) for x, y in outline]
            for i in range(len(pts)):
                (x0, y0), (x1, y1) = pts[i], pts[(i + 1) % len(pts)]
                self.poly((w(x0, y0, top), w(x1, y1, top), w(x1, y1, bottom), w(x0, y0, bottom)),
                          shade(white, 0.78), fog=False, depth=2.0)
            self.poly([w(x, y, top) for x, y in pts], white, fog=False, depth=1.0)
        self.flush()
        if world.held is not None:
            self.ball((world.held.x, world.held.y, world.held.z), sw.BALL_R, COL["gelb"], fog=False)


# ---- Karte und Anzeigen ----------------------------------------------------------
def draw_map(screen: pygame.Surface, font: pygame.font.Font, world: sw.World, origin: Tuple[int, int], scale: float) -> None:
    ox, oy = origin

    def pt(x: float, y: float) -> Tuple[int, int]:
        return int(ox + x * scale), int(oy + y * scale)

    area = pygame.Rect(ox, oy, int(sw.POOL_X * scale), int(sw.POOL_Y * scale))
    pygame.draw.rect(screen, (58, 150, 182), area)
    screen.set_clip(area)
    for name, (cx, cy, col_a, _) in sw.SQUARES.items():
        half = sw.SQUARE / 2.0
        x0, y0 = pt(cx - half, cy - half)
        pygame.draw.rect(screen, COL[col_a], (x0, y0, int(sw.SQUARE * scale), int(sw.SQUARE * scale)), 2)
        label = font.render("Start" if name == "LA" else name.replace("T2AB", "T2A/B"), True, (235, 240, 245))
        screen.blit(label, (x0 + 4, y0 + 3))
    for name, radius in reversed(sw.TARGET_RADII):
        pygame.draw.circle(screen, COL[name], pt(*sw.TARGET_POS), int(radius * scale))
    for gate in sw.GATES:
        done = gate.name in world.gate_log
        pygame.draw.line(screen, COL[gate.name], pt(*gate.red), pt(*gate.green), 5 if done else 3)
        pygame.draw.circle(screen, COL["rot"], pt(*gate.red), 4)
        pygame.draw.circle(screen, COL["gruen"], pt(*gate.green), 4)
    dx, dy = sw.DISPLAY_POS
    pygame.draw.rect(screen, (30, 60, 150), (*pt(dx - 0.13, dy - 0.04), int(0.26 * scale), int(0.07 * scale)))
    pygame.draw.rect(screen, COL["lila"], (*pt(sw.RACK_X + 0.04, sw.RACK_YS[0] - 0.06), int(0.05 * scale),
                                           int((sw.RACK_YS[-1] - sw.RACK_YS[0] + 0.12) * scale)))
    qx, qy = sw.SQUARES["T2C"][0], sw.SQUARES["T2C"][1]
    pygame.draw.line(screen, COL["rot"], pt(qx - 0.23, qy - 0.25), pt(qx - 0.23, qy + 0.25), 3)
    for ball in world.balls:
        pygame.draw.circle(screen, (255, 235, 60), pt(ball.x, ball.y), 3)
        pygame.draw.circle(screen, (90, 80, 10), pt(ball.x, ball.y), 3, 1)
    # ROV mit Blickwinkel der Kamera
    c, s = math.cos(world.yaw), math.sin(world.yaw)
    corners = [pt(world.x + bx * c - by * s, world.y + bx * s + by * c)
               for bx, by in ((sw.ROV_HALF_L, sw.ROV_HALF_W), (sw.ROV_HALF_L, -sw.ROV_HALF_W),
                              (-sw.ROV_HALF_L, -sw.ROV_HALF_W), (-sw.ROV_HALF_L, sw.ROV_HALF_W))]
    nose = (world.x + sw.CAM_POS[0] * c, world.y + sw.CAM_POS[0] * s)
    for sign in (-1.0, 1.0):
        a = world.yaw + sign * world.hfov / 2.0
        pygame.draw.line(screen, (230, 240, 250), pt(*nose), pt(nose[0] + 0.7 * math.cos(a), nose[1] + 0.7 * math.sin(a)), 1)
    pygame.draw.polygon(screen, (250, 250, 250), corners)
    pygame.draw.polygon(screen, (20, 20, 24), corners, 2)
    grip = (world.x + sw.GRIP_TIP_X * c, world.y + sw.GRIP_TIP_X * s)
    pygame.draw.line(screen, COL["orange"], pt(world.x + sw.ROV_HALF_L * c, world.y + sw.ROV_HALF_L * s), pt(*grip), 4)
    screen.set_clip(None)
    pygame.draw.rect(screen, (200, 210, 220), area, 2)


def draw_depth(screen: pygame.Surface, font: pygame.font.Font, world: sw.World, rect: Tuple[int, int, int, int]) -> None:
    x, y, w, h = rect
    pygame.draw.rect(screen, (58, 150, 182), rect)
    k = h / world.depth
    gate_y = y + int((world.depth - sw.GATE_HEIGHT) * k)
    pygame.draw.line(screen, (240, 240, 240), (x, gate_y), (x + w, gate_y), 1)
    top = y + int((world.z - sw.ROV_HALF_H) * k)
    pygame.draw.rect(screen, (250, 250, 250), (x + 5, top, w - 10, int(2 * sw.ROV_HALF_H * k)))
    if world.hold_depth is not None:
        hy = y + int(world.hold_depth * k)
        pygame.draw.line(screen, COL["orange"], (x - 4, hy), (x + w + 4, hy), 2)
    pygame.draw.rect(screen, (200, 210, 220), rect, 2)
    screen.blit(font.render("0 m", True, DIM), (x + w + 8, y - 6))
    screen.blit(font.render("Torhoehe", True, DIM), (x + w + 8, gate_y - 8))
    screen.blit(font.render(f"{world.depth:.1f} m", True, DIM), (x + w + 8, y + h - 10))


def fmt(points: float) -> str:
    return f"{points:.1f}".replace(".", ",")


class Simulator:
    """Fenster, Eingaben und optional die Verbindung zum echten ROV."""

    def __init__(self, screen: pygame.Surface, world: sw.World, gripper: Gripper,
                 link: Optional[PiLink] = None, visibility: float = 5.0, key_level: int = KEY_LEVEL) -> None:
        self.screen = screen
        self.world = world
        self.gripper = gripper
        self.link = link
        self.key_level = key_level
        self.view = View3D(VIEW, world.depth, visibility)
        self.font = pygame.font.SysFont("menlo,dejavusansmono,couriernew", 14)
        self.big = pygame.font.SysFont("menlo,dejavusansmono,couriernew", 26, bold=True)
        self.armed = False
        self.help_on = True
        self.joystick: Optional[pygame.joystick.Joystick] = None
        self.control = (0, 0, 0, 0)
        self.rov_seen = 0.0
        self._next_send = 0.0
        self.autopilot = SimAutopilot(world, gripper)
        self.clock = time.monotonic          # Tests setzen hier eine eigene Uhr
        self._auto_servo: Optional[int] = None
        self.camera_view: Optional[pygame.Surface] = None   # letztes Kamerabild (fuer Foxglove)

    # -- Eingaben ----------------------------------------------------------------
    def attach_joystick(self, index: int = 0) -> None:
        if pygame.joystick.get_count() > index:
            self.joystick = pygame.joystick.Joystick(index)
            self.joystick.init()
            self.world.note(f"Controller: {self.joystick.get_name()}")

    def handle_event(self, event: pygame.event.Event) -> bool:
        """Verarbeitet ein Ereignis. False = Programm beenden."""
        world = self.world
        if event.type == pygame.QUIT:
            return False
        if event.type == pygame.JOYDEVICEADDED and self.joystick is None:
            self.attach_joystick(0)
        elif event.type == pygame.JOYDEVICEREMOVED:
            self.joystick = None
            self.set_armed(False)
            world.note("Controller getrennt: DISARMED")
        elif event.type == pygame.JOYBUTTONDOWN:
            if event.button == BUTTON_START:
                self.set_armed(True)
            elif event.button == BUTTON_BACK:
                self.set_armed(False)
            elif event.button == BUTTON_LB:
                self.toggle_hold("depth")
            elif event.button == BUTTON_RB:
                self.toggle_hold("yaw")
        elif event.type == pygame.KEYDOWN:
            if event.key == pygame.K_ESCAPE:
                return False
            if event.key == pygame.K_RETURN:
                self.set_armed(True)
            elif event.key == pygame.K_SPACE:
                self.set_armed(False)
            elif event.key == pygame.K_h:
                self.toggle_hold("depth")
            elif event.key == pygame.K_j:
                self.toggle_hold("yaw")
            elif event.key == pygame.K_n:
                if self.autopilot.active:
                    self.autopilot.auto.stop("Automatik aus (neuer Run)")
                world.reset_run()
            elif getattr(event, "unicode", "") in AUTO_KEYS:
                world.note(self.autopilot.toggle(event.unicode, self.clock(), self.armed))
            elif pygame.K_F1 <= event.key <= pygame.K_F6:
                world.note(self.autopilot.place(str(event.key - pygame.K_F1 + 1)))
            elif event.key in (pygame.K_F7, pygame.K_F8, pygame.K_F9):
                world.note(self.autopilot.place({pygame.K_F7: "b", pygame.K_F8: "v", pygame.K_F9: "0"}[event.key]))
            elif event.key == pygame.K_i:
                self.help_on = not self.help_on
            elif event.key in (pygame.K_UP, pygame.K_DOWN):
                step = math.radians(-2.0 if event.key == pygame.K_UP else 2.0)
                world.cam_tilt = sw.clamp(world.cam_tilt + step, 0.0, math.radians(70.0))
        return True

    def set_armed(self, armed: bool) -> None:
        if armed == self.armed:
            return
        self.armed = armed
        if not armed:
            self.world.holds_off()
        self.world.note("ARMED" if armed else "DISARMED (Thruster aus, Halten aus)")

    def toggle_hold(self, which: str) -> None:
        if not self.armed:
            self.world.note("Halten geht nur ARMED (Start oder Enter)")
        elif which == "depth":
            self.world.toggle_depth_hold()
        else:
            self.world.toggle_yaw_hold()

    def read_inputs(self) -> Tuple[Tuple[int, int, int, int], bool, bool]:
        keys = pygame.key.get_pressed()
        level = 1000 if (keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT]) else self.key_level
        values = [(int(keys[pygame.K_w]) - int(keys[pygame.K_s])) * level,
                  (int(keys[pygame.K_d]) - int(keys[pygame.K_a])) * level,
                  (int(keys[pygame.K_e]) - int(keys[pygame.K_q])) * level,
                  (int(keys[pygame.K_r]) - int(keys[pygame.K_f])) * level]
        opening, closing = bool(keys[pygame.K_g]), bool(keys[pygame.K_t])
        if self.joystick is not None:
            stick = read_joystick(self.joystick, AXIS_MAP, AXIS_INVERT, DEADZONE)
            values = [a + b for a, b in zip(values, stick)]
            opening = opening or trigger_pressed(self.joystick, BUTTON_LT, AXIS_LT)
            closing = closing or trigger_pressed(self.joystick, BUTTON_RT, AXIS_RT)
        control = tuple(int(sw.clamp(v, -1000, 1000)) for v in values)
        return control, opening, closing     # type: ignore[return-value]

    # -- ein Bild ------------------------------------------------------------------
    def frame(self, dt: float, control: Tuple[int, int, int, int], opening: bool, closing: bool,
              now: Optional[float] = None) -> None:
        now = self.clock() if now is None else now
        self.control = control if self.armed else (0, 0, 0, 0)
        servo = self.gripper.update(now, opening, closing)
        if self.autopilot.active:
            # dieselbe Automatik wie am echten ROV; Stick oder DISARM brechen ab
            self.control, message = self.autopilot.step(now, self.control, self.armed)
            if message:
                self.world.note(message)
            if self.autopilot.servo_us != self._auto_servo:
                self._auto_servo = self.autopilot.servo_us
                servo = f"SERVO,{self.gripper.output},{self._auto_servo}"
        grip_open = 1.0
        if self.gripper.us is not None and self.gripper.closed_us != self.gripper.open_us:
            grip_open = (self.gripper.closed_us - self.gripper.us) / (self.gripper.closed_us - self.gripper.open_us)
        steps = max(1, int(math.ceil(dt / 0.02)))
        for _ in range(steps):
            self.world.step(dt / steps, self.control, grip_open)
        if self.link is not None:
            if servo:
                self.link.send_line(servo + "\n")
            if now >= self._next_send:
                self._next_send = max(self._next_send + SEND_PERIOD_S, now)
                self.link.send_line(control_payload(self.armed, self.control))
            if self.link.read_lines():
                self.rov_seen = now

    def close(self) -> None:
        if self.link is not None:
            self.link.send_line("STOP\n")
            self.link.close()

    # -- Zeichnen ------------------------------------------------------------------
    def draw(self) -> None:
        screen, world, font = self.screen, self.world, self.font
        screen.fill(PANEL)
        self.camera_view = self.view.draw(world)
        screen.blit(self.camera_view, (0, 0))
        self._overlay()
        px = VIEW[0] + 20
        draw_map(screen, font, world, (px, 16), 118.0)
        draw_depth(screen, font, world, (px, 262, 34, 150))

        rest = max(0.0, SESSION_S - world.session_time)
        lines: List[Tuple[str, Colour]] = [
            (f"Session {int(rest) // 60:02d}:{int(rest) % 60:02d} uebrig   Task Run {world.run_number}",
             TEXT if rest > 60 else COL["rot"]),
            (f"Tiefe {world.z:4.2f} m  Kurs {math.degrees(world.yaw) % 360:3.0f}  "
             f"v {math.hypot(world.u, world.v):4.2f} m/s", TEXT),
            ("Halten: Tiefe " + ("aus" if world.hold_depth is None else f"{world.hold_depth:.2f} m")
             + "  Kurs " + ("aus" if world.hold_yaw is None else f"{math.degrees(world.hold_yaw) % 360:.0f}"), TEXT),
            (f"Kamera {math.degrees(world.cam_tilt):.0f} Grad geneigt, Winkel {math.degrees(world.hfov):.0f} Grad", DIM),
        ]
        for i, (text, colour) in enumerate(lines):
            screen.blit(font.render(text, True, colour), (px + 112, 262 + i * 19))
        grip = "offen" if self.gripper.us is None else f"{100 * (1 - world.grip_open):.0f} % zu"
        grip_text = f"Greifer: {grip}" + ("   BALL GEHALTEN" if world.held is not None else "")
        screen.blit(font.render(grip_text, True, COL["gelb"] if world.held is not None else TEXT), (px + 112, 262 + 4 * 19))
        if self.link is not None:
            alive = self.link.connected() and time.monotonic() - self.rov_seen < 2.0
            state = "faehrt mit" if alive else ("verbunden" if self.link.connected() else "nicht erreichbar")
            screen.blit(font.render(f"ROV {self.link.host}: {state}", True, COL["gruen"] if alive else COL["orange"]),
                        (px + 112, 262 + 5 * 19))

        # Punkte
        y = 430
        screen.blit(font.render("PUNKTE DIESES TASK RUNS (ohne Autonomie-Bonus)", True, DIM), (px, y))
        order = " ".join(str(t) for t in world.tags_in_order()) or "-"
        gates = " ".join(world.gate_log) or "-"
        rows = [
            (f"Task 1  {fmt(world.points_task1())} / 7" + ("" if world.cycle_start_seen else "   (Beginn der Folge noch nicht gesehen)"),
             f"Tags {len(world.tags_read)}/10: {order}"),
            (f"Task 2  {fmt(world.points_task2())} / 6,5",
             f"Greifen {fmt(world.pickup)}  Transit {fmt(world.transit)}  Ablegen {fmt(world.dropoff)}"),
            (f"Task 3  {fmt(world.points_task3())} / 6",
             f"Tore: {gates}" + ("  Reihenfolge ok" if world.gate_log == sw.GATE_ORDER else "")
             + ("  Stop ok" if world.clean_stop else "")),
            (f"Summe   {fmt(world.total())} / 19,5", f"bester Run bisher: {fmt(max(world.best_total, world.total()))}"),
        ]
        for i, (head, detail) in enumerate(rows):
            screen.blit(font.render(head, True, TEXT), (px, y + 22 + i * 38))
            screen.blit(font.render(detail, True, DIM), (px + 14, y + 39 + i * 38))

        # Meldungen und Tasten
        pygame.draw.line(screen, (60, 66, 78), (0, VIEW[1]), (WINDOW[0], VIEW[1]), 1)
        for i, (stamp, text) in enumerate(world.events[-4:]):
            age = world.session_time - stamp
            screen.blit(font.render(f"{int(stamp) // 60:02d}:{int(stamp) % 60:02d}  {text}", True,
                                    TEXT if age < 6 else DIM), (14, VIEW[1] + 10 + i * 19))
        hints = ["Sticks/WASD QE RF fahren  Start/Enter ARMED  Back/Leertaste DISARMED",
                 "LT/G Greifer auf  RT/T Greifer zu  LB/H Tiefe halten  RB/J Kurs halten",
                 "N neuer Run  I Hilfe an/aus  Pfeil hoch/runter Kameraneigung  ESC Ende",
                 "AUTOMATIK 1 Tags  2 Ball  3 Transit  4 Ablegen  5 Tor 1  6 Anfahrt+Tags   F1-F6 Startlage",
                 "NACH BILD  B Ablegen  V Tor  0 Kette (Startlage: F7 Ablegen, F8 Tor, F9 Kette)"]
        for i, text in enumerate(hints):
            screen.blit(font.render(text, True, DIM), (14, VIEW[1] + 92 + i * 16))
        gx = 660
        screen.blit(font.render("NAECHSTER SCHRITT (Reihenfolge der Aufgaben ist frei)", True, DIM), (gx, VIEW[1] + 10))
        for i, text in enumerate(world.guide()):
            done = "fertig" in text
            screen.blit(font.render(text, True, COL["gruen"] if done else TEXT), (gx, VIEW[1] + 31 + i * 19))
        screen.blit(font.render(self.controller_text(), True, DIM), (gx, WINDOW[1] - 24))

    def controller_text(self) -> str:
        """Name des Controllers und was gerade gedrueckt ist (zum Pruefen der Belegung)."""
        joy = self.joystick
        if joy is None:
            return "kein Controller (Tastatur)"
        buttons = [str(b) for b in range(joy.get_numbuttons()) if joy.get_button(b)]
        axes = [f"{a}:{joy.get_axis(a):+.1f}" for a in range(joy.get_numaxes()) if abs(joy.get_axis(a)) > 0.5]
        return f"{joy.get_name()[:26]}  Tasten: {','.join(buttons) or '-'}  Achsen: {' '.join(axes) or '-'}"

    def _overlay(self) -> None:
        screen, world = self.screen, self.world
        state = self.big.render("ARMED" if self.armed else "DISARMED  (Start oder Enter)", True,
                                COL["gruen"] if self.armed else COL["orange"])
        screen.blit(state, (14, 10))
        auto_text = self.autopilot.status()
        if auto_text:
            label = self.font.render(auto_text, True, COL["gelb"] if self.autopilot.active else TEXT)
            box = pygame.Surface((label.get_width() + 16, label.get_height() + 8), pygame.SRCALPHA)
            box.fill((0, 0, 0, 150))
            screen.blit(box, (6, 62))
            screen.blit(label, (14, 66))
        if world.tag_in_view:
            tag = world.tag_now()
            text = "weisser Schirm" if tag is None else f"Tag {tag}"
            screen.blit(self.font.render(f"lesbar: {text} ({world.tag_px:.0f} px)", True, COL["gruen"]), (14, 46))
        elif world.tag_px >= 8 and world.in_square("T1", 0.6):
            screen.blit(self.font.render(f"Tag zu klein oder zu schraeg ({world.tag_px:.0f} px, noetig {sw.TAG_MIN_PX:.0f})",
                                         True, COL["orange"]), (14, 46))
        if self.help_on and world.held is None and not world.run_over:
            offset = world.grab_offset()
            if offset is not None and max(abs(v) for v in offset) < 0.35:
                fwd, lat, ver = (v * 100 for v in offset)
                if not world.in_grab_zone(offset):
                    text, colour = (f"Ball: {abs(fwd):.0f} cm {'weiter vorn' if fwd > 0 else 'zu weit hinten'}, "
                                    f"{abs(lat):.0f} cm {'rechts' if lat > 0 else 'links'}, "
                                    f"{abs(ver):.0f} cm {'tiefer' if ver > 0 else 'hoeher'}"), TEXT
                elif world.jaw_gap() <= sw.GRAB_GAP:
                    text, colour = "Ball im Greifbereich, aber Greifer ist zu: erst oeffnen (LT / G)", COL["orange"]
                else:
                    text, colour = "Ball im Greifbereich: JETZT SCHLIESSEN (RT / T halten)", COL["gruen"]
                label = self.big.render(text, True, colour) if colour != TEXT else self.font.render(text, True, colour)
                box = pygame.Surface((label.get_width() + 24, label.get_height() + 12), pygame.SRCALPHA)
                box.fill((0, 0, 0, 150))
                x = (VIEW[0] - box.get_width()) // 2
                screen.blit(box, (x, 84))
                screen.blit(label, (x + 12, 90))
        if world.run_over:
            box = pygame.Surface((VIEW[0], 96), pygame.SRCALPHA)
            box.fill((0, 0, 0, 170))
            screen.blit(box, (0, VIEW[1] // 2 - 48))
            screen.blit(self.big.render(f"Task Run beendet: {world.run_over}", True, COL["rot"]), (60, VIEW[1] // 2 - 34))
            screen.blit(self.font.render(f"{fmt(world.total())} Punkte in diesem Run.   N = neuer Run (Start an der Oberflaeche)",
                                         True, TEXT), (60, VIEW[1] // 2 + 8))


def foxglove_events(sim: Simulator, fox: "rov_foxglove.FoxgloveLink") -> None:
    """Dienste aus der Foxglove-App behandeln wie die passenden Tasten."""
    world = sim.world
    for kind, value in fox.poll():
        if kind == "auto":
            if sim.autopilot.active:
                world.note("Foxglove: Automatik laeuft schon (erst rov/automatik_aus)")
            else:
                world.note(sim.autopilot.toggle(value, sim.clock(), sim.armed))
        elif kind == "auto_off":
            if sim.autopilot.active:
                sim.autopilot.auto.stop("Automatik aus (Foxglove)")
                world.note(sim.autopilot.auto.status)
        elif kind == "disarm":
            sim.set_armed(False)
        elif kind == "hold":
            sim.toggle_hold("depth" if value == "D" else "yaw")
        elif kind == "note":
            world.note(value)
        else:
            world.note(f"Foxglove: '{kind}' gibt es nur am echten ROV")


def foxglove_publish(sim: Simulator, fox: "rov_foxglove.FoxgloveLink", pilot: Tuple[int, int, int, int],
                     source: str, state: dict) -> None:
    """Zustand, Erkennungen, Meldungen und (mit 10 Hz) das Kamerabild an die Foxglove-App geben."""
    world, now = sim.world, sim.clock()
    sens = sim.autopilot.sens(time.monotonic())
    fox.publish(armed=sim.armed, connected=True, sens=sens, pilot=pilot, command=sim.control,
                auto=sim.autopilot.auto, auto_name=sim.autopilot.name if sim.autopilot.auto is not None else "",
                gripper_us=sim.gripper.us, gripper_open_us=sim.gripper.open_us,
                gripper_closed_us=sim.gripper.closed_us, pose=(world.x, world.y), source=source)
    fox.publish_vision(world.detections(), time.monotonic(), world.sequence_info(), {"fps": state.get("fps")})
    events, first = world.events, 0
    for index in range(len(events) - 1, -1, -1):       # neue Meldungen seit dem letzten Aufruf
        if events[index] is state.get("event"):
            first = index + 1
            break
    for _, text in events[first:]:
        fox.log(text)
    if events:
        state["event"] = events[-1]
    if sim.camera_view is not None and now - state.get("image", 0.0) >= 0.1:
        state["image"] = now
        fox.image_jpeg(rov_foxglove.surface_jpeg(sim.camera_view, (640, 480)))


def run(args: argparse.Namespace) -> None:
    pygame.init()
    pygame.joystick.init()
    screen = pygame.display.set_mode(WINDOW)
    pygame.display.set_caption("ISDN4000V Fahrsimulator - Final Demo")
    world = sw.World(depth=args.tiefe, seed=args.seed, disturbance=args.stoerung,
                     cam_tilt_deg=args.kamera_neigung, hfov_deg=args.bildwinkel, rules=not args.frei)
    gripper = Gripper(GRIPPER_OUTPUT, args.grip_open, args.grip_closed)
    link = PiLink(args.rov, args.tcp_port) if args.rov else None
    sim = Simulator(screen, world, gripper, link, visibility=args.sicht, key_level=args.level)
    sim.attach_joystick(args.joystick)
    if link is not None:
        world.note(f"Echtes ROV faehrt mit ({args.rov}): Haende weg von Propellern und Greifer")
    config_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "autonomie.json")
    fox = rov_foxglove.from_args(args.foxglove, config_path, args.foxglove_steuern, args.foxglove_mcap,
                                 args.foxglove_port)
    if fox is not None and not fox.active:
        world.note(fox.error)
        fox = None
    fox_state: dict = {}
    clock = pygame.time.Clock()
    running = True
    try:
        while running:
            dt = min(0.1, clock.tick(30) / 1000.0)
            for event in pygame.event.get():
                running = sim.handle_event(event) and running
            control, opening, closing = sim.read_inputs()
            pilot, source = control, ""
            if fox is not None:
                foxglove_events(sim, fox)
                drive = fox.drive()
                # Teleop-Panel faehrt nur, wenn ARMED ist und weder Stick noch Automatik fahren
                if drive and sim.armed and not any(control) and not sim.autopilot.active:
                    control, source = drive, "foxglove"
            sim.frame(dt, control, opening, closing)
            sim.draw()
            pygame.display.flip()
            if fox is not None:
                fox_state["fps"] = round(clock.get_fps(), 1)
                foxglove_publish(sim, fox, pilot, source, fox_state)
    finally:
        if fox is not None:
            fox.close()
        sim.close()
        pygame.quit()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Fahrsimulator fuer das Final Demo (Feld nach dem Project Plan).")
    parser.add_argument("--rov", default="", metavar="HOST",
                        help="Befehle zusaetzlich an das echte ROV schicken (Bridge auf dem Pi, z. B. 192.168.2.2)")
    parser.add_argument("--tcp-port", type=int, default=TCP_PORT)
    parser.add_argument("--joystick", type=int, default=0, help="Nummer des Controllers")
    parser.add_argument("--level", type=int, default=KEY_LEVEL, help="Schub der Tasten, 50..1000")
    parser.add_argument("--tiefe", type=float, default=sw.POOL_DEPTH, help="Wassertiefe in m (Annahme, steht nicht im Plan)")
    parser.add_argument("--kamera-neigung", type=float, default=sw.CAM_TILT_DEG, help="Neigung der Kamera nach unten in Grad")
    parser.add_argument("--bildwinkel", type=float, default=sw.CAM_HFOV_DEG,
                        help=f"waagerechter Bildwinkel in Grad ({sw.CAM_HFOV_DEG:.0f} unter Wasser, {sw.CAM_HFOV_AIR_DEG:.0f} an Luft)")
    parser.add_argument("--sicht", type=float, default=5.0, help="Sichtweite im Wasser in m")
    parser.add_argument("--stoerung", type=float, default=1.0, help="Stroemung und Unruhe, 0 = keine")
    parser.add_argument("--frei", action="store_true", help="freies Fahren: Auftauchen beendet den Run nicht")
    parser.add_argument("--seed", type=int, default=None, help="fester Zufall (Tag-Folge, Lage der Baelle)")
    parser.add_argument("--grip-open", type=int, default=GRIPPER_OPEN_US)
    parser.add_argument("--grip-closed", type=int, default=GRIPPER_CLOSED_US)
    parser.add_argument("--foxglove", action="store_true",
                        help="Daten an die Foxglove-App geben (ws://localhost:8770), siehe rov_foxglove.py")
    parser.add_argument("--foxglove-steuern", action="store_true",
                        help="zusaetzlich das Teleop-Panel der Foxglove-App fahren lassen (nur ARMED)")
    parser.add_argument("--foxglove-port", type=int, default=rov_foxglove.PORT,
                        help=f"Port fuer die Foxglove-App, default {rov_foxglove.PORT}")
    parser.add_argument("--foxglove-mcap", default="", metavar="DATEI",
                        help="alles zusaetzlich in eine MCAP-Datei schreiben (spaeter in Foxglove abspielbar)")
    args = parser.parse_args()
    args.level = int(sw.clamp(args.level, 50, 1000))
    return args


if __name__ == "__main__":
    run(parse_args())
