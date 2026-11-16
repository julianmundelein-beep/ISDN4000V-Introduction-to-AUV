#!/usr/bin/env python3
"""Pruefung der Laptop-Seite ohne ROV: SENS-Auswertung, 3D-Quader und die
Task-1-Automatik in einer einfachen Bewegungssimulation.

Das Bewegungsmodell ist grob (Traegheit, Totzone der Thruster, Verzoegerung der
Bilderkennung, 1 s weisser Bildschirm je Zyklus). Es prueft Vorzeichen, Ablauf
und Stabilitaet ueber einen breiten Bereich von Schubstaerken - es ersetzt nicht
die Einstellung am Becken.

    python3.13 tests/test_pc_side.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from rov_telemetry import parse_sens, cuboid_faces, rotate, Sens   # noqa: E402
from rov_autonomy import Task1Autonomy, Task1Config                # noqa: E402

failures = 0


def check(name, ok, detail=""):
    global failures
    print(("OK     " if ok else "FEHLER ") + name + (f"  ({detail})" if detail else ""))
    failures += 0 if ok else 1


# ---- SENS-Zeilen ---------------------------------------------------------------
s5 = parse_sens("SENS depth=0.412m p=1053.4mbar T=27.1C | roll=1.0 pitch=-2.5 yaw=-133.0 deg"
                " | acc=0.10,-0.20,9.81 m/s2 | gyro=0.1,-0.2,10.2 dps")
s6 = parse_sens("SENS depth=0.800m p=1091.5mbar T=27.0C | roll=0.0 pitch=0.0 yaw=90.0 deg"
                " | acc=0.00,0.00,9.81 m/s2 | gyro=0.0,0.0,0.0 dps | hold=D:0.80,Y:off | u=-35,0")
none = parse_sens("SENS depth=n/a | imu=n/a")
check("Stage-5-Zeile", s5 and s5.depth == 0.412 and s5.pitch == -2.5 and s5.yaw == -133.0
      and s5.gyro == (0.1, -0.2, 10.2) and not s5.stage6)
check("Stage-6-Zeile", s6 and s6.stage6 and s6.hold_depth == 0.80 and s6.hold_yaw is None and s6.u_heave == -35)
check("Zeile ohne Sensoren", none is not None and none.depth is None and none.roll is None)
check("andere Zeilen werden ignoriert", parse_sens("OK STOP") is None)

# ---- 3D-Quader ---------------------------------------------------------------
x, y, z = rotate((1, 0, 0), 0, 0, 90)
check("Yaw +90 dreht die Nase nach rechts", abs(x) < 1e-9 and abs(y - 1) < 1e-9)
x, y, z = rotate((1, 0, 0), 0, 30, 0)
check("Pitch +30 hebt die Nase", z < -0.49)
faces = cuboid_faces(10, -5, 40, (200, 200), 60)
check("Quader hat 6 Flaechen mit je 4 Punkten", len(faces) == 6 and all(len(p) == 4 for p, _ in faces))


# ---- Task-1-Automatik in der Simulation ------------------------------------------
def simulate(x0, dz0, d0, yaw_err0, thrust=1.0, verbose=False):
    """ROV-Startlage relativ zum Display: x0 seitlich (m, + rechts), dz0 = Tag tiefer als ROV (m),
    d0 Abstand (m), yaw_err0 Kursfehler (Grad). Gibt Kennzahlen zurueck."""
    W, H, F = 640.0, 480.0, 620.0
    x, depth, d, yaw = x0, 1.0, d0, yaw_err0     # yaw = 0 heisst: genau aufs Display gerichtet
    z_tag = depth + dz0
    vx = vd = 0.0
    hold_d, hold_y = None, None
    auto = Task1Autonomy(Task1Config())
    dt, t = 0.05, 0.0
    queue = []          # verzoegerte Erkennungen
    det, det_time, seq_no = {}, 0.0, 0
    seen_s = 0.0
    lost_after_lock = 0
    locked = False
    sens = Sens(depth=depth, yaw=yaw, roll=0.0, pitch=0.0, stage6=True, rx_time=t)
    for cmd in auto.start(t, sens):
        if cmd == "HOLD,D,1": hold_d = depth
        if cmd == "HOLD,Y,1": hold_y = yaw
    max_cmd = 0
    while t < 150.0 and auto.state != "FERTIG" and auto.state != "AUS":
        # Bild erzeugen (15 Hz), 0.15 s verzoegert
        if int(t / dt) % 1 == 0 and int(t * 15) != int((t - dt) * 15):
            size = F * 0.08 / max(d, 0.15)
            cx = W / 2 + F * ((0.0 - x) / max(d, 0.15) - math.tan(math.radians(yaw)))
            cy = H / 2 + F * (z_tag - depth) / max(d, 0.15)
            white = (t % 11.0) < 1.0
            visible = size / 2 < cx < W - size / 2 and size / 2 < cy < H - size / 2 and 12 < size < 0.8 * H and not white
            seq_no += 1
            queue.append((t + 0.15, {"seq": seq_no, "width": W, "height": H,
                                     "aruco": [{"id": 7, "cx": cx, "cy": cy, "size": size}] if visible else []}))
            if visible:
                seen_s += 1 / 15.0
                locked = True
            elif locked and not white and auto.state == "HALTEN":
                lost_after_lock += 1
        while queue and queue[0][0] <= t:
            det, det_time = queue.pop(0)[1], t
        cycles = seen_s / 11.0
        sequence = {"cycles": cycles, "complete": cycles >= 2.2, "confident": [cycles >= 2.2] * 10,
                    "sequence": list(range(10)) if cycles >= 0.9 else [None] * 10}
        sens = Sens(depth=depth, yaw=yaw, roll=0.0, pitch=0.0, stage6=True, hold_depth=hold_d, hold_yaw=hold_y, rx_time=t)
        (surge, sway, yaw_cmd, heave), commands = auto.step(t, sens, det, det_time, sequence)
        max_cmd = max(max_cmd, abs(surge), abs(sway))
        for cmd in commands:
            parts = cmd.split(",")
            if parts[:2] == ["HOLD", "D"]: hold_d = float(parts[3]) if len(parts) > 3 else depth
            if parts[:2] == ["HOLD", "Y"]: hold_y = float(parts[3]) if len(parts) > 3 else yaw
        # Bewegung: Totzone 120, danach Geschwindigkeit proportional, Traegheit 0.9 s
        def speed(c):
            return 0.0 if abs(c) < 120 else thrust * 0.0011 * (abs(c) - 120) * (1 if c > 0 else -1)
        vx += (speed(sway) - vx) * dt / 0.9
        vd += (speed(surge) - vd) * dt / 0.9
        x += vx * dt
        d = max(0.15, d - vd * dt)
        if hold_d is not None:
            depth += max(-0.12, min(0.12, (hold_d - depth) / 1.0)) * dt
        if hold_y is not None:
            err = (hold_y - yaw + 180) % 360 - 180
            yaw += max(-30.0, min(30.0, err / 0.6)) * dt
        t += dt
        if verbose and int(t * 2) != int((t - dt) * 2):
            print(f"  t={t:5.1f} {auto.state:7s} x={x:+.2f} dz={z_tag - depth:+.2f} d={d:.2f} yaw={yaw:+5.1f} | {auto.status}")
    size = F * 0.08 / d
    # seitliche Ablage des Tags im Bild, in Metern (bei schraegem Blick zaehlt das Bild, nicht x)
    img_x = (0.0 - x) - d * math.tan(math.radians(yaw))
    return {"state": auto.state, "t": t, "x": img_x, "dz": z_tag - depth, "rel": size / W,
            "lost": lost_after_lock, "max_cmd": max_cmd, "yaw": yaw, "status": auto.status}


cases = [("nah, leicht versetzt", (-0.20, 0.10, 0.9, 0.0)),
         ("weit weg, stark versetzt", (0.45, -0.30, 1.8, 0.0)),
         ("zu nah", (0.10, 0.05, 0.25, 0.0)),
         ("Display nicht im Bild (Kurs 50 Grad daneben)", (0.0, 0.10, 1.2, 50.0)),
         ("Display nicht im Bild (Kurs -40 Grad daneben)", (0.2, -0.10, 1.4, -40.0))]
cfg = Task1Config()
for name, start in cases:
    for thrust in (0.5, 1.0, 2.0):
        r = simulate(*start, thrust=thrust)
        ok = (r["state"] == "FERTIG" and "FERTIG" in r["status"] and abs(r["x"]) < 0.15 and abs(r["dz"]) < 0.10
              and abs(r["rel"] / cfg.target_rel_size - 1) < 0.45 and r["lost"] <= 3 and r["max_cmd"] <= cfg.max_cmd)
        check(f"Automatik: {name}, Schub x{thrust}", ok,
              f"{r['t']:.0f} s, Blick {r['yaw']:+.0f} Grad, im Bild seitlich {r['x'] * 100:+.0f} cm, Hoehe {r['dz'] * 100:+.0f} cm, "
              f"Tag {r['rel'] * 100:.0f} % der Bildbreite, verloren {r['lost']}x, {r['state']}")

# Sicherheit: ohne Stage 6 startet die Automatik nicht; ohne Sensordaten schaltet sie ab
auto = Task1Autonomy()
check("Start ohne Stage 6 wird verweigert", auto.start(0.0, Sens(depth=1.0, yaw=0.0, stage6=False)) == [] and not auto.active)
auto = Task1Autonomy()
auto.start(0.0, Sens(depth=1.0, yaw=0.0, stage6=True, rx_time=0.0))
ctrl, _ = auto.step(5.0, Sens(depth=1.0, yaw=0.0, stage6=True, hold_depth=1.0, rx_time=0.0), {}, 0.0, {})
check("veraltete Sensordaten -> Automatik aus, Befehl null", not auto.active and ctrl == (0, 0, 0, 0))
auto = Task1Autonomy()
auto.start(0.0, Sens(depth=1.0, yaw=0.0, stage6=True, rx_time=0.0))
stale = {"seq": 1, "width": 640, "height": 480, "aruco": [{"id": 1, "cx": 100, "cy": 100, "size": 60}]}
ctrl, _ = auto.step(3.0, Sens(depth=1.0, yaw=0.0, stage6=True, hold_depth=1.0, rx_time=3.0), stale, 1.0, {})
check("veraltetes Kamerabild -> kein Fahrbefehl", ctrl == (0, 0, 0, 0))

print("ALLE OK" if failures == 0 else f"{failures} FEHLER")
sys.exit(failures)
