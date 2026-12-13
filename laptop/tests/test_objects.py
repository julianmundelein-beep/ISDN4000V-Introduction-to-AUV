#!/usr/bin/env python3
"""Automatik nach Kamerabild (rov_objects.py) im geschlossenen Kreis mit der Simulation pruefen.

    python3.13 tests/test_objects.py

Geprueft wird die Logik: grobe 3D-Lage aus der Objektgroesse, Ablegen ueber der
Scheibe, Tor-Durchfahrt, die Kette ueber alle Aufgaben. Die Objekte liefert hier
der Simulator aus der Geometrie. Ob die echte Erkennung (pool_detect.py) und die
Kamerawerte dazu passen, zeigt erst das Becken.
"""
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import sim_world as sw                                              # noqa: E402
import rov_objects as ro                                            # noqa: E402
from rov_autonomy import ManoeuvreConfig, Task1Config               # noqa: E402
from rov_telemetry import Sens                                      # noqa: E402
from sim_autopilot import START_POSES, SimAutopilot, sim_object_config   # noqa: E402

failures = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global failures
    if not ok:
        failures += 1
    print(("  ok      " if ok else "  FEHLER  ") + name + (f"  [{detail}]" if detail else ""))


def start(key: str, seed: int, scatter=(0.06, 0.06, 5.0)):
    rnd = random.Random(seed)
    world = sw.World(seed=seed)
    x, y, z, yaw = START_POSES[key]
    world.x, world.y, world.z = x + rnd.uniform(-scatter[0], scatter[0]), y + rnd.uniform(-scatter[1], scatter[1]), z
    world.yaw = math.radians(yaw + rnd.uniform(-scatter[2], scatter[2]))
    return world, SimAutopilot(world)


def hold_ball(world, pilot) -> None:
    ball = world.balls[1]
    ball.on_rack, ball.held = False, True
    world.held, world.grip_open = ball, 0.0
    pilot.servo_us = 1200


def drive(world, pilot, key: str, limit: float = 150.0, stick_at: float = -1.0) -> float:
    now = 0.0
    pilot.toggle(key, now)
    grip = 0.0 if pilot.servo_us == 1200 else 1.0
    while now < limit and pilot.active:
        now += 0.05
        stick = (300, 0, 0, 0) if 0.0 <= stick_at <= now else (0, 0, 0, 0)
        command, _ = pilot.step(now, stick)
        if pilot.servo_us is not None:
            grip = (1200 - pilot.servo_us) / 700.0
        for _ in range(3):
            world.step(0.05 / 3, command, grip)
    for _ in range(150):
        world.step(0.02, (0, 0, 0, 0), grip)
    return now


def main() -> int:
    print("Grobe 3D-Lage aus der Objektgroesse")
    world = sw.World(seed=1)
    world.x, world.y, world.z, world.yaw = 0.40, 1.75, 0.72, math.radians(-90.0)
    cfg = sim_object_config(world)
    objects = world.detections()["objects"]
    disc = next((o for o in objects if o["kind"] == "scheibe"), None)
    check("Simulator meldet die Scheibe im Bild", disc is not None, str([o["kind"] for o in objects]))
    if disc is not None:
        rel = ro.rel_position(disc, cfg)
        cam = world.camera_pose()[0]
        true_ahead = cam[1] - sw.TARGET_POS[1]
        true_right = sw.TARGET_POS[0] - cam[0]          # Bug zeigt nach -y: rechts ist -x ... siehe Vorzeichen unten
        true_down = world.depth - cam[2]
        check("Abstand nach vorn auf 10 % genau", abs(rel["vor"] - true_ahead) <= 0.1 * true_ahead,
              f"{rel['vor']:.2f} m statt {true_ahead:.2f} m")
        check("Hoehe ueber der Scheibe auf 5 cm genau", abs(rel["unten"] - true_down) <= 0.05,
              f"{rel['unten']:.2f} m statt {true_down:.2f} m")
        check("Seitenversatz auf 5 cm genau", abs(abs(rel["rechts"]) - abs(true_right)) <= 0.05,
              f"{rel['rechts']:+.2f} m, wahr {true_right:+.2f} m")
    world.x, world.y, world.z, world.yaw = 0.70, 1.50, 0.72, 0.0
    gate = next((o for o in world.detections()["objects"] if o["kind"] == "tor"), None)
    check("Simulator meldet das orange Tor von vorn (rot links)", gate is not None and gate["rot_links"]
          and gate["farbe"] == "orange", str(gate))
    if gate is not None:
        rel = ro.rel_position(gate, cfg)
        true_ahead = 1.81 - world.camera_pose()[0][0]
        check("Abstand zum Tor auf 10 % genau", abs(rel["vor"] - true_ahead) <= 0.1 * true_ahead,
              f"{rel['vor']:.2f} m statt {true_ahead:.2f} m")
    world.x, world.yaw = 2.90, math.pi
    gate = next((o for o in world.detections()["objects"] if o["kind"] == "tor" and o["farbe"] == "orange"), None)
    check("von hinten gesehen steht der rote Pfosten rechts", gate is not None and not gate["rot_links"], str(gate))
    check("ohne Groesse keine Lage", ro.rel_position({"kind": "scheibe", "cx": 1, "cy": 1, "w": 0}, cfg) is None)

    print("Ablegen nach Kamerabild (Start in T2C, versetzt und schraeg)")
    hits = done = 0
    longest = 0.0
    for seed in range(1, 9):
        world, pilot = start("b", seed)
        hold_ball(world, pilot)
        longest = max(longest, drive(world, pilot, "b"))
        done += pilot.auto.state == "FERTIG"
        hits += world.dropoff > 0 and world.held is None
    check("Ball liegt in mindestens 7 von 8 Laeufen auf der Scheibe", hits >= 7 and done >= 7,
          f"{hits} Treffer, {done} fertig, laengster Lauf {longest:.0f} s")
    world, pilot = start("b", 1)
    hold_ball(world, pilot)
    drive(world, pilot, "b", stick_at=1.5)
    check("Stick bricht ab, Ball bleibt im Greifer", not pilot.active and world.held is not None, pilot.auto.status)

    print("Transit und Ablegen nach Bild (Taste U: vor dem Rack, Bug zur Scheibenseite)")
    import sim_autopilot as sa
    plain = sa.sim_object_config

    def view_config(world):
        cfg = plain(world)
        cfg.transit_side_s, cfg.drop_view = 3.0, True       # loslassen, wenn die blaue Mitte aus dem Bild ist
        return cfg
    sa.sim_object_config = view_config
    hits = clean = 0
    for seed in range(1, 9):
        world, pilot = start("u", seed)
        hold_ball(world, pilot)
        drive(world, pilot, "u")
        hits += pilot.auto.state == "FERTIG" and world.dropoff > 0 and world.held is None
        clean += not world.run_over and world.gate_log == []
    sa.sim_object_config = plain
    check("Ball liegt in mindestens 7 von 8 Laeufen auf der Scheibe, kein Tor beruehrt", hits >= 7 and clean == 8,
          f"{hits} Treffer, {clean} ohne Tor")

    print("Scheibe nicht auffindbar")
    task = ro.DiscDrop(ro.ObjectConfig(), ManoeuvreConfig())
    sens = lambda t: Sens(depth=0.5, yaw=10.0, roll=0.0, pitch=0.0, stage6=True, hold_depth=0.5, hold_yaw=10.0, rx_time=t)  # noqa: E731
    lines = task.start(0.0, sens(0.0))
    t, states, backs = 0.0, set(), 0
    while t < 120.0 and task.active:
        t += 0.1
        control, more = task.step(t, sens(t), {"width": 640, "height": 480}, t, {})
        states.add(task.state)
        backs += control[0] < 0
    check("ohne Scheibe: setzt zurueck, sucht, gibt auf (kein Greifer-Befehl)",
          task.state == "AUS" and "nicht gefunden" in task.status and backs > 0 and "SUCHEN" in states,
          f"{task.status} nach {t:.0f} s, Zustaende {sorted(states)}")
    check("Start sendet Halten nur, wenn es fehlt", lines == [], str(lines))

    print("Tor nach Kamerabild (1,1 m vor dem orangen Tor, versetzt und schraeg)")
    hits = 0
    for seed in range(1, 9):
        world, pilot = start("v", seed)
        drive(world, pilot, "v")
        hits += pilot.auto.state == "FERTIG" and world.gate_log == ["orange"] and not world.run_over
    check("orangenes Tor in 8 von 8 Laeufen durchfahren", hits == 8, f"{hits}")
    world, pilot = start("v", 3)
    world.x, world.yaw = 2.95, math.pi                      # hinter dem Tor, Blick zurueck
    drive(world, pilot, "v", limit=60.0)
    check("Tor von hinten wird nicht angefahren", world.gate_log == [] and pilot.auto.state != "FERTIG",
          f"{pilot.auto.state}: {pilot.auto.status}")
    found = 0
    for x, y, yaw in ((0.7, 1.5, 180.0), (0.7, 1.5, 90.0), (0.9, 1.3, 150.0), (0.5, 0.9, 120.0)):
        world, pilot = start("v", 1, scatter=(0.0, 0.0, 0.0))
        world.x, world.y, world.yaw = x, y, math.radians(yaw)       # Bug zeigt vom Tor weg
        drive(world, pilot, "v")
        found += pilot.auto.state == "FERTIG" and world.gate_log == ["orange"] and not world.run_over
    check("Tor im Ruecken: Rundumsuche findet es und faehrt durch (4 Startlagen)", found == 4, f"{found}")
    gate = ro.GatePass(ro.ObjectConfig(), ManoeuvreConfig())
    edge = gate._pick([{"kind": "tor", "cx": 300.0, "cy": 200.0, "w": 40.0, "h": 200.0, "rot_links": True}])
    check("Tor fast von der Seite ist kein Ziel", edge is None, str(edge))
    picked = gate._pick([{"kind": "pfosten", "farbe": "rot", "x": 200.0, "y_top": 100.0, "y_bottom": 300.0, "h": 200.0}])
    check("ein roter Pfosten allein: Tormitte liegt rechts davon", picked is not None and picked["cx"] == 300.0
          and not picked["ganz"], str(picked))

    print("Kette: Tags, Ball, Transit, Ablegen, drei Tore (Becken der Skizze)")
    # Die Zwischenstrecken sind Zeitfahrten ohne Ortung; ihr Fehler waechst ueber die Kette. Erwartet wird
    # deshalb nicht jeder Lauf (Stand 11.12., Route ueber die Beckenmitte: 8 von 10 Startlagen bis zum Ende).
    # Der Transit-Punkt fehlt in der Wertung, weil diese Route nicht durch T2C fuehrt.
    full, points = 0, []
    for seed in range(1, 7):
        world, pilot = start("0", seed, scatter=(0.04, 0.04, 3.0))
        drive(world, pilot, "0", limit=500.0)
        full += pilot.auto.state == "FERTIG"
        points.append(world.total())
    check("Kette laeuft in mindestens 4 von 6 Laeufen bis zum Ende", full >= 4, f"{full} fertig, Punkte {points}")
    check("in der Haelfte der Laeufe mindestens 12 Punkte nach dem Plan", sorted(points)[3] >= 12.0, f"{points}")
    mission = ro.build_mission([], Task1Config(), ManoeuvreConfig(), ro.ObjectConfig())
    mission.start(0.0, sens(0.0))
    check("leere Kette startet nicht und sagt warum", not mission.active and "kette" in mission.status, mission.status)
    try:
        ro.build_mission([{"aufgabe": "fliegen"}], Task1Config(), ManoeuvreConfig(), ro.ObjectConfig())
        check("unbekannte Aufgabe wird abgelehnt", False)
    except ValueError as error:
        check("unbekannte Aufgabe wird abgelehnt", "fliegen" in str(error), str(error))

    print("Zwischenstrecke")
    leg = ro.Leg(ro.ObjectConfig(), ManoeuvreConfig(), heading=100.0, depth=0.0, metres=0.0)
    yaw, t, sets = 10.0, 0.0, []
    leg.start(0.0, sens(0.0))
    while t < 30.0 and leg.active:
        t += 0.1
        s = Sens(depth=0.5, yaw=yaw, roll=0.0, pitch=0.0, stage6=True, hold_depth=0.5, hold_yaw=yaw, rx_time=t)
        _, more = leg.step(t, s, {}, 0.0, {})
        for line in more:
            if line.startswith("HOLD,Y,1,"):
                sets.append(float(line.split(",")[3]))
        if sets:
            yaw += max(-4.0, min(4.0, ro.wrap(sets[-1] - yaw)))
    steps = [round(ro.wrap(b - a)) for a, b in zip([10.0] + sets, sets)]
    check("dreht in Schritten von hoechstens 30 Grad auf den Kurs", leg.state == "FERTIG" and sets and sets[-1] == 100.0
          and max(abs(v) for v in steps) <= 30, f"{sets}")

    print("ALLE OK" if failures == 0 else f"{failures} FEHLER")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
