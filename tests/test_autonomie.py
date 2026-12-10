#!/usr/bin/env python3
"""Die Automatik aus rov_autonomy.py im geschlossenen Kreis mit der Simulation pruefen.

    python3.13 tests/test_autonomie.py

Jeder Ablauf startet achtmal aus einer leicht verschobenen Lage in seiner Task
Start Area, mit Stroemung. Das zeigt, ob die Logik traegt. Ob die Zahlen
(Geschwindigkeit, Bildwinkel, Anlaufschwelle) zum echten ROV passen, zeigt
erst das Becken.
"""
import json
import math
import os
import random
import sys
import tempfile
from pathlib import Path

os.environ["SDL_VIDEODRIVER"] = "dummy"
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import sim_world as sw                                    # noqa: E402
import rov_autonomy as ra                                 # noqa: E402
from rov_telemetry import Sens                            # noqa: E402
from sim_autopilot import START_POSES, SimAutopilot       # noqa: E402

RUNS = 8
failures = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global failures
    if not ok:
        failures += 1
    print(("  ok      " if ok else "  FEHLER  ") + name + (f"  [{detail}]" if detail else ""))


def start(key: str, seed: int, scatter=(0.04, 0.04, 0.04, 3.0), **kwargs):
    rnd = random.Random(seed)
    world = sw.World(seed=seed, **kwargs)
    x, y, z, yaw = START_POSES[key]
    world.x = x + rnd.uniform(-scatter[0], scatter[0])
    world.y = y + rnd.uniform(-scatter[1], scatter[1])
    world.z = z + rnd.uniform(-scatter[2], scatter[2])
    world.yaw = math.radians(yaw + rnd.uniform(-scatter[3], scatter[3]))
    return world, SimAutopilot(world)


def hold_ball(world: sw.World, pilot: SimAutopilot) -> None:
    ball = world.balls[1]
    ball.on_rack, ball.held = False, True
    world.held, world.grip_open = ball, 0.0
    pilot.servo_us = 1200


def drive(world: sw.World, pilot: SimAutopilot, key: str, limit: float = 150.0, stick_at: float = -1.0) -> float:
    """Automatik bis zum Ende laufen lassen. stick_at: ab dieser Zeit greift der Pilot ein."""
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
    print("Tor 1 (Task 3), Start in T3A")
    hits, ends = 0, []
    for seed in range(1, RUNS + 1):
        world, pilot = start("5", seed)
        drive(world, pilot, "5")
        hits += world.gate_log == ["lila"] and pilot.auto.state == "FERTIG"
        ends.append(world.x)
    check(f"lila Tor durchfahren in {RUNS} von {RUNS} Laeufen", hits == RUNS, f"{hits}, Halt bei x = {min(ends):.2f}..{max(ends):.2f} m")
    check("haelt vor dem orangen Tor an", max(ends) < 1.5)

    print("Ball greifen (Task 2), Start mit dem Bug in T2A/B")
    for tilt in (14.0, 20.0):
        hits, times = 0, []
        for seed in range(1, RUNS + 1):
            world, pilot = start("2", seed, cam_tilt_deg=tilt)
            times.append(drive(world, pilot, "2"))
            hits += world.held is not None and world.pickup == 1.5 and pilot.auto.state == "FERTIG"
        check(f"Ball vom Rack geholt, Kameraneigung {tilt:.0f} Grad", hits == RUNS, f"{hits} von {RUNS}, {max(times):.0f} s")
    world, pilot = start("2", 1)
    world.yaw = math.radians(180.0)                       # Rack im Ruecken: kein Ball im Bild
    drive(world, pilot, "2")
    check("ohne Ball im Bild: Abbruch, Greifer bleibt offen, ROV steht",
          pilot.auto.state == "AUS" and pilot.servo_us == 500 and abs(world.u) < 0.02, pilot.auto.status)

    print("Transit (Task 2), Start in T2A/B mit Ball")
    hits = 0
    for seed in range(1, RUNS + 1):
        world, pilot = start("3", seed)
        hold_ball(world, pilot)
        drive(world, pilot, "3")
        hits += world.in_square("T2C") and world.held is not None and not world.run_over
    check("steht mit Ball in T2C", hits == RUNS, f"{hits} von {RUNS}")

    print("Ablegen (Task 2), Start in T2C mit Ball")
    hits, points = 0, 0.0
    for seed in range(1, RUNS + 1):
        world, pilot = start("4", seed)
        hold_ball(world, pilot)
        drive(world, pilot, "4")
        hits += world.dropoff > 0 and world.held is None
        points += world.dropoff
    check("Ball liegt in einem Korb", hits == RUNS, f"{hits} von {RUNS}, im Mittel {points / RUNS:.1f} von 4 Punkten")

    print("Anfahrt und Tags lesen (Task 1), Start in der Startzone")
    hits, times, states = 0, [], set()
    for seed in range(1, RUNS + 1):
        world, pilot = start("6", seed, scatter=(0.08, 0.04, 0.03, 4.0))
        z0, yaw0 = world.z, math.degrees(world.yaw)
        now = 0.0
        pilot.toggle("6", now)
        turned = dived = None
        while now < 200.0 and pilot.active:
            now += 0.05
            command, _ = pilot.step(now, (0, 0, 0, 0))
            for _ in range(3):
                world.step(0.05 / 3, command, 1.0)
            states.add(pilot.auto.state)
            if pilot.auto.state != "ANFAHRT" and turned is None:
                turned = (math.degrees(world.yaw) - yaw0 + 180.0) % 360.0 - 180.0
                dived = world.z - z0
        times.append(now)
        hits += (pilot.auto.state == "FERTIG" and "10 von 10" in pilot.result()
                 and turned is not None and 35.0 <= turned <= 110.0 and 0.12 <= dived <= 0.28)
    check(f"aus der Startzone: 0,2 m tiefer, vor, nach rechts drehen bis das Display im Bild ist, alle 10 Tags in {RUNS} von {RUNS} Laeufen",
          hits == RUNS, f"{hits}, laengster Lauf {max(times):.0f} s")
    check("Zustaende ANFAHRT und HALTEN kommen vor", {"ANFAHRT", "HALTEN"} <= states, str(sorted(states)))
    world, pilot = start("6", 1)
    drive(world, pilot, "6", stick_at=2.0)
    check("Stick waehrend der Anfahrt bricht ab", pilot.auto.state == "AUS", pilot.auto.status)

    print("Tags lesen (Task 1), Start in T1")
    hits = 0
    for seed in range(1, RUNS + 1):
        world, pilot = start("1", seed, scatter=(0.08, 0.04, 0.06, 5.0))
        drive(world, pilot, "1", limit=200.0)
        hits += len(world.tags_read) == sw.TAG_COUNT and pilot.auto.state == "FERTIG"
    check("alle 10 Tags gelesen, Automatik meldet FERTIG", hits == RUNS, f"{hits} von {RUNS}")

    print("Sicherheit")
    world, pilot = start("5", 1)
    drive(world, pilot, "5", stick_at=1.5)
    check("Stickbewegung bricht die Automatik ab", pilot.auto.state == "AUS" and "Pilot" in pilot.auto.status, pilot.auto.status)
    cfg = ra.ManoeuvreConfig()
    for name, auto in (("Tor 1", ra.gate_run(cfg)), ("Ball greifen", ra.BallPickup(cfg))):
        check(f"{name}: Start ohne Stage 6 wird verweigert", auto.start(0.0, None) == [] and not auto.active, auto.status)
        sens = Sens(depth=0.5, yaw=0.0, stage6=True, rx_time=0.0)
        lines = auto.start(0.0, sens)
        check(f"{name}: Start schaltet Tiefe und Kurs halten ein", "HOLD,D,1" in lines and "HOLD,Y,1" in lines, str(lines))
        command, _ = auto.step(5.0, sens, {}, 0.0, {})    # Sensordaten 5 s alt
        check(f"{name}: veraltete Sensordaten -> aus, Befehl null", not auto.active and command == (0, 0, 0, 0), auto.status)
    auto = ra.gate_run(cfg)
    sens = Sens(depth=0.5, yaw=0.0, stage6=True, hold_depth=0.5, hold_yaw=0.0, rx_time=0.0)
    auto.start(0.0, sens)
    biggest = 0
    for i in range(1, 400):
        sens.rx_time = i * 0.05
        command, _ = auto.step(i * 0.05, sens, {}, 0.0, {})
        biggest = max(biggest, max(abs(v) for v in command))
    check("Fahrbefehle bleiben bei cmd", biggest == cfg.cmd and auto.state == "FERTIG", f"{biggest}")

    print("Ballwahl und Werte-Datei")
    det = {"width": 640, "height": 480, "balls": [{"x": 150, "y": 300, "r": 40}, {"x": 380, "y": 300, "r": 39},
                                                  {"x": 600, "y": 300, "r": 41}, {"x": 330, "y": 200, "r": 12}]}
    check("waehlt den nahen Ball vor dem Greifer, nicht den groessten am Rand", ra.pick_ball(det, cfg)["x"] == 380)
    check("seitlich blockiert: nimmt den Nachbarn auf der anderen Seite", ra.pick_ball(det, cfg, avoid=1)["x"] == 150)
    check("alter Kamera-Server (nur 'ball') geht auch", ra.pick_ball({"ball": {"x": 300, "y": 300, "r": 30}}, cfg)["r"] == 30)
    check("Fahrzeit waechst mit der Strecke", cfg.seconds(0.3) < cfg.seconds(0.9) < cfg.seconds(1.6) < cfg.seconds(3.0),
          f"{cfg.seconds(0.3):.1f} / {cfg.seconds(0.9):.1f} / {cfg.seconds(1.6):.1f} / {cfg.seconds(3.0):.1f} s")
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, "autonomie.json")
        _, _, notes = ra.load_configs(path)
        check("fehlende Datei: Vorgabewerte und ein Hinweis", len(notes) == 1 and "fehlt" in notes[0])
        ra.save_values(path, "manoever", {"ball_x": 0.6, "kal": [[1.5, 0.4], [3.0, 0.9], [6.0, 2.0]]})
        ra.save_values(path, "task1", {"min_cmd": 280})
        ra.save_values(path, "manoever", {"ball_r": 0.11, "gibtsnicht": 1})
        task1, man, notes = ra.load_configs(path)
        check("gespeicherte Werte werden gelesen, frueher gespeicherte bleiben",
              man.ball_x == 0.6 and man.ball_r == 0.11 and task1.min_cmd == 280 and man.kal[2] == (6.0, 2.0))
        check("unbekannter Name wird gemeldet, nicht uebernommen", len(notes) == 1 and "gibtsnicht" in notes[0])
        check("Kalibrierung aendert die Fahrzeit", abs(man.seconds(2.0) - 6.0) < 0.01, f"{man.seconds(2.0):.2f} s")
        with open(path, "w") as fh:
            fh.write("{kaputt")
        _, man, notes = ra.load_configs(path)
        check("kaputte Datei: Vorgabewerte und ein Hinweis", man.ball_x == cfg.ball_x and "nicht lesbar" in notes[0])
        json.dumps(notes)

    print("Simulator-Fenster")
    import pygame            # noqa: E402
    import simulator as sim  # noqa: E402
    pygame.init()
    screen = pygame.display.set_mode(sim.WINDOW)
    world = sw.World(seed=2)
    app = sim.Simulator(screen, world, sim.Gripper(7, 500, 1200))
    clock = [0.0]
    app.clock = lambda: clock[0]

    def key(code: int, text: str = "") -> None:
        app.handle_event(pygame.event.Event(pygame.KEYDOWN, key=code, unicode=text))

    def run(seconds: float, control=(0, 0, 0, 0)) -> None:
        for _ in range(int(seconds * 30)):
            clock[0] += 1 / 30
            app.frame(1 / 30, control, False, False)

    key(pygame.K_5, "5")
    check("Automatik startet nicht, solange DISARMED", not app.autopilot.active)
    key(pygame.K_RETURN)
    key(pygame.K_F5)
    check("F5 setzt das ROV nach T3A", world.in_square("T3A") and abs(world.z - 0.72) < 0.01)
    key(pygame.K_5, "5")
    check("Taste 5 startet Tor 1", app.autopilot.active and world.hold_depth is not None and world.hold_yaw is not None)
    run(1.5)
    app.draw()
    check("Fenster zeigt den Stand der Automatik", "Tor 1" in app.autopilot.status())
    run(12.0)
    check("Tor 1 im Fenster gefahren, Meldung im Protokoll",
          world.gate_log == ["lila"] and any("Automatik fertig" in text for _, text in world.events), str(world.events[-1]))
    key(pygame.K_F2)
    key(pygame.K_2, "2")
    run(15.0)
    check("Taste 2 holt den Ball, Greifer-Anzeige folgt der Automatik",
          world.held is not None and app.gripper.us == 1200, f"{app.gripper.us}")
    key(pygame.K_F4)
    key(pygame.K_4, "4")
    run(1.0)
    run(0.2, (0, 400, 0, 0))
    check("Stick im Fenster bricht ab", not app.autopilot.active and world.held is not None)
    key(pygame.K_F4)
    key(pygame.K_4, "4")
    run(16.0)
    check("Taste 4 legt den Ball in den Korb", world.dropoff > 0 and world.held is None, f"{world.dropoff} Punkte")
    pygame.quit()

    print("ALLE OK" if failures == 0 else f"{failures} FEHLER")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
