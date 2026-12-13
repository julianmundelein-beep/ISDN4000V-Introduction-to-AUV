#!/usr/bin/env python3
"""Fahrsimulator ohne Fenster pruefen: Regeln in sim_world.py und das Zeichnen in simulator.py.

    python3.13 tests/test_sim.py [bildschirmfoto.png]
"""
import math
import os
import socket
import sys
import threading
import time
from pathlib import Path

os.environ["SDL_VIDEODRIVER"] = "dummy"
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import pygame            # noqa: E402
import sim_world as sw   # noqa: E402
import simulator as sim  # noqa: E402

SHOT = sys.argv[1] if len(sys.argv) > 1 else ""
failures = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global failures
    if not ok:
        failures += 1
    print(("  ok      " if ok else "  FEHLER  ") + name + (f"  [{detail}]" if detail else ""))


def world(**kwargs) -> sw.World:
    return sw.World(seed=3, disturbance=0.0, **kwargs)


def place(w: sw.World, x: float, y: float, z: float, yaw_deg: float) -> None:
    w.x, w.y, w.z, w.yaw = x, y, z, math.radians(yaw_deg)
    w.u = w.v = w.w = w.r = 0.0
    w.pitch = w.roll = 0.0


def drive(w: sw.World, seconds: float, control=(0, 0, 0, 0), grip: float = 1.0) -> None:
    for _ in range(int(seconds / 0.02)):
        w.step(0.02, control, grip)


def main() -> int:
    print("Feld")
    for gate in sw.GATES:
        width = math.hypot(gate.green[0] - gate.red[0], gate.green[1] - gate.red[1])
        check(f"Tor {gate.name} ist 0,5 m breit", abs(width - 0.5) < 1e-6)
    check("Fahrtrichtung lila = +X (Rot links)", sw.GATES[0].forward == (1.0, -0.0) or sw.GATES[0].forward == (1.0, 0.0))
    inside = all(0.25 <= cx <= sw.POOL_X - 0.25 and 0.25 <= cy <= sw.POOL_Y - 0.25 for cx, cy, _, _ in sw.SQUARES.values())
    check("alle Quadrate liegen im Becken", inside)
    check("Tag 0 passt zu OpenCV (erste Zeile 1011)", sw.aruco_cells(0)[0] == [1, 0, 1, 1] and sw.aruco_cells(0)[3] == [0, 0, 1, 0])

    print("Start und Fahrphysik")
    w = world()
    check("Start in der Launch Area an der Oberflaeche", w.in_square("LA", 0.0) and abs(w.z - sw.SURFACE_Z) < 1e-6)
    place(w, 0.5, 0.9, 0.6, 0)
    drive(w, 4.0, (1000, 0, 0, 0))
    check("volle Fahrt voraus erreicht etwa die Endgeschwindigkeit", 0.33 < w.u < 0.46, f"{w.u:.2f} m/s")
    drive(w, 8.0, (1000, 0, 0, 0))
    check("faehrt nicht durch die Wand", w.x + sw.GRIP_TIP_X <= sw.POOL_X + 1e-6, f"x={w.x:.2f}")
    place(w, 1.8, 0.9, 0.6, 0)
    drive(w, 2.0, (0, 0, 1000, 0))
    check("Drehbefehl dreht nach rechts", w.yaw > 0.5, f"{math.degrees(w.yaw):.0f} Grad")
    place(w, 1.8, 0.9, 0.6, 0)
    drive(w, 2.0, (0, 0, 0, 1000))
    check("positiver Heave-Befehl steigt", w.z < 0.45, f"z={w.z:.2f}")
    place(w, 1.8, 0.9, 0.6, 0)
    w.toggle_depth_hold()
    drive(w, 20.0)
    check("Tiefe halten haelt gegen den Auftrieb", abs(w.z - 0.6) < 0.02, f"z={w.z:.3f}")
    w.holds_off()
    drive(w, 60.0)
    check("ohne Halten steigt das ROV langsam", w.z < 0.6)

    print("Task 3: Tore")
    w = world()
    place(w, 0.35, 0.33, 0.75, 0)
    drive(w, 3.5, (700, 0, 0, 0))
    check("lila Tor durchfahren zaehlt", w.gate_log == ["lila"] and w.points_task3() == 1.0, str(w.gate_log))
    place(w, 1.2, 0.33, 0.75, 180)
    drive(w, 4.0, (700, 0, 0, 0))
    check("falsche Richtung zaehlt nicht", w.gate_log == ["lila"])
    place(w, 1.4, 1.55, 0.75, 0)
    drive(w, 3.5, (700, 0, 0, 0))
    place(w, 2.6, 0.30, 0.75, 0)
    drive(w, 3.0, (700, 0, 0, 0))
    check("Reihenfolge lila, orange, gelb gibt 3 + 2", w.gate_log == sw.GATE_ORDER and w.points_task3() == 5.0, str(w.gate_log))
    place(w, 3.43, 0.27, 0.75, 0)
    drive(w, 2.5)
    check("Clean Stop in T3B", w.clean_stop and w.points_task3() == 6.0)
    w = world()
    place(w, 0.35, 0.33, 0.35, 0)
    drive(w, 3.5, (700, 0, 0, 0))
    check("ueber das Tor hinweg zaehlt nicht", w.gate_log == [])
    w = world()
    place(w, 0.35, 0.10, 0.75, 0)
    drive(w, 4.0, (700, 0, 0, 0))
    check("Pfosten haelt das ROV auf oder lenkt es ab", w.y > 0.10 + 1e-3 or w.x < 0.73, f"x={w.x:.2f} y={w.y:.2f}")

    print("Task 2: Greifen, Transit, Ablegen")
    w = world()
    ball = w.balls[1]
    place(w, ball.x - sw.GRAB_POINT[0], ball.y, ball.z - sw.GRAB_POINT[2], 0)
    w.dived = True
    w.step(0.02, (0, 0, 0, 0), 1.0)
    w.step(0.02, (0, 0, 0, 0), 0.05)
    check("Ball vom Rack gegriffen gibt 1,5", w.held is ball and w.pickup == 1.5)
    place(w, 1.5, 1.2, 0.6, 180)
    drive(w, 0.1, grip=0.05)
    check("Ball faehrt im Greifer mit", abs(ball.x - (1.5 - sw.GRAB_POINT[0])) < 0.01, f"x={ball.x:.2f}")
    place(w, sw.SQUARES["T2C"][0] + 0.2, sw.SQUARES["T2C"][1], 0.6, 180)
    drive(w, 0.1, grip=0.05)
    check("Transit nach T2C gibt 1", w.transit == 1.0)
    place(w, sw.TARGET_POS[0] + sw.GRAB_POINT[0], sw.TARGET_POS[1], 0.6, 180)
    drive(w, 0.1, grip=0.05)
    drive(w, 4.0, grip=1.0)
    check("Ball im blauen Korb gibt 4", w.held is None and w.dropoff == 4.0, f"dropoff={w.dropoff}")
    check("Task 2 zusammen 6,5", w.points_task2() == 6.5)
    w = world()
    ball = w.balls[-1]
    place(w, ball.x - sw.GRAB_POINT[0], ball.y, w.depth - sw.FLOOR_CLEAR, 0)
    w.step(0.02, (0, 0, 0, 0), 1.0)
    w.step(0.02, (0, 0, 0, 0), 0.05)
    check("Ball vom Boden gegriffen gibt 1", w.held is ball and w.pickup == 1.0)
    w = world()
    ball = w.balls[2]
    place(w, ball.x - sw.GRAB_POINT[0] - 0.03, ball.y - sw.GRAB_POINT[1] + 0.03, ball.z - sw.GRAB_POINT[2] - 0.03, 0)
    w.step(0.02, (0, 0, 0, 0), 1.0)
    w.step(0.02, (0, 0, 0, 0), 0.20)
    check("3 cm daneben greift trotzdem (Backen fuehren den Ball)", w.held is ball)
    drive(w, 0.2, grip=0.05)
    check("weiter schliessen haelt den Ball", w.held is ball)
    w = world()
    ball = w.balls[2]
    place(w, ball.x - sw.GRAB_POINT[0], ball.y - sw.GRAB_POINT[1], ball.z - sw.GRAB_POINT[2], 0)
    w.grip_open = 0.05
    w.step(0.02, (0, 0, 0, 0), 0.05)
    w.step(0.02, (0, 0, 0, 0), 0.05)
    check("schon geschlossener Greifer nimmt keinen Ball auf", w.held is None)
    lines = world().guide()
    check("Anleitung nennt je Aufgabe den naechsten Schritt", len(lines) == 3 and lines[0].startswith("T1")
          and "Ball holen" in lines[1] and "lila" in lines[2], str(lines))
    w = world()
    ball = w.balls[0]
    place(w, ball.x - sw.GRAB_POINT[0] - 0.08, ball.y, ball.z - sw.GRAB_POINT[2], 0)
    w.step(0.02, (0, 0, 0, 0), 1.0)
    w.step(0.02, (0, 0, 0, 0), 0.05)
    check("8 cm zu weit weg greift nicht", w.held is None)

    print("Task 1: Tags")
    w = world()
    place(w, sw.DISPLAY_POS[0], 0.75, 0.45, -90)
    w.toggle_depth_hold()
    w.toggle_yaw_hold()
    drive(w, 25.0)
    check("vor dem Display werden alle 10 Tags gelesen", len(w.tags_read) == 10, f"{len(w.tags_read)}")
    check("Reihenfolge wie angezeigt, Start erkannt", w.tags_in_order() == w.tag_sequence and w.cycle_start_seen)
    check("Task 1 gibt 7 Punkte", w.points_task1() == 7.0)
    w = world()
    place(w, sw.DISPLAY_POS[0], 0.75, 0.45, 90)
    drive(w, 5.0)
    check("mit dem Ruecken zum Display liest nichts", w.tags_read == [] and not w.tag_in_view)
    w = world()
    place(w, 3.2, 1.6, 0.45, 180)
    drive(w, 5.0)
    check("aus 2 m Entfernung ist der Tag zu klein", w.tags_read == [], f"{w.tag_px:.0f} px")

    print("Regeln")
    w = world()
    place(w, 1.8, 0.9, 0.6, 0)
    drive(w, 0.1)
    drive(w, 6.0, (0, 0, 0, 1000))
    check("Auftauchen beendet den Task Run", w.run_over != "")
    w.reset_run()
    check("neuer Run beginnt wieder in der Launch Area", w.run_number == 2 and w.run_over == "" and w.in_square("LA", 0.0))
    w = world(rules=False)
    place(w, 1.8, 0.9, 0.6, 0)
    drive(w, 0.1)
    drive(w, 6.0, (0, 0, 0, 1000))
    check("freies Fahren: Auftauchen beendet nichts", w.run_over == "")

    print("Fenster")
    pygame.init()
    screen = pygame.display.set_mode(sim.WINDOW)
    w = world()
    app = sim.Simulator(screen, w, sim.Gripper(7, 500, 1200))
    app.set_armed(True)
    place(w, 1.83, 0.95, 0.50, -90)
    clock = 100.0
    start = time.perf_counter()
    frames = 60
    for i in range(frames):
        clock += 1 / 30
        app.frame(1 / 30, (300, 0, 0, 0), False, i > 20, now=clock)
        app.draw()
    per_frame = (time.perf_counter() - start) / frames * 1000
    check("ein Bild rechnet schnell genug fuer 30 Bilder/s", per_frame < 25.0, f"{per_frame:.1f} ms")
    check("Greifer schliesst mit der Taste", app.gripper.us is not None and app.gripper.us > 900, f"{app.gripper.us}")

    class FakeJoystick:
        """F310 am Mac: Trigger sind die Achsen 2 und 5 (Ruhe -1)."""
        def __init__(self):
            self.axes = [0.0, 0.0, -1.0, 0.0, 0.0, -1.0]
            self.buttons = [0] * 12
        def get_name(self): return "Schein-F310"
        def get_numaxes(self): return 6
        def get_axis(self, i): return self.axes[i]
        def get_numbuttons(self): return 12
        def get_button(self, i): return self.buttons[i]
        def get_numhats(self): return 1
        def get_hat(self, i): return (0, 0)

    joy = FakeJoystick()
    app.joystick = joy
    check("Trigger in Ruhe bewegen den Greifer nicht", app.read_inputs()[1:] == (False, False))
    joy.axes[5] = 1.0
    check("RT als Achse schliesst", app.read_inputs()[1:] == (False, True))
    joy.axes[5], joy.axes[2] = -1.0, 0.9
    check("LT als Achse oeffnet", app.read_inputs()[1:] == (True, False))
    joy.axes[2], joy.buttons[7] = -1.0, 1
    check("RT als Taste schliesst weiterhin", app.read_inputs()[1:] == (False, True))
    joy.buttons[7] = 0
    joy.axes[1] = -1.0
    check("Stick nach vorn gibt vollen Vorwaertsbefehl", app.read_inputs()[0] == (1000, 0, 0, 0), str(app.read_inputs()[0]))
    check("Belegung wird angezeigt", "Achsen: 1:-1.0 2:-1.0 5:-1.0" in app.controller_text(), app.controller_text())
    app.joystick = None
    centre = app.view.surface.get_at((sim.VIEW[0] // 2, sim.VIEW[1] // 2))
    check("Kamerabild ist nicht leer", len({tuple(app.view.surface.get_at((x, y)))[:3]
                                            for x in range(0, sim.VIEW[0], 8) for y in range(0, sim.VIEW[1], 8)}) > 8, str(centre))
    if SHOT:
        pygame.image.save(screen, SHOT)
        for name, pose in (("tor", (0.15, 0.33, 0.72, 0)), ("rack", (2.95, 1.58, 0.70, 0)),
                           ("scheibe", (1.0, 0.93, 0.55, 180)), ("start", None)):
            if pose is None:
                w.reset_run()
            else:
                place(w, *pose)
            app.frame(1 / 30, (0, 0, 0, 0), False, False, now=clock)
            app.draw()
            pygame.image.save(screen, SHOT.replace(".png", f"_{name}.png"))
    print("Echtes ROV faehrt mit (Schein-Bridge)")
    received = []
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    port = server.getsockname()[1]

    def bridge() -> None:
        conn, _ = server.accept()
        conn.sendall(b"SENS depth=0.000m p=1008.0mbar T=25.0C | roll=0.0 pitch=0.0 yaw=0.0 deg\n")
        buffer = b""
        while True:
            chunk = conn.recv(4096)
            if not chunk:
                break
            buffer += chunk
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                received.append(line.decode())
        conn.close()

    thread = threading.Thread(target=bridge, daemon=True)
    thread.start()
    w = world()
    link = sim.PiLink("127.0.0.1", port)
    app = sim.Simulator(screen, w, sim.Gripper(7, 500, 1200), link)
    for i in range(12):                      # DISARMED: Stick wird nicht weitergegeben
        clock += 1 / 30
        app.frame(1 / 30, (500, 0, 0, 0), False, False, now=clock)
        time.sleep(0.005)
    app.set_armed(True)
    for i in range(30):                      # ARMED: fahren und Greifer schliessen
        clock += 1 / 30
        app.frame(1 / 30, (500, 0, -200, 0), False, True, now=clock)
        time.sleep(0.005)
    app.draw()
    app.set_armed(False)
    for i in range(6):
        clock += 1 / 30
        app.frame(1 / 30, (500, 0, 0, 0), False, False, now=clock)
        time.sleep(0.005)
    app.close()
    thread.join(timeout=2.0)
    server.close()
    drive_lines = [l for l in received if l.startswith("C,")]
    servo = [int(l.split(",")[2]) for l in received if l.startswith("SERVO,7,")]
    first_c = received.index(drive_lines[0]) if drive_lines else -1
    before = received[:first_c]
    check("DISARMED schickt STOP und keinen Fahrbefehl", before.count("STOP") >= 5
          and all(l == "STOP" or l.startswith("SERVO") for l in before), str(before[:3]))
    check("ARMED schickt den Stick als C-Befehl", bool(drive_lines) and all(l == "C,500,0,-200,0" for l in drive_lines),
          str(drive_lines[:2]))
    check("etwa 20 Befehle je Sekunde", 18 <= len(drive_lines) <= 22, str(len(drive_lines)))
    check("Greifer bekommt SERVO-Befehle bis hoechstens zur Endlage", bool(servo) and servo == sorted(servo)
          and 500 < servo[-1] <= 1200, str(servo[-3:]))
    check("keine anderen Befehle (kein HOLD an das echte ROV)",
          all(l == "STOP" or l.startswith("C,") or l.startswith("SERVO,7,") for l in received))
    check("nach DISARM und am Ende steht STOP", received[-1] == "STOP" and "STOP" in received[first_c:])
    check("Anzeige erkennt das ROV", app.rov_seen > 0)

    print("Programmstart")
    shown = {"n": 0}
    real_get = pygame.event.get

    def fake_get(*args, **kwargs):
        shown["n"] += 1
        events = list(real_get(*args, **kwargs))
        if shown["n"] == 3:
            events.append(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RETURN))
        if shown["n"] > 8:
            events.append(pygame.event.Event(pygame.QUIT))
        return events

    pygame.event.get = fake_get
    old_argv = sys.argv
    sys.argv = ["simulator.py", "--seed", "1", "--frei", "--kamera-neigung", "20"]
    try:
        sim.run(sim.parse_args())
        started = True
    except Exception as error:               # noqa: BLE001
        started = False
        print("   ", repr(error))
    finally:
        sys.argv = old_argv
        pygame.event.get = real_get
    check("simulator.py startet ohne Controller und beendet sich sauber", started and shown["n"] > 8)
    pygame.quit()

    print("ALLE OK" if failures == 0 else f"{failures} FEHLER")
    return failures


if __name__ == "__main__":
    sys.exit(main())
