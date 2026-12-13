#!/usr/bin/env python3
"""Pre-Dive-Check nach dem Project Plan (Final Demo), vom Laptop aus.

Die Checkliste der Jury (finaler Project Plan, Dezember 2026):
  1. Leak check: -30 kPa fuer 1 Minute                     -> von Hand, wird abgefragt
  2. Electrical safety: keine blanken Leiter (Pi-Gehaeuse,
     ESP-Pins), Bauteile befestigt, Steckverbindungen richtig -> von Hand, wird abgefragt
  3. Buoyancy: 20 s nach dem Loslassen nichts ueber Wasser
     (ausser Tether), kein Bodenkontakt, alle Bauteile dran,
     keine Nutzlast, Tether wird nicht bewegt              -> --hover misst die Tiefe 20 s lang

Motoren, Sensoren und Kamera stehen nicht mehr auf der Liste der Jury, werden
hier aber weiter geprueft - ohne sie gibt es im Lauf keine Punkte:
  4. Alle Motoren laufen, Bewegung ohne Nebenbewegung      -> --motors gibt jede Achse kurz an
  5. Sensoren (Tiefe, IMU) und Kamerabild sehen normal aus -> wird automatisch geprueft

Zusaetzlich: Verbindung, Firmware-Stufe und ob die am Becken eingestellten
Werte (Richtungen, GAIN, TGAIN) noch im ESP32 stehen.

    python3.13 predive_check.py                 nur pruefen, nichts bewegt sich
    python3.13 predive_check.py --hover         dazu 20 s Schwebe-Messung
    python3.13 predive_check.py --motors        dazu jede Achse kurz ansteuern (ROV im Wasser!)

Steuerprogramm (joystick_pc/keyboard_pi) vorher beenden: Die Bridge nimmt nur
eine Verbindung an.
"""
import argparse
import json
import math
import re
import socket
import statistics
import sys
import time
import urllib.request
from typing import List, Optional

from rov_telemetry import Sens, parse_sens

# Am Becken eingestellt (Pooltests 24./25.10.2026); stehen auch als Standard im Code.
EXPECTED_DIRS = [-1, +1, +1, +1, +1, -1]   # seit 09.12.: links/rechts auf getauschten Kanaelen
EXPECTED_GAIN = (120, 120)
EXPECTED_TGAIN = [(100, 100)] * 6   # seit 09.12.: kein Einzelausgleich mehr

GREEN, RED, YELLOW, RESET = "\033[32m", "\033[31m", "\033[33m", "\033[0m"


class Report:
    def __init__(self) -> None:
        self.failed = 0
        self.warned = 0

    def ok(self, text: str) -> None:
        print(f"{GREEN}  OK    {RESET}{text}")

    def fail(self, text: str) -> None:
        self.failed += 1
        print(f"{RED}  FEHLER{RESET} {text}")

    def warn(self, text: str) -> None:
        self.warned += 1
        print(f"{YELLOW}  ACHTUNG{RESET} {text}")

    def check(self, ok: bool, good: str, bad: str) -> bool:
        self.ok(good) if ok else self.fail(bad)
        return ok


class RovLink:
    """Verbindung zur Bridge auf dem Pi (eine Zeile pro Befehl)."""

    def __init__(self, host: str, port: int) -> None:
        self.sock = socket.create_connection((host, port), timeout=3)
        self.sock.settimeout(0.05)
        self.buffer = b""

    def send(self, line: str) -> None:
        self.sock.sendall((line + "\n").encode("ascii"))

    def read_lines(self, duration: float) -> List[str]:
        end = time.monotonic() + duration
        lines: List[str] = []
        while time.monotonic() < end:
            try:
                chunk = self.sock.recv(4096)
                if not chunk:
                    break
                self.buffer += chunk
            except socket.timeout:
                pass
            while b"\n" in self.buffer:
                raw, self.buffer = self.buffer.split(b"\n", 1)
                text = raw.decode("utf-8", errors="replace").strip()
                if text:
                    lines.append(text)
        return lines

    def ask(self, command: str, prefix: str, wait: float = 0.8) -> Optional[str]:
        """Befehl senden, erste Antwortzeile mit dem Praefix zurueckgeben."""
        self.send(command)
        for line in self.read_lines(wait):
            if line.startswith(prefix):
                return line
        return None

    def close(self) -> None:
        try:
            self.send("STOP")
            self.sock.close()
        except OSError:
            pass


def collect_sens(link: RovLink, seconds: float, drive: Optional[str] = None) -> List[Sens]:
    """SENS-Zeilen sammeln; mit drive wird der Fahrbefehl dabei 20-mal pro Sekunde wiederholt."""
    out: List[Sens] = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if drive:
            link.send(drive)
        for line in link.read_lines(0.05):
            sens = parse_sens(line)
            if sens:
                out.append(sens)
    return out


def check_settings(link: RovLink, rep: Report) -> None:
    dirs = link.ask("DIRS", "DIRS")
    gain = link.ask("GAIN", "GAIN")
    tgain = link.ask("TGAIN", "TGAIN")
    if dirs:
        got = [int(v) for v in re.findall(r"T\d=([+-]\d)", dirs)]
        rep.check(got == EXPECTED_DIRS, f"Thruster-Richtungen wie eingestellt: {dirs[5:]}",
                  f"Thruster-Richtungen weichen ab: {dirs[5:]} (erwartet {EXPECTED_DIRS})")
    else:
        rep.fail("keine Antwort auf DIRS")
    if gain:
        got = tuple(int(v) for v in re.findall(r"=(\d+)%", gain))
        rep.check(got == EXPECTED_GAIN, f"GAIN wie eingestellt: {got[0]}/{got[1]} %",
                  f"GAIN weicht ab: {gain} (erwartet {EXPECTED_GAIN[0]}/{EXPECTED_GAIN[1]})")
    else:
        rep.fail("keine Antwort auf GAIN")
    if tgain:
        got = [(int(a), int(b)) for a, b in re.findall(r"T\d=(\d+)/(\d+)%", tgain)]
        rep.check(got == EXPECTED_TGAIN, "TGAIN wie eingestellt (alle 100 %)",
                  f"TGAIN weicht ab: {tgain[6:]}")
    else:
        rep.fail("keine Antwort auf TGAIN")


def check_sensors(samples: List[Sens], rep: Report, submerged: bool) -> None:
    if not samples:
        rep.fail("keine SENS-Zeilen vom ESP32")
        return
    rate = len(samples) / 3.0
    depth = [s.depth for s in samples if s.depth is not None]
    if not depth:
        rep.fail("Tiefensensor fehlt (SENS depth=n/a) - Stecker am I2C-Bus pruefen")
    else:
        pressure = statistics.median(s.pressure for s in samples if s.pressure is not None)
        temp = statistics.median(s.temp for s in samples if s.temp is not None)
        d = statistics.median(depth)
        limit = 3.5 if submerged else 0.30
        rep.check(900.0 <= pressure <= 1500.0 and 5.0 <= temp <= 45.0,
                  f"Tiefensensor: {d:+.2f} m, {pressure:.0f} mbar, {temp:.1f} C ({rate:.0f} Werte/s)",
                  f"Tiefensensor unplausibel: {pressure:.0f} mbar, {temp:.1f} C")
        if abs(d) > limit:
            rep.warn(f"Tiefe {d:+.2f} m an der Oberflaeche: Nullpunkt setzen (Taste Z im Steuerprogramm)")
        if len(set(round(s.pressure, 1) for s in samples if s.pressure is not None)) <= 1 and len(samples) > 5:
            rep.warn("Druckwert aendert sich gar nicht - Sensor eingefroren?")
    imu = [s for s in samples if s.roll is not None and s.acc is not None]
    if not imu:
        rep.fail("IMU fehlt (SENS imu=n/a)")
    else:
        g = statistics.median(math.sqrt(sum(a * a for a in s.acc)) for s in imu)
        roll = statistics.median(s.roll for s in imu)
        pitch = statistics.median(s.pitch for s in imu)
        yaw = statistics.median(s.yaw for s in imu)
        rep.check(8.8 <= g <= 10.8, f"IMU: Roll {roll:+.1f}, Pitch {pitch:+.1f}, Yaw {yaw:+.1f} Grad, |a| = {g:.2f} m/s2",
                  f"IMU-Beschleunigung unplausibel: |a| = {g:.2f} m/s2 (erwartet ca. 9.8)")
        if abs(roll) > 15.0 or abs(pitch) > 15.0:
            rep.warn(f"ROV liegt schief (Roll {roll:+.0f}, Pitch {pitch:+.0f} Grad) - Trimmung pruefen")
        span = imu[-1].rx_time - imu[0].rx_time
        if span > 1.0 and imu[0].yaw is not None and imu[-1].yaw is not None:
            # Der Kurs kommt nur aus dem Gyro (kein Kompass): ein falscher Nullwert laesst ihn wegdrehen.
            drift = ((imu[-1].yaw - imu[0].yaw + 180.0) % 360.0 - 180.0) / span * 60.0
            if abs(drift) > 10.0:
                rep.warn(f"Kurs wandert {drift:+.0f} Grad/min. Liegt das ROV gerade still, den Gyro neu nullen: "
                         "ROV ruhig halten, Taste Z im Steuerprogramm (Kurs halten folgt sonst dem Fehler)")
            else:
                rep.check(True, f"Kursdrift {drift:+.0f} Grad/min (nur aussagekraeftig, wenn das ROV still liegt)", "")


def check_camera(host: str, port: int, rep: Report) -> None:
    def get(path: str) -> dict:
        with urllib.request.urlopen(f"http://{host}:{port}{path}", timeout=2) as response:
            return json.loads(response.read())
    try:
        health = get("/health")
        first = get("/detections").get("seq")
        time.sleep(0.5)
        second = get("/detections").get("seq")
    except (OSError, ValueError) as error:
        rep.fail(f"Kamera-Server nicht erreichbar ({error}). Starten: bash live_view.sh --vision")
        return
    moving = first is not None and second is not None and second != first
    rep.check(moving and health.get("fps", 0) >= 5,
              f"Kamerabild laeuft: {health.get('fps')} Bilder/s, {health.get('width')}x{health.get('height')}",
              f"Kamerabild steht oder ist zu langsam ({health.get('fps')} Bilder/s)")
    temp = health.get("temp_c")
    if temp is not None:
        if temp >= 80:
            rep.warn(f"Pi-CPU {temp} C: drosselt, Bildrate sinkt - YOLO aus oder Box abkuehlen lassen")
        elif temp >= 70:
            rep.warn(f"Pi-CPU {temp} C: nahe an der Drosselgrenze (80 C)")
        else:
            rep.ok(f"Pi-CPU {temp} C")
    print(f"         Bild ansehen: http://{host}:{port}")


def hover_test(link: RovLink, rep: Report, seconds: float = 20.0) -> None:
    input("\nSchwebe-Test (ohne Ball, Tether locker liegen lassen): ROV knapp unter der Oberflaeche\n"
          "loslassen, Thruster aus. Enter startet die 20-s-Messung ... ")
    link.send("STOP")
    samples = [s for s in collect_sens(link, seconds) if s.depth is not None]
    if len(samples) < 10:
        rep.fail("Schwebe-Test: zu wenige Tiefenwerte")
        return
    start, end = samples[0].depth, samples[-1].depth
    span = max(s.depth for s in samples) - min(s.depth for s in samples)
    text = f"Schweben {seconds:.0f} s: Tiefe {start:.2f} -> {end:.2f} m (Bereich {span * 100:.0f} cm)"
    shallow = min(s.depth for s in samples)
    if shallow < 0.03:
        rep.warn(text + " - kommt der Oberflaeche zu nah (nichts darf auftauchen)")
    elif abs(end - start) <= 0.15:
        rep.ok(text + " - zusaetzlich hinsehen: kein Bodenkontakt, nichts ueber Wasser")
    else:
        direction = "sinkt (Auftrieb fehlt)" if end > start else "steigt (zu viel Auftrieb)"
        rep.warn(text + f" - ROV {direction}")


def motor_test(link: RovLink, rep: Report, level: int) -> None:
    print("\nMotor-Test: ROV im Wasser, Haende weg. Jede Achse laeuft 0,8 s.")
    steps = [("vorwaerts", f"C,{level},0,0,0"), ("rueckwaerts", f"C,{-level},0,0,0"),
             ("nach rechts", f"C,0,{level},0,0"), ("nach links", f"C,0,{-level},0,0"),
             ("drehen im Uhrzeigersinn", f"C,0,0,{level},0"), ("drehen gegen den Uhrzeigersinn", f"C,0,0,{-level},0"),
             ("auf", f"C,0,0,0,{level}"), ("ab", f"C,0,0,0,{-level}")]
    for name, command in steps:
        answer = input(f"  Enter = {name}   (s = ueberspringen, q = abbrechen) ").strip().lower()
        if answer == "q":
            break
        if answer == "s":
            continue
        collect_sens(link, 0.8, drive=command)
        link.send("STOP")
    link.send("STOP")
    rep.ok("Motor-Test gefahren - Bewegung ohne Nebenbewegung hat die Jury / das Team beobachtet")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="192.168.2.2")
    parser.add_argument("--tcp-port", type=int, default=5005)
    parser.add_argument("--vision-port", type=int, default=8081)
    parser.add_argument("--hover", action="store_true", help="20 s Schwebe-Messung")
    parser.add_argument("--motors", action="store_true", help="jede Achse kurz ansteuern")
    parser.add_argument("--level", type=int, default=300, help="Fahrbefehl im Motor-Test (von 1000)")
    parser.add_argument("--submerged", action="store_true", help="ROV ist schon unter Wasser (Tiefe nicht nahe 0 erwartet)")
    parser.add_argument("--no-questions", action="store_true", help="Handpunkte nicht abfragen")
    args = parser.parse_args()
    rep = Report()

    print("1. Verbindung und Firmware")
    try:
        link = RovLink(args.host, args.tcp_port)
    except OSError as error:
        rep.fail(f"Bridge auf dem Pi nicht erreichbar ({args.host}:{args.tcp_port}): {error}")
        print("   Pi an? LAN-Adapter auf 192.168.2.10? Steuerprogramm beendet?")
        return 1
    try:
        rep.ok(f"Bridge erreichbar ({args.host}:{args.tcp_port})")
        link.read_lines(0.3)
        version = link.ask("VERSION", "VERSION")
        if version:
            rep.ok(f"Firmware: {version[8:]} (Tiefe/Kurs halten verfuegbar)")
        else:
            rep.warn("Firmware Stage 5 (oder alte Bridge): Handsteuerung ja, Halten/Automatik nein")

        print("2. Eingestellte Werte im ESP32")
        check_settings(link, rep)

        print("3. Sensoren (3 s)")
        check_sensors(collect_sens(link, 3.0), rep, args.submerged)

        print("4. Kamera")
        check_camera(args.host, args.vision_port, rep)

        if args.hover:
            hover_test(link, rep)
        if args.motors:
            motor_test(link, rep, max(100, min(500, args.level)))

        if not args.no_questions:
            print("5. Von Hand")
            for question in ("Leak check: -30 kPa 1 Minute gehalten?",
                             "Keine blanken Leiter (Pi-Gehaeuse, ESP-Pins, Loetstellen isoliert)?",
                             "Alle Bauteile in der Box befestigt, Stecker richtig und fest?",
                             "Tether-Zugentlastung fest, nichts kann sich verfangen, Akku voll (ueber 12 V)?"):
                answer = input(f"  {question} [j/n] ").strip().lower()
                rep.ok(question) if answer.startswith("j") else rep.fail(question + " - NEIN")
    finally:
        link.close()

    print()
    if rep.failed:
        print(f"{RED}NICHT BEREIT: {rep.failed} Fehler, {rep.warned} Hinweise{RESET}")
    elif rep.warned:
        print(f"{YELLOW}BEREIT MIT HINWEISEN ({rep.warned}){RESET}")
    else:
        print(f"{GREEN}BEREIT{RESET}")
    return 1 if rep.failed else 0


if __name__ == "__main__":
    sys.exit(main())
