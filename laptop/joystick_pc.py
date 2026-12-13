#!/usr/bin/env python3
"""PC-side ROV joystick client.

Reads a USB joystick on this computer and sends the same packets the
ESP32 already understands:

    C,surge,sway,yaw,heave\\n
    STOP\\n

over TCP to the Raspberry Pi bridge (pi/joystick_pi.py).

Keep AXIS_MAP / AXIS_INVERT in sync with the course script joystick_control.py after you
calibrate. This program does not open a serial port.

Zusaetze fuer das Final Demo (brauchen Firmware Stage 6 auf dem ESP32; mit
Stage 5 laeuft die Handsteuerung unveraendert weiter):
    H / LB   Tiefe halten an/aus          J / RB   Kurs halten an/aus
    T / 1    Task-1-Automatik an/aus (vor dem Display stehen bleiben und die
             Tag-Reihenfolge mitlesen; jede Stickbewegung bricht ab)
    2 3 4 5  Automatik Ball greifen / Transit nach T2C / Ablegen / Tor 1
    7 8 9    Kalibrierfahrt 1,5 / 3 / 6 s geradeaus (Strecke messen, in autonomie.json eintragen)
    K        Soll-Lage des Balls fuer "Ball greifen" speichern (Ball liegt im Greifer)
    A / P    Foto aufnehmen (Kamera-Server speichert es auf dem Pi)
    B / L    Foto-Serie an/aus (1 Bild pro Sekunde)
    X       Tiefe halten auf der Ballhoehe am Rack (ball_depth_m)
    Y / M   Name der Aufnahmen wechseln (tags, rack, ziel, tor, ball)
    N        Task-1-Reihenfolge neu beginnen
    RT / C   Greifer schliessen (halten)  LT / O   Greifer oeffnen (halten)
             Servo an Ausgang S7; die Endlagen stehen unten in GRIPPER_OPEN_US /
             GRIPPER_CLOSED_US oder kommen per --grip-open / --grip-closed.
             Loslassen haelt die Stellung. Geht auch DISARMED und mit Stage 5.
Die 3D-Lageanzeige (SLAM-Lab) zeigt Roll/Pitch/Yaw aus der SENS-Zeile; die
Tag-Reihenfolge kommt vom Kamera-Server des Pi (camera_stream.py --vision).
"""

import argparse
import socket
import time
from collections import deque
from typing import List, Optional, Tuple

import os

import rov_foxglove

from rov_autonomy import (BallPickup, Task1Autonomy, VisionClient, apply_approach, calibration_run, drop_run,
                          gate_run, load_configs, save_values, transit_run)
from rov_objects import DiscDrop, GatePass, build_mission, load_object_config, load_plan, transit_drop
from rov_telemetry import Sens, cuboid_faces, nose_line, parse_sens

# Der Controller soll auch wirken, wenn ein anderes Fenster vorn ist (z. B. die Foxglove-App).
# Ohne diesen Hinweis liefert SDL Stick und Tasten nur an das Fenster im Vordergrund.
# Die Tastatur wirkt weiterhin nur im Vordergrund; DISARM geht immer ueber Back am Controller.
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")

try:
    import pygame
except ModuleNotFoundError:
    raise SystemExit(
        "Missing pygame. Install with:\n"
        "  python3 -m pip install pygame"
    )


CONTROL_VALUE = 1000
SEND_RATE_HZ = 20
TCP_PORT = 5005
CONNECT_TIMEOUT_S = 2.0
RECONNECT_PAUSE_S = 0.8
WINDOW_SIZE = (1180, 680)
VISION_PORT = 8081   # camera_stream.py auf dem Pi
DEADZONE = 0.12

# Same mapping as the course script joystick_control.py.
# Gemessen 2026-10-24 am Logitech F310 im D-Modus (Schalter hinten auf D):
# linker Stick X=0 / Y=1, rechter Stick X=3 / Y=4 (2 und 5 = Trigger).
AXIS_MAP = {
    "surge": 1,
    "sway": 0,
    "yaw": 3,
    "heave": 4,
}

AXIS_INVERT = {
    "surge": True,
    "sway": False,
    "yaw": False,
    "heave": True,
}

BUTTON_BACK = 8   # F310 D-Modus: Back
BUTTON_START = 9  # F310 D-Modus: Start
BUTTON_LB = 4     # F310 D-Modus: LB -> Tiefe halten an/aus
BUTTON_RB = 5     # F310 D-Modus: RB -> Kurs halten an/aus
BUTTON_LT = 6     # F310 D-Modus: LT -> Greifer oeffnen (halten)
BUTTON_RT = 7     # F310 D-Modus: RT -> Greifer schliessen (halten)
# Am Mac meldet der F310 die Trigger als Achsen 2 und 5 (Ruhe -1, gedrueckt +1),
# nicht als Tasten. Beides wird ausgewertet.
# Kamera-Aufnahmen ueber die vier Tasten rechts (F310 D-Modus: 0 = X, 1 = A, 2 = B, 3 = Y).
# Die Fotos speichert der Kamera-Server auf dem Pi (Browserseite: "Alle Fotos als ZIP").
BUTTON_PHOTO = 1         # A: ein Foto
BUTTON_SERIES = 2        # B: Serie an/aus (1 Foto pro Sekunde)
BUTTON_BALL_DEPTH = 0    # X: Tiefe halten auf der Ballhoehe am Rack (manoever.ball_depth_m in autonomie.json)
BUTTON_PREFIX_NEXT = 3   # Y: naechster Name (laeuft im Kreis)
CAPTURE_PREFIXES = ["tags", "rack", "ziel", "tor", "ball"]
AXIS_LT = 2
AXIS_RT = 5
TRIGGER_THRESHOLD = 0.5

# Greifer-Servo (Firmware-Befehl SERVO,<7|8>,<us>). Die Endlagen am Tisch mit
# rov_cmd.py ausprobieren und hier eintragen: so weit, dass der Greifer ganz
# offen bzw. der Ball fest gefasst ist, aber der Servo noch nicht brummt.
GRIPPER_OUTPUT = 7          # Servo an S7 (8 = S8, 0 = kein Greifer)
GRIPPER_OPEN_US = 500       # ganz offen (am Tisch gemessen, 2026-12-08, nach dem Neuaufbau)
GRIPPER_CLOSED_US = 1200    # Ball in den Backen eingeschlossen (gemessen 2026-12-08: 35 % des Wegs 500..2500).
                            # Nicht weiter schliessen: Die Backen sind starr, der Servo wuerde dagegen druecken.
GRIPPER_SPEED_US_S = 600    # Geschwindigkeit bei gedrueckter Taste (us pro Sekunde)

AUTONOMY_FILE = "autonomie.json"   # am Becken gemessene Werte fuer die Automatik (siehe README)
AUTO_KEYS = {pygame.K_1: "1", pygame.K_2: "2", pygame.K_3: "3", pygame.K_4: "4", pygame.K_5: "5",
             pygame.K_6: "6",
             pygame.K_7: "7", pygame.K_8: "8", pygame.K_9: "9",
             pygame.K_b: "b", pygame.K_v: "v", pygame.K_0: "0", pygame.K_u: "u"}   # nach Kamerabild: Ablegen, Tor; 0 = Kette


class Gripper:
    """Taste halten = Greifer faehrt langsam Richtung Endlage, loslassen = bleibt stehen.

    So kann der Pilot beim Schliessen aufhoeren, sobald der Ball gefasst ist,
    statt den Servo gegen den Ball in die Endlage zu druecken. Die Stellung des
    Servos ist beim Programmstart unbekannt; die erste Taste beginnt deshalb an
    der offenen Endlage.
    """

    def __init__(self, output: int = GRIPPER_OUTPUT, open_us: int = GRIPPER_OPEN_US,
                 closed_us: int = GRIPPER_CLOSED_US, speed: float = GRIPPER_SPEED_US_S) -> None:
        self.output = output if output in (7, 8) else 0
        self.open_us = max(500, min(2500, int(open_us)))
        self.closed_us = max(500, min(2500, int(closed_us)))
        self.speed = speed
        self.us: Optional[float] = None
        self._sent: Optional[int] = None
        self._last: Optional[float] = None

    def update(self, now: float, opening: bool, closing: bool) -> Optional[str]:
        """Liefert den naechsten SERVO-Befehl oder None, wenn sich nichts aendert."""
        dt = 0.05 if self._last is None else max(0.0, min(0.2, now - self._last))
        self._last = now
        if self.output == 0 or opening == closing:   # keine oder beide Tasten
            return None
        if self.us is None:
            self.us = float(self.open_us)
        target = self.open_us if opening else self.closed_us
        step = self.speed * dt
        self.us += max(-step, min(step, target - self.us))
        value = int(round(self.us / 5.0) * 5)
        if value == self._sent:
            return None
        self._sent = value
        return f"SERVO,{self.output},{value}"

    def text(self) -> str:
        if self.output == 0:
            return "Greifer: aus"
        if self.us is None:
            return f"Greifer S{self.output}: RT/C zu, LT/O auf (noch nicht bewegt)"
        span = self.closed_us - self.open_us
        percent = 0 if span == 0 else round(100 * (self.us - self.open_us) / span)
        return f"Greifer S{self.output}: {self._sent} us, {percent} % zu (auf {self.open_us}, zu {self.closed_us})"


def wait_for_joysticks(timeout_s: float = 2.0) -> int:
    """macOS meldet Controller erst nach ein paar Event-Durchlaeufen."""
    pygame.joystick.init()
    end = time.monotonic() + timeout_s
    while pygame.joystick.get_count() == 0 and time.monotonic() < end:
        pygame.event.pump()
        time.sleep(0.05)
    return pygame.joystick.get_count()


def list_joysticks() -> List[str]:
    """Initialize pygame just long enough to list connected joysticks."""
    wait_for_joysticks()
    names = []
    for index in range(pygame.joystick.get_count()):
        joystick = pygame.joystick.Joystick(index)
        joystick.init()
        names.append(
            f"{index}: {joystick.get_name()} "
            f"({joystick.get_numaxes()} axes, "
            f"{joystick.get_numbuttons()} buttons)"
        )
    return names


def select_joystick(requested_index: Optional[int]) -> pygame.joystick.Joystick:
    """Open one joystick. Fail clearly when none or several are present."""
    count = wait_for_joysticks()

    if count == 0:
        raise SystemExit(
            "No joystick detected. Plug it in and try again.\n"
            "List devices with: python3 laptop/joystick_pc.py --list"
        )

    index = 0 if requested_index is None else requested_index
    if requested_index is None and count > 1:
        print("Multiple joysticks detected:")
        for line in list_joysticks():
            print(f"  {line}")
        raise SystemExit("Unplug the extra pads, or plug in only one joystick.")

    if index < 0 or index >= count:
        raise SystemExit(
            f"Joystick index {index} is invalid. Detected {count} device(s)."
        )

    joystick = pygame.joystick.Joystick(index)
    joystick.init()
    print(
        f"Using joystick {index}: {joystick.get_name()} "
        f"({joystick.get_numaxes()} axes, {joystick.get_numbuttons()} buttons)"
    )
    return joystick


def apply_deadzone(value: float, deadzone: float) -> float:
    """Ignore stick noise near the center, then rescale the remaining travel."""
    if abs(value) <= deadzone:
        return 0.0
    sign = 1.0 if value > 0 else -1.0
    scaled = (abs(value) - deadzone) / (1.0 - deadzone)
    return sign * min(scaled, 1.0)


def read_axis(joystick: pygame.joystick.Joystick, axis_index: int) -> float:
    """Return one pygame axis in [-1, 1], or 0 if that axis does not exist."""
    if axis_index < 0 or axis_index >= joystick.get_numaxes():
        return 0.0
    value = joystick.get_axis(axis_index)
    return max(-1.0, min(1.0, value))


def to_control(value: float) -> int:
    """Convert a filtered stick value in [-1, 1] to -1000..1000."""
    return int(round(value * CONTROL_VALUE))


def button_pressed(joystick: pygame.joystick.Joystick, index: int) -> bool:
    """True when that button index exists and is currently held."""
    return index < joystick.get_numbuttons() and bool(joystick.get_button(index))


def trigger_pressed(joystick: pygame.joystick.Joystick, button_index: int, axis_index: int) -> bool:
    """LT/RT gedrueckt? Je nach System ist der Trigger eine Taste oder eine Achse."""
    if axis_index < joystick.get_numaxes() and joystick.get_axis(axis_index) > TRIGGER_THRESHOLD:
        return True
    return button_pressed(joystick, button_index)


def update_armed(joystick: pygame.joystick.Joystick, armed: bool) -> bool:
    """Start arms thrust; Back or SPACE disarms. Back wins if both are held."""
    keys = pygame.key.get_pressed()
    if button_pressed(joystick, BUTTON_BACK) or keys[pygame.K_SPACE]:
        return False
    if button_pressed(joystick, BUTTON_START):
        return True
    return armed


def read_joystick(
    joystick: pygame.joystick.Joystick,
    axes: dict,
    invert: dict,
    deadzone: float,
) -> Tuple[int, int, int, int]:
    """Map stick axes onto surge/sway/yaw/heave. Arming is handled separately."""
    pygame.event.pump()

    raw = {
        "surge": read_axis(joystick, axes["surge"]),
        "sway": read_axis(joystick, axes["sway"]),
        "yaw": read_axis(joystick, axes["yaw"]),
        "heave": read_axis(joystick, axes["heave"]),
    }

    if invert["surge"]:
        raw["surge"] = -raw["surge"]
    if invert["sway"]:
        raw["sway"] = -raw["sway"]
    if invert["yaw"]:
        raw["yaw"] = -raw["yaw"]
    if invert["heave"]:
        raw["heave"] = -raw["heave"]

    surge = to_control(apply_deadzone(raw["surge"], deadzone))
    sway = to_control(apply_deadzone(raw["sway"], deadzone))
    yaw = to_control(apply_deadzone(raw["yaw"], deadzone))
    heave = to_control(apply_deadzone(raw["heave"], deadzone))

    if joystick.get_numhats() > 0:
        hat_x, hat_y = joystick.get_hat(0)
        if hat_y > 0:
            heave = CONTROL_VALUE
        elif hat_y < 0:
            heave = -CONTROL_VALUE
        if hat_x > 0:
            yaw = CONTROL_VALUE
        elif hat_x < 0:
            yaw = -CONTROL_VALUE

    return surge, sway, yaw, heave


def control_payload(armed: bool, control: Tuple[int, int, int, int]) -> str:
    """Build the line sent to the Pi. Disarmed always means STOP."""
    if not armed:
        return "STOP\n"
    surge, sway, yaw, heave = control
    return f"C,{surge},{sway},{yaw},{heave}\n"


class PiLink:
    """TCP client that retries until the Pi bridge is reachable."""

    def __init__(self, host: str, tcp_port: int) -> None:
        self.host = host
        self.tcp_port = tcp_port
        self.sock: Optional[socket.socket] = None
        self._next_try = 0.0
        self._rx = b""

    def connected(self) -> bool:
        return self.sock is not None

    def close(self) -> None:
        if self.sock is None:
            return
        try:
            self.sock.close()
        except OSError:
            pass
        self.sock = None
        self._rx = b""

    def read_lines(self) -> List[str]:
        """Return complete lines the Pi forwarded from the ESP32 (e.g. SENS)."""
        if self.sock is None:
            return []
        try:
            while True:
                chunk = self.sock.recv(4096)
                if not chunk:
                    print("Pi closed the connection.")
                    self.close()
                    return []
                self._rx += chunk
        except (BlockingIOError, InterruptedError):
            pass
        except OSError as error:
            print(f"Pi link lost: {error}")
            self.close()
            return []
        lines = []
        while b"\n" in self._rx:
            raw, self._rx = self._rx.split(b"\n", 1)
            line = raw.decode("utf-8", errors="replace").strip()
            if line:
                lines.append(line)
        return lines

    def _try_connect(self) -> None:
        now = time.monotonic()
        if now < self._next_try:
            return
        self._next_try = now + RECONNECT_PAUSE_S
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(CONNECT_TIMEOUT_S)
        try:
            sock.connect((self.host, self.tcp_port))
        except OSError as error:
            sock.close()
            print(f"Waiting for Pi at {self.host}:{self.tcp_port} ({error})")
            return
        sock.settimeout(0.0)
        self.sock = sock
        print(f"Connected to Pi {self.host}:{self.tcp_port}")

    def send_line(self, payload: str) -> None:
        if self.sock is None:
            self._try_connect()
            if self.sock is None:
                return
        try:
            self.sock.sendall(payload.encode("ascii"))
        except OSError as error:
            print(f"Pi link lost: {error}")
            self.close()
            self._next_try = 0.0


def draw_attitude(screen: pygame.Surface, small: pygame.font.Font, sens: Optional[Sens],
                  rect: pygame.Rect) -> None:
    """3D-Quader mit der Lage des ROV (Roll/Pitch/Yaw aus der SENS-Zeile)."""
    pygame.draw.rect(screen, (30, 38, 48), rect, border_radius=8)
    screen.blit(small.render("Lage (IMU, Komplementaerfilter im ESP32)", True, (150, 165, 180)),
                (rect.x + 12, rect.y + 8))
    fresh = sens is not None and sens.roll is not None and sens.age() < 1.5
    if not fresh:
        screen.blit(small.render("keine IMU-Daten", True, (255, 150, 90)), (rect.x + 12, rect.y + 40))
        return
    center = (rect.centerx, rect.centery + 6)
    scale = rect.width * 0.21
    for points, color in cuboid_faces(sens.roll, sens.pitch, sens.yaw or 0.0, center, scale):
        pygame.draw.polygon(screen, color, points)
        pygame.draw.polygon(screen, (15, 18, 24), points, 2)
    start, tip = nose_line(sens.roll, sens.pitch, sens.yaw or 0.0, center, scale)
    pygame.draw.line(screen, (255, 235, 120), start, tip, 3)
    text = f"Roll {sens.roll:+6.1f}   Pitch {sens.pitch:+6.1f}   Yaw {sens.yaw or 0.0:+7.1f}"
    screen.blit(small.render(text, True, (220, 225, 230)), (rect.x + 12, rect.bottom - 30))


def draw_window(
    screen: pygame.Surface,
    font: pygame.font.Font,
    joystick: pygame.joystick.Joystick,
    control: Tuple[int, int, int, int],
    armed: bool,
    link: PiLink,
    axes: dict,
    last_sens: str = "",
    sens: Optional[Sens] = None,
    auto: Optional[Task1Autonomy] = None,
    sequence: Optional[dict] = None,
    vision_text: str = "",
    messages: Optional[deque] = None,
    fonts: Optional[dict] = None,
    gripper_text: str = "",
) -> None:
    """Show stick mapping, link state, sensors, attitude, holds and the Task-1 sequence."""
    screen.fill((22, 28, 36))
    small = fonts["small"] if fonts else pygame.font.Font(None, 26)
    big = fonts["big"] if fonts else pygame.font.Font(None, 54)

    arm_text = "ARMED" if armed else "DISARMED"
    arm_color = (120, 255, 150) if armed else (255, 120, 100)
    link_text = (
        f"Pi {link.host}:{link.tcp_port}  CONNECTED"
        if link.connected()
        else f"Pi {link.host}:{link.tcp_port}  DISCONNECTED"
    )
    link_color = (120, 255, 150) if link.connected() else (255, 120, 100)

    lines = [
        ("ROV Joystick → Raspberry Pi", (100, 200, 255)),
        (link_text, link_color),
        (f"Joystick: {joystick.get_name()}    {arm_text}", arm_color),
        (f"surge=axis{axes['surge']}  sway=axis{axes['sway']}  "
         f"yaw=axis{axes['yaw']}  heave=axis{axes['heave']}", (190, 200, 210)),
        ("Start (btn 9): arm    Back (btn 8) / SPACE: disarm", (255, 180, 100)),
        ("ESC: quit.  Z: zero depth + gyro (ROV still, at surface)   RT/C: Greifer zu   LT/O: auf", (235, 235, 235)),
        ("H/LB: Tiefe halten   J/RB: Kurs halten   T: Task-1-Automatik   N: Reihenfolge neu", (235, 235, 235)),
    ]

    y = 18
    for text, color in lines:
        surface = font.render(text, True, color)
        screen.blit(surface, (28, y))
        y += 36

    # Halte-Regler (nur Firmware Stage 6)
    if sens is not None and sens.stage6:
        d_text = f"Tiefe halten: {sens.hold_depth:.2f} m" if sens.hold_depth is not None else "Tiefe halten: aus"
        y_text = f"Kurs halten: {sens.hold_yaw:+.0f} Grad" if sens.hold_yaw is not None else "Kurs halten: aus"
        on = (120, 255, 150)
        off = (150, 160, 170)
        screen.blit(font.render(d_text, True, on if sens.hold_depth is not None else off), (28, y + 4))
        screen.blit(font.render(y_text, True, on if sens.hold_yaw is not None else off), (290, y + 4))
        screen.blit(small.render(f"Regler: auf/ab {sens.u_heave:+d}, drehen {sens.u_yaw:+d}", True, off), (545, y + 6))
    elif sens is not None:
        screen.blit(font.render("Firmware Stage 5: Halten/Automatik nicht verfuegbar (Stage 6 flashen)",
                                True, (255, 180, 100)), (28, y + 4))
    y += 44

    # Sensorwerte (Midterm "Sensor readout"), an "|" umgebrochen.
    for part in (last_sens or "SENS (no data yet)").split("|"):
        if part.strip().startswith(("hold=", "u=")):
            continue
        screen.blit(small.render(part.strip(), True, (190, 200, 210)), (28, y))
        y += 26

    draw_attitude(screen, small, sens, pygame.Rect(800, 18, 360, 290))
    if gripper_text:
        screen.blit(small.render(gripper_text, True, (255, 205, 60)), (700, 322))

    # Task 1: Reihenfolge vom Kamera-Server
    y = max(y + 10, 440)
    screen.blit(small.render("Task 1 Reihenfolge  " + vision_text, True, (150, 165, 180)), (28, y))
    if sequence and sequence.get("sequence"):
        confident = sequence.get("confident", [])
        x = 28
        for i, value in enumerate(sequence["sequence"]):
            sure = i < len(confident) and confident[i]
            text = "__" if value is None else str(value)
            color = (90, 100, 110) if value is None else ((255, 205, 60) if sure else (200, 140, 90))
            surface = big.render(text, True, color)
            screen.blit(surface, (x, y + 24))
            x += max(surface.get_width() + 22, 70)
        info = (f"{sequence.get('cycles', 0.0):.1f} Zyklen, Anfang "
                f"{'bekannt' if sequence.get('start_known') else 'noch unbekannt'}"
                f"{' - VOLLSTAENDIG' if sequence.get('complete') else ''}   (gelb = sicher)")
        screen.blit(small.render(info, True, (190, 200, 210)), (28, y + 72))
    if auto is not None and (auto.active or auto.status):
        color = (120, 255, 150) if auto.active else (255, 205, 60)
        screen.blit(font.render(f"Automatik [{auto.state}] {auto.status}", True, color), (28, y + 102))

    for i, message in enumerate(list(messages or [])[-3:]):
        screen.blit(small.render(message[:120], True, (150, 165, 180)), (28, 574 + 24 * i))

    payload = control_payload(armed, control).strip()
    if not link.connected():
        tx_text = f"TX: (not sent) {payload}"
        tx_color = (255, 160, 80)
    else:
        tx_text = f"TX: {payload}"
        tx_color = (120, 255, 150) if armed else (255, 100, 100)
    screen.blit(font.render(tx_text, True, tx_color), (28, 648))
    pygame.display.flip()


def run(host: str, tcp_port: int, vision_port: int = VISION_PORT,
        gripper: Optional[Gripper] = None, fox=None) -> None:
    """Read the joystick and stream packets to the Pi at 20 Hz."""
    pygame.init()
    pygame.display.set_caption("ROV Joystick → Raspberry Pi")
    screen = pygame.display.set_mode(WINDOW_SIZE)
    font = pygame.font.Font(None, 28)
    fonts = {"small": pygame.font.Font(None, 24), "big": pygame.font.Font(None, 54)}
    clock = pygame.time.Clock()
    joystick = select_joystick(None)
    link = PiLink(host, tcp_port)
    vision = VisionClient(host, vision_port) if vision_port else None
    if vision is not None:
        vision.start()
    gripper = gripper or Gripper()
    messages: deque = deque(maxlen=6)
    config_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), AUTONOMY_FILE)
    task1_config, man_config, config_notes = load_configs(config_path)
    man_config.grip_output = gripper.output or man_config.grip_output
    man_config.grip_open_us, man_config.grip_closed_us = gripper.open_us, gripper.closed_us
    auto = Task1Autonomy(task1_config)
    for text in config_notes:
        print(text)
        messages.append(text)

    def make_auto(key: str):
        """Neue Automatik fuer eine Taste; die Werte werden dabei frisch aus autonomie.json gelesen."""
        cfg1, cfg, _ = load_configs(config_path)
        cfg.grip_output = gripper.output or cfg.grip_output
        cfg.grip_open_us, cfg.grip_closed_us = gripper.open_us, gripper.closed_us
        if key == "1":
            return Task1Autonomy(cfg1)
        if key == "6":
            apply_approach(cfg1, cfg)                   # Strecke in m -> Fahrzeit aus den Kalibrierfahrten
            return Task1Autonomy(cfg1, approach=True)   # aus der Startzone: erst anfahren
        if key == "2":
            return BallPickup(cfg)
        if key == "3":
            return transit_run(cfg)
        if key == "4":
            return drop_run(cfg)
        if key == "5":
            return gate_run(cfg)
        if key == "b":
            return DiscDrop(load_object_config(config_path), cfg)
        if key == "v":
            return GatePass(load_object_config(config_path), cfg)
        if key == "u":
            return transit_drop(cfg, load_object_config(config_path))
        if key == "0":
            return build_mission(load_plan(config_path), cfg1, cfg, load_object_config(config_path))
        return calibration_run(cfg, {"7": 1.5, "8": 3.0, "9": 6.0}[key])

    def note(text: str) -> None:
        print(text)
        messages.append(text)
        if fox is not None:
            fox.log(text)

    if fox is not None and vision is not None:
        fox.start_camera(f"http://{host}:{vision_port}/stream")
    auto_name = ""

    capture = {"index": 0, "series": False, "prev": [False] * 4}

    def camera_action(action: str) -> None:
        """Foto, Serie oder Namenswechsel an den Kamera-Server schicken."""
        if vision is None:
            note("Kamera: kein Kamera-Server eingestellt")
            return
        if not vision.snapshot()[4]:
            note("Kamera-Server nicht erreichbar (bash live_view.sh --vision)")
            return
        if action in ("prev", "next"):
            capture["index"] = (capture["index"] + (1 if action == "next" else -1)) % len(CAPTURE_PREFIXES)
        prefix = CAPTURE_PREFIXES[capture["index"]]
        if action == "photo":
            vision.post(f"/snap?prefix={prefix}")
            note(f"Foto '{prefix}' aufgenommen")
        elif action == "series":
            capture["series"] = not capture["series"]
            vision.post(f"/series?on={int(capture['series'])}&prefix={prefix}")
            note(f"Serie '{prefix}' laeuft (1 Bild/s), B oder L stoppt" if capture["series"] else "Serie gestoppt")
        else:
            if capture["series"]:
                vision.post(f"/series?on=1&prefix={prefix}")
            note(f"Aufnahme-Name: {prefix}" + ("  (Serie laeuft weiter)" if capture["series"] else ""))

    print("DISARMED. Press Start (btn 9) to arm; Back (btn 8) to stop.")
    armed = False
    running = True
    last_sens = ""
    sens: Optional[Sens] = None
    prev_lb = prev_rb = False
    version_asked = False
    try:
        while running:
            zero_requested = False
            toggle_depth = toggle_yaw = reset_sequence = save_ball = False
            auto_key = ""
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                    running = False
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_z:
                    zero_requested = True
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_h:
                    toggle_depth = True
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_j:
                    toggle_yaw = True
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_t:
                    auto_key = "1"
                elif event.type == pygame.KEYDOWN and event.key in AUTO_KEYS:
                    auto_key = AUTO_KEYS[event.key]
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_k:
                    save_ball = True
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_p:
                    camera_action("photo")
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_l:
                    camera_action("series")
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_m:
                    camera_action("next")
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_n:
                    reset_sequence = True
                elif event.type == pygame.JOYDEVICEREMOVED:
                    print("Joystick disconnected.")
                    running = False

            fox_disarm = fox_stop = False
            if fox is not None:                  # Dienste aus der Foxglove-App wie Tasten behandeln
                for kind, value in fox.poll():
                    if kind == "auto":
                        if auto.active:
                            note("Foxglove: Automatik laeuft schon (erst rov/automatik_aus)")
                        else:
                            auto_key = value
                    elif kind == "auto_off":
                        fox_stop = True
                    elif kind == "disarm":
                        fox_disarm = True
                    elif kind == "hold":
                        toggle_depth, toggle_yaw = toggle_depth or value == "D", toggle_yaw or value == "Y"
                    elif kind == "zero":
                        zero_requested = True
                    elif kind == "sequence_reset":
                        reset_sequence = True
                    elif kind == "camera":
                        camera_action(value)
                    elif kind == "note":
                        note(value)

            control = read_joystick(joystick, AXIS_MAP, AXIS_INVERT, DEADZONE)
            lb, rb = button_pressed(joystick, BUTTON_LB), button_pressed(joystick, BUTTON_RB)
            toggle_depth = toggle_depth or (lb and not prev_lb)
            toggle_yaw = toggle_yaw or (rb and not prev_rb)
            prev_lb, prev_rb = lb, rb
            ball_depth = False
            for slot, (button, action) in enumerate(((BUTTON_PHOTO, "photo"), (BUTTON_SERIES, "series"),
                                                     (BUTTON_BALL_DEPTH, "balltiefe"), (BUTTON_PREFIX_NEXT, "next"))):
                down = button_pressed(joystick, button)
                if down and not capture["prev"][slot]:
                    if action == "balltiefe":
                        ball_depth = True
                    else:
                        camera_action(action)
                capture["prev"][slot] = down

            was_connected = link.connected()
            if not link.connected():
                link._try_connect()
                if link.connected() and not was_connected:
                    armed = False
                    version_asked = False
                    print("Reconnected. DISARMED until Start.")

            prev_armed = armed
            armed = update_armed(joystick, armed)
            if not link.connected() or fox_disarm:
                armed = False
            if armed and not prev_armed:
                print("ARMED")
            elif (not armed) and prev_armed:
                print("DISARMED")

            now = time.monotonic()
            extra: List[str] = []
            stage6 = sens is not None and sens.stage6 and sens.age(now) < 2.0
            if toggle_depth or toggle_yaw:
                if not stage6:
                    note("Halten braucht Firmware Stage 6 (bash flash_via_pi.sh --stage 6)")
                elif not armed:
                    note("Halten geht nur ARMED (Start druecken); DISARMED sendet STOP und schaltet es ab")
                else:
                    if toggle_depth:
                        extra.append("HOLD,D,0" if sens.hold_depth is not None else "HOLD,D,1")
                    if toggle_yaw:
                        extra.append("HOLD,Y,0" if sens.hold_yaw is not None else "HOLD,Y,1")
            if ball_depth:
                target = load_configs(config_path)[1].ball_depth_m     # frisch lesen: Wert gilt ohne Neustart
                if not stage6:
                    note("Tiefe halten braucht Firmware Stage 6")
                elif not armed:
                    note("Tiefe halten geht nur ARMED (Start druecken)")
                elif auto.active:
                    note("Automatik laeuft: X ohne Wirkung")
                elif target <= 0:
                    note("manoever.ball_depth_m fehlt in autonomie.json")
                else:
                    extra.append(f"HOLD,D,1,{target:.2f}")
                    note(f"Tiefe halten auf {target:.2f} m (Ballhoehe am Rack); LB schaltet es wieder aus")
            if reset_sequence and vision is not None:
                vision.post("/sequence/reset")
                note("Task-1-Reihenfolge neu begonnen")

            det, det_time, sequence, health, vision_ok = ({}, 0.0, {}, {}, False)
            if vision is not None:
                det, det_time, sequence, health, vision_ok = vision.snapshot()

            # Automatik: Taste schaltet um; Stick, Back oder DISARM brechen ab.
            if save_ball:
                ball = det.get("ball") if vision_ok else None
                if not ball:
                    note("K: kein Ball im Bild (Ball in den Greifer legen, Kamera-Server muss laufen)")
                else:
                    width, height = float(det.get("width") or 640), float(det.get("height") or 480)
                    values = {"ball_x": round(ball["x"] / width, 3), "ball_y": round(ball["y"] / height, 3),
                              "ball_r": round(ball["r"] / width, 3)}
                    save_values(config_path, "manoever", values)
                    note(f"Ball-Ziel gespeichert in {AUTONOMY_FILE}: {values}")
            if fox_stop and auto.active:
                auto.stop("Automatik aus (Foxglove)")
                note(auto.status)
            if auto_key:
                if auto.active:
                    auto.stop("Automatik aus (Taste)")
                    note(auto.status)
                elif not armed:
                    note("Automatik geht nur ARMED")
                elif auto_key in ("1", "2", "6", "b", "v", "0", "u") and not vision_ok:
                    note("Diese Automatik braucht den Kamera-Server (bash live_view.sh --vision)")
                else:
                    auto = make_auto(auto_key)
                    auto_name = auto_key
                    extra.extend(auto.start(now, sens if stage6 else None))
                    if auto.active and auto_key in ("1", "6", "0"):
                        vision.post("/sequence/reset")
                        vision.post("/mode?yolo=0")   # volle Bildrate fuer die Tags
                    note(f"Automatik: {auto.status}")
            command = control
            if auto.active:
                if not armed or any(value != 0 for value in control):
                    auto.stop("Automatik abgebrochen (Pilot hat eingegriffen)")
                    note(auto.status)
                else:
                    was_state = auto.state
                    command, more = auto.step(now, sens, det, det_time, sequence)
                    extra.extend(more)
                    for line in more:            # Greifer-Anzeige mitfuehren
                        if line.startswith("SERVO,"):
                            gripper.us = float(line.split(",")[2])
                            gripper._sent = int(gripper.us)
                    if auto.state != was_state:
                        note(f"Automatik [{auto.state}] {auto.status}")
            elif fox is not None and armed and not any(control):
                # Teleop-Panel der Foxglove-App: nur ARMED, nur ohne Stick und ohne Automatik
                command = fox.drive() or control

            # Greifer: unabhaengig von ARMED (bewegt keine Thruster)
            keys = pygame.key.get_pressed()
            grip_command = gripper.update(
                now,
                opening=trigger_pressed(joystick, BUTTON_LT, AXIS_LT) or bool(keys[pygame.K_o]),
                closing=trigger_pressed(joystick, BUTTON_RT, AXIS_RT) or bool(keys[pygame.K_c]),
            )
            if grip_command:
                extra.append(grip_command)

            payload = control_payload(armed, command)
            if link.connected():
                if not version_asked:
                    link.send_line("VERSION\n")
                    version_asked = True
                if zero_requested:
                    link.send_line("ZERO\n")
                link.send_line(payload)
                for line in extra:
                    link.send_line(line + "\n")

            for line in link.read_lines():
                if line.startswith("SENS"):
                    last_sens = line
                    sens = parse_sens(line) or sens
                else:
                    print(f"ESP32: {line}")
                    messages.append(f"ESP32: {line}")
                    if fox is not None:
                        fox.log(line, name="esp32")

            if vision is None:
                vision_text = "(Kamera-Server abgeschaltet)"
            elif not vision_ok:
                vision_text = "(Kamera-Server nicht erreichbar)"
            else:
                vision_text = f"({health.get('fps', '?')} Bilder/s" + \
                    (f", Pi {health.get('temp_c')} C" if health.get("temp_c") is not None else "") + \
                    (" GEDROSSELT" if health.get("throttled") else "") + ")"
            draw_window(
                screen, font, joystick, command, armed, link, AXIS_MAP, last_sens,
                sens=sens, auto=auto, sequence=sequence if vision_ok else None,
                vision_text=vision_text, messages=messages, fonts=fonts,
                gripper_text=gripper.text(),
            )
            if fox is not None:
                fox.publish(armed=armed, connected=link.connected(), sens=sens, pilot=control, command=command,
                            auto=auto, auto_name=rov_foxglove.AUTO_NAMES.get(auto_name, ""),
                            gripper_us=gripper.us, gripper_open_us=gripper.open_us,
                            gripper_closed_us=gripper.closed_us)
                fox.publish_vision(det, det_time, sequence, health, vision_ok)
            clock.tick(SEND_RATE_HZ)
    finally:
        if fox is not None:
            fox.close()
        if vision is not None:
            if capture["series"]:            # Serie nicht weiterlaufen lassen (fuellt die SD-Karte des Pi)
                vision.post("/series?on=0")
                time.sleep(0.5)
            vision.stop()
        if link.connected():
            try:
                link.send_line("STOP\n")
                time.sleep(0.05)
            except OSError:
                pass
        link.close()
        pygame.quit()
        print("STOP sent (if linked). Closed.")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Send joystick commands to the Raspberry Pi TCP bridge."
    )
    parser.add_argument(
        "--host",
        help="Raspberry Pi IP on the ethernet link, e.g. 192.168.2.1",
    )
    parser.add_argument(
        "--tcp-port",
        type=int,
        default=TCP_PORT,
        help=f"Pi TCP port, default {TCP_PORT}",
    )
    parser.add_argument(
        "--vision-port",
        type=int,
        default=VISION_PORT,
        help=f"Kamera-Server auf dem Pi (camera_stream.py), default {VISION_PORT}; 0 = aus",
    )
    parser.add_argument("--grip-output", type=int, default=GRIPPER_OUTPUT,
                        help="Greifer-Servo an S7 oder S8 (7/8), 0 = kein Greifer")
    parser.add_argument("--grip-open", type=int, default=GRIPPER_OPEN_US,
                        help="Pulsbreite fuer 'ganz offen' in us")
    parser.add_argument("--grip-closed", type=int, default=GRIPPER_CLOSED_US,
                        help="Pulsbreite fuer 'Ball gefasst' in us")
    parser.add_argument(
        "--list",
        action="store_true",
        help="list joysticks and exit",
    )
    parser.add_argument("--foxglove", action="store_true",
                        help="Daten an die Foxglove-App geben (ws://localhost:8770), siehe rov_foxglove.py")
    parser.add_argument("--foxglove-steuern", action="store_true",
                        help="zusaetzlich das Teleop-Panel der Foxglove-App fahren lassen (nur ARMED, ohne Stick)")
    parser.add_argument("--foxglove-port", type=int, default=rov_foxglove.PORT,
                        help=f"Port fuer die Foxglove-App, default {rov_foxglove.PORT}")
    parser.add_argument("--foxglove-mcap", default="", metavar="DATEI",
                        help="alles zusaetzlich in eine MCAP-Datei schreiben (spaeter in Foxglove abspielbar)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    if args.list:
        pygame.init()
        pygame.joystick.init()
        names = list_joysticks()
        print("Joysticks:")
        print("\n".join(f"  {name}" for name in names) if names else "  (none)")
        pygame.quit()
        return

    if not args.host:
        raise SystemExit(
            "Specify the Pi address, for example:\n"
            "  python3 laptop/joystick_pc.py --host 192.168.2.1"
        )

    config_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), AUTONOMY_FILE)
    fox = rov_foxglove.from_args(args.foxglove, config_path, args.foxglove_steuern, args.foxglove_mcap,
                                 args.foxglove_port)
    try:
        run(args.host, args.tcp_port, args.vision_port,
            Gripper(args.grip_output, args.grip_open, args.grip_closed),
            fox if fox is not None and fox.active else None)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        pygame.quit()


if __name__ == "__main__":
    main()
