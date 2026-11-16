#!/usr/bin/env python3
"""PC-side ROV joystick client.

Reads a USB joystick on this computer and sends the same packets the
ESP32 already understands:

    C,surge,sway,yaw,heave\\n
    STOP\\n

over TCP to the Raspberry Pi bridge (scripts/joystick_pi.py).

Keep AXIS_MAP / AXIS_INVERT in sync with joystick_control.py after you
calibrate. This program does not open a serial port.

Zusaetze fuer das Final Demo (brauchen Firmware Stage 6 auf dem ESP32; mit
Stage 5 laeuft die Handsteuerung unveraendert weiter):
    H / LB   Tiefe halten an/aus          J / RB   Kurs halten an/aus
    T        Task-1-Automatik an/aus (vor dem Display stehen bleiben und die
             Tag-Reihenfolge mitlesen; jede Stickbewegung bricht ab)
    N        Task-1-Reihenfolge neu beginnen
Die 3D-Lageanzeige (SLAM-Lab) zeigt Roll/Pitch/Yaw aus der SENS-Zeile; die
Tag-Reihenfolge kommt vom Kamera-Server des Pi (camera_stream.py --vision).
"""

import argparse
import socket
import time
from collections import deque
from typing import List, Optional, Tuple

from rov_autonomy import Task1Autonomy, VisionClient
from rov_telemetry import Sens, cuboid_faces, nose_line, parse_sens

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

# Same mapping as scripts/joystick_control.py.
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
            "List devices with: python3 scripts/joystick_pc.py --list"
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
        ("ESC: quit.  Z: zero depth + gyro (ROV still, at surface)", (235, 235, 235)),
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


def run(host: str, tcp_port: int, vision_port: int = VISION_PORT) -> None:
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
    auto = Task1Autonomy()
    messages: deque = deque(maxlen=6)

    def note(text: str) -> None:
        print(text)
        messages.append(text)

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
            toggle_depth = toggle_yaw = toggle_auto = reset_sequence = False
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
                    toggle_auto = True
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_n:
                    reset_sequence = True
                elif event.type == pygame.JOYDEVICEREMOVED:
                    print("Joystick disconnected.")
                    running = False

            control = read_joystick(joystick, AXIS_MAP, AXIS_INVERT, DEADZONE)
            lb, rb = button_pressed(joystick, BUTTON_LB), button_pressed(joystick, BUTTON_RB)
            toggle_depth = toggle_depth or (lb and not prev_lb)
            toggle_yaw = toggle_yaw or (rb and not prev_rb)
            prev_lb, prev_rb = lb, rb

            was_connected = link.connected()
            if not link.connected():
                link._try_connect()
                if link.connected() and not was_connected:
                    armed = False
                    version_asked = False
                    print("Reconnected. DISARMED until Start.")

            prev_armed = armed
            armed = update_armed(joystick, armed)
            if not link.connected():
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
            if reset_sequence and vision is not None:
                vision.post("/sequence/reset")
                note("Task-1-Reihenfolge neu begonnen")

            det, det_time, sequence, health, vision_ok = ({}, 0.0, {}, {}, False)
            if vision is not None:
                det, det_time, sequence, health, vision_ok = vision.snapshot()

            # Task-1-Automatik: T schaltet um; Stick, Back oder DISARM brechen ab.
            if toggle_auto:
                if auto.active:
                    auto.stop("Automatik aus (Taste T)")
                elif not armed:
                    note("Automatik geht nur ARMED")
                elif not vision_ok:
                    note("Automatik braucht den Kamera-Server (bash live_view.sh --vision)")
                else:
                    extra.extend(auto.start(now, sens if stage6 else None))
                    if auto.active:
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
                    if auto.state != was_state:
                        note(f"Automatik [{auto.state}] {auto.status}")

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
            )
            clock.tick(SEND_RATE_HZ)
    finally:
        if vision is not None:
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
    parser.add_argument(
        "--list",
        action="store_true",
        help="list joysticks and exit",
    )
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
            "  python3 scripts/joystick_pc.py --host 192.168.2.1"
        )

    try:
        run(args.host, args.tcp_port, args.vision_port)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        pygame.quit()


if __name__ == "__main__":
    main()
