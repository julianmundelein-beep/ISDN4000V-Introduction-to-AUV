#!/usr/bin/env python3
"""PC-side ROV joystick client.

Reads a USB joystick on this computer and sends the same packets the
ESP32 already understands:

    C,surge,sway,yaw,heave\\n
    STOP\\n

over TCP to the Raspberry Pi bridge (scripts/joystick_pi.py).

Keep AXIS_MAP / AXIS_INVERT in sync with joystick_control.py after you
calibrate. This program does not open a serial port.
"""

import argparse
import socket
import time
from typing import List, Optional, Tuple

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
WINDOW_SIZE = (820, 500)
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


def draw_window(
    screen: pygame.Surface,
    font: pygame.font.Font,
    joystick: pygame.joystick.Joystick,
    control: Tuple[int, int, int, int],
    armed: bool,
    link: PiLink,
    axes: dict,
    last_sens: str = "",
) -> None:
    """Show stick mapping and whether the Pi is connected."""
    screen.fill((22, 28, 36))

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
    ]

    y = 22
    for text, color in lines:
        surface = font.render(text, True, color)
        screen.blit(surface, (28, y))
        y += 42

    # Sensorwerte (Midterm "Sensor readout"), an "|" umgebrochen.
    small = pygame.font.Font(None, 26)
    sy = 292
    for part in (last_sens or "SENS (no data yet)").split("|"):
        screen.blit(small.render(part.strip(), True, (190, 200, 210)), (28, sy))
        sy += 30

    payload = control_payload(armed, control).strip()
    if not link.connected():
        tx_text = f"TX: (not sent) {payload}"
        tx_color = (255, 160, 80)
    else:
        tx_text = f"TX: {payload}"
        tx_color = (120, 255, 150) if armed else (255, 100, 100)
    screen.blit(font.render(tx_text, True, tx_color), (28, 430))
    pygame.display.flip()


def run(host: str, tcp_port: int) -> None:
    """Read the joystick and stream packets to the Pi at 20 Hz."""
    pygame.init()
    pygame.display.set_caption("ROV Joystick → Raspberry Pi")
    screen = pygame.display.set_mode(WINDOW_SIZE)
    font = pygame.font.Font(None, 28)
    clock = pygame.time.Clock()
    joystick = select_joystick(None)
    link = PiLink(host, tcp_port)

    print("DISARMED. Press Start (btn 9) to arm; Back (btn 8) to stop.")
    armed = False
    running = True
    last_sens = ""
    try:
        while running:
            zero_requested = False
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                    running = False
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_z:
                    zero_requested = True
                elif event.type == pygame.JOYDEVICEREMOVED:
                    print("Joystick disconnected.")
                    running = False

            control = read_joystick(joystick, AXIS_MAP, AXIS_INVERT, DEADZONE)
            was_connected = link.connected()
            if not link.connected():
                link._try_connect()
                if link.connected() and not was_connected:
                    armed = False
                    print("Reconnected. DISARMED until Start.")

            prev_armed = armed
            armed = update_armed(joystick, armed)
            if not link.connected():
                armed = False
            if armed and not prev_armed:
                print("ARMED")
            elif (not armed) and prev_armed:
                print("DISARMED")

            payload = control_payload(armed, control)
            if link.connected():
                if zero_requested:
                    link.send_line("ZERO\n")
                link.send_line(payload)

            for line in link.read_lines():
                if line.startswith("SENS"):
                    last_sens = line
                else:
                    print(f"ESP32: {line}")

            draw_window(
                screen, font, joystick, control, armed, link, AXIS_MAP, last_sens
            )
            clock.tick(SEND_RATE_HZ)
    finally:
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
        run(args.host, args.tcp_port)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        pygame.quit()


if __name__ == "__main__":
    main()
