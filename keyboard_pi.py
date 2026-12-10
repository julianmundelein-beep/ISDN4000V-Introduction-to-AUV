"""ROV keyboard controller over the tether (PC -> TCP -> Raspberry Pi -> ESP32).

Same keys and protocol as keyboard_control.py, but instead of a USB serial
port it connects to Pi/joystick_pi.py on the Raspberry Pi:

    C,surge,sway,yaw,heave\n   (each -1000..1000, sent at 20 Hz)
    STOP\n

Lines coming back from the ESP32 (READY, SENS ..., errors) are forwarded by
the Pi and shown in the window and the terminal.

Mit Firmware Stage 6: H = Tiefe halten an/aus, J = Kurs halten an/aus
(SPACE = STOP schaltet beides ab).

Greifer (Servo an S7): G halten = oeffnen, T halten = schliessen, loslassen =
bleibt stehen. Endlagen wie in joystick_pc.py oder per --grip-open/--grip-closed.

Usage:
    python3.13 keyboard_pi.py --host <Pi-IP>
    python3.13 keyboard_pi.py --host <Pi-IP> --level 200     Trockentest: Tasten geben nur 20 % Schub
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

from joystick_pc import GRIPPER_CLOSED_US, GRIPPER_OPEN_US, GRIPPER_OUTPUT, Gripper
from rov_telemetry import parse_sens


CONTROL_VALUE = 1000
SEND_RATE_HZ = 20
TCP_PORT = 5005
CONNECT_TIMEOUT_S = 2.0
RECONNECT_PAUSE_S = 1.0
WINDOW_SIZE = (900, 700)


def axis(positive: bool, negative: bool, level: int = CONTROL_VALUE) -> int:
    """Convert a positive/negative key pair to -level, 0, or level."""
    return (int(positive) - int(negative)) * level


def read_keyboard(level: int = CONTROL_VALUE) -> Tuple[int, int, int, int, bool]:
    """Read keyboard state and return surge, sway, yaw, heave, emergency."""
    keys = pygame.key.get_pressed()

    surge = axis(keys[pygame.K_w], keys[pygame.K_s], level)
    sway = axis(keys[pygame.K_d], keys[pygame.K_a], level)
    yaw = axis(keys[pygame.K_e], keys[pygame.K_q], level)
    heave = axis(keys[pygame.K_r], keys[pygame.K_f], level)
    emergency = bool(keys[pygame.K_SPACE])

    return surge, sway, yaw, heave, emergency


class PiLink:
    """TCP connection to the Pi bridge with automatic reconnect."""

    def __init__(self, host: str, tcp_port: int) -> None:
        self.host = host
        self.tcp_port = tcp_port
        self.sock: Optional[socket.socket] = None
        self.rx_buffer = b""
        self.next_attempt = 0.0

    @property
    def connected(self) -> bool:
        return self.sock is not None

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None
        self.rx_buffer = b""

    def ensure_connected(self) -> None:
        if self.sock is not None or time.monotonic() < self.next_attempt:
            return
        self.next_attempt = time.monotonic() + RECONNECT_PAUSE_S
        try:
            sock = socket.create_connection(
                (self.host, self.tcp_port), timeout=CONNECT_TIMEOUT_S
            )
        except OSError as error:
            print(f"Waiting for Pi at {self.host}:{self.tcp_port} ({error})")
            return
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.setblocking(False)
        self.sock = sock
        print(f"Connected to Pi {self.host}:{self.tcp_port}")

    def send_line(self, payload: str) -> None:
        if self.sock is None:
            return
        try:
            self.sock.sendall(payload.encode("ascii"))
        except OSError as error:
            print(f"Pi link lost: {error}")
            self.close()

    def read_lines(self) -> List[str]:
        """Return complete lines received from the Pi (ESP32 output)."""
        if self.sock is None:
            return []
        try:
            while True:
                chunk = self.sock.recv(4096)
                if not chunk:
                    print("Pi closed the connection.")
                    self.close()
                    return []
                self.rx_buffer += chunk
        except BlockingIOError:
            pass
        except OSError as error:
            print(f"Pi link lost: {error}")
            self.close()
            return []

        lines = []
        while b"\n" in self.rx_buffer:
            raw, self.rx_buffer = self.rx_buffer.split(b"\n", 1)
            line = raw.decode("utf-8", errors="replace").strip()
            if line:
                lines.append(line)
        return lines


def draw_window(
    screen: pygame.Surface,
    font: pygame.font.Font,
    small: pygame.font.Font,
    control: Tuple[int, int, int, int],
    emergency: bool,
    link: PiLink,
    last_sens: str,
    gripper_text: str = "",
    level: int = CONTROL_VALUE,
) -> None:
    """Draw key instructions, link state, command and latest sensor line."""
    screen.fill((22, 28, 36))

    link_text = (
        f"Pi: {link.host}:{link.tcp_port} connected"
        if link.connected
        else f"Pi: {link.host}:{link.tcp_port} NOT CONNECTED"
    )
    link_color = (120, 255, 150) if link.connected else (255, 100, 100)

    lines = [
        ("ROV Keyboard Controller (via Pi)", (100, 200, 255)),
        (link_text, link_color),
        ("W / S : forward / backward", (235, 235, 235)),
        ("A / D : left / right", (235, 235, 235)),
        ("Q / E : yaw left / yaw right", (235, 235, 235)),
        ("R / F : up / down", (235, 235, 235)),
        ("Z : zero depth + gyro   SPACE : emergency stop   ESC : quit", (255, 180, 100)),
        ("H : Tiefe halten   J : Kurs halten   (Firmware Stage 6)", (235, 235, 235)),
        ("G / T : Greifer auf / zu (halten)", (235, 235, 235)),
        (f"{gripper_text}   |   Schub pro Taste: {level / 10:.0f} %", (190, 200, 210)),
    ]

    y = 22
    for text, color in lines:
        surface = font.render(text, True, color)
        screen.blit(surface, (28, y))
        y += 38

    surge, sway, yaw, heave = control
    command = f"C,{surge},{sway},{yaw},{heave}"
    status_color = (255, 100, 100) if emergency else (120, 255, 150)
    status_text = "STOP" if emergency else command
    surface = font.render(f"TX: {status_text}", True, status_color)
    screen.blit(surface, (28, y + 8))

    # Sensor line, split at "|" so it fits the window.
    y += 60
    parts = [part.strip() for part in (last_sens or "SENS (no data yet)").split("|")]
    for part in parts:
        surface = small.render(part, True, (190, 200, 210))
        screen.blit(surface, (28, y))
        y += 28

    pygame.display.flip()


def run(host: str, tcp_port: int, level: int = CONTROL_VALUE,
        gripper: Optional[Gripper] = None) -> None:
    link = PiLink(host, tcp_port)
    level = max(50, min(CONTROL_VALUE, int(level)))
    if gripper is None:
        gripper = Gripper()

    pygame.init()
    pygame.display.set_caption("ROV Keyboard Controller (via Pi)")
    screen = pygame.display.set_mode(WINDOW_SIZE)
    font = pygame.font.Font(None, 30)
    small = pygame.font.Font(None, 26)
    clock = pygame.time.Clock()

    last_sens = ""
    running = True
    try:
        while running:
            zero_requested = False
            hold_keys = []
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                    running = False
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_z:
                    zero_requested = True
                elif event.type == pygame.KEYDOWN and event.key in (pygame.K_h, pygame.K_j):
                    hold_keys.append("D" if event.key == pygame.K_h else "Y")

            link.ensure_connected()

            surge, sway, yaw, heave, emergency = read_keyboard(level)
            control = (surge, sway, yaw, heave)
            keys = pygame.key.get_pressed()
            grip_command = gripper.update(time.monotonic(), bool(keys[pygame.K_g]), bool(keys[pygame.K_t]))

            if zero_requested:
                link.send_line("ZERO\n")
            if emergency:
                link.send_line("STOP\n")
            else:
                link.send_line(f"C,{surge},{sway},{yaw},{heave}\n")
            if grip_command:
                link.send_line(grip_command + "\n")
            sens = parse_sens(last_sens) if last_sens else None
            for axis_name in hold_keys:
                if sens is None or not sens.stage6:
                    print("Halten braucht Firmware Stage 6 (bash flash_via_pi.sh --stage 6)")
                    continue
                active = sens.hold_depth if axis_name == "D" else sens.hold_yaw
                link.send_line(f"HOLD,{axis_name},{0 if active is not None else 1}\n")

            for line in link.read_lines():
                if line.startswith("SENS"):
                    last_sens = line
                else:
                    print(f"ESP32: {line}")

            draw_window(screen, font, small, control, emergency, link, last_sens,
                        gripper.text(), level)
            clock.tick(SEND_RATE_HZ)
    finally:
        link.send_line("STOP\n")
        link.close()
        pygame.quit()
        print("STOP sent. Connection closed.")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Control the ROV over the tether via the Raspberry Pi bridge."
    )
    parser.add_argument("--host", required=True, help="IP address of the Raspberry Pi")
    parser.add_argument(
        "--tcp-port",
        type=int,
        default=TCP_PORT,
        help=f"Pi TCP port, default {TCP_PORT}",
    )
    parser.add_argument("--level", type=int, default=CONTROL_VALUE,
                        help="Fahrbefehl pro Taste, 50..1000 (Trockentest: 200)")
    parser.add_argument("--grip-output", type=int, default=GRIPPER_OUTPUT,
                        help="Servo-Ausgang des Greifers: 7, 8 oder 0 = kein Greifer")
    parser.add_argument("--grip-open", type=int, default=GRIPPER_OPEN_US, help="Servo-Wert ganz offen")
    parser.add_argument("--grip-closed", type=int, default=GRIPPER_CLOSED_US, help="Servo-Wert Greifstellung")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    try:
        run(args.host, args.tcp_port, args.level,
            Gripper(args.grip_output, args.grip_open, args.grip_closed))
    except KeyboardInterrupt:
        print("\nInterrupted.")


if __name__ == "__main__":
    main()
