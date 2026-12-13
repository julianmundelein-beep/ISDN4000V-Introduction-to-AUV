"""ROV keyboard upper-level controller.

Keyboard state is converted to the common serial protocol:
    C,surge,sway,yaw,heave\n

Each axis ranges from -1000 to 1000. The program sends commands at 20 Hz,
which keeps the ESP32 watchdog alive while a key is held.
"""

import argparse
import sys
import time
from typing import List, Optional, Tuple

try:
    import pygame
except ModuleNotFoundError:
    raise SystemExit(
        "Missing pygame. Install dependencies with:\n"
        "  python3 -m pip install pygame pyserial"
    )

try:
    import serial
    from serial.tools import list_ports
except ModuleNotFoundError:
    raise SystemExit(
        "Missing pyserial. Install dependencies with:\n"
        "  python3 -m pip install pygame pyserial"
    )


CONTROL_VALUE = 1000
SEND_RATE_HZ = 20
BAUD_RATE = 115200
WINDOW_SIZE = (760, 430)


def available_ports() -> List[str]:
    """Return serial port device names visible to pyserial."""
    return [port.device for port in list_ports.comports()]


def select_port(requested_port: Optional[str]) -> str:
    """Use the requested port or auto-select when only one port is present."""
    ports = available_ports()

    if requested_port:
        if requested_port not in ports:
            print(f"Warning: {requested_port} is not in the detected port list.")
        return requested_port

    if len(ports) == 1:
        print(f"Auto-selected serial port: {ports[0]}")
        return ports[0]

    if not ports:
        raise SystemExit(
            "No serial ports detected. Connect the ESP32 and try again."
        )

    print("Multiple serial ports detected:")
    for port in ports:
        print(f"  {port}")
    raise SystemExit(
        "Specify the ESP32 port, for example:\n"
        "  python3.13 laptop/keyboard_control.py "
        "--port /dev/cu.usbserial-0001"
    )


def axis(positive: bool, negative: bool) -> int:
    """Convert a positive/negative key pair to -1000, 0, or 1000."""
    return (int(positive) - int(negative)) * CONTROL_VALUE


def read_keyboard() -> Tuple[int, int, int, int, bool]:
    """Read keyboard state and return surge, sway, yaw, heave, emergency."""
    keys = pygame.key.get_pressed()

    surge = axis(keys[pygame.K_w], keys[pygame.K_s])
    sway = axis(keys[pygame.K_d], keys[pygame.K_a])
    yaw = axis(keys[pygame.K_e], keys[pygame.K_q])
    heave = axis(keys[pygame.K_r], keys[pygame.K_f])
    emergency = bool(keys[pygame.K_SPACE])

    return surge, sway, yaw, heave, emergency


def read_serial_messages(port: serial.Serial) -> None:
    """Print complete status lines currently waiting from the ESP32."""
    while port.in_waiting:
        line = port.readline().decode("utf-8", errors="replace").strip()
        if line:
            print(f"ESP32: {line}")


def draw_window(
    screen: pygame.Surface,
    font: pygame.font.Font,
    control: Tuple[int, int, int, int],
    emergency: bool,
    port_name: str,
) -> None:
    """Draw key instructions and the current control command."""
    screen.fill((22, 28, 36))

    lines = [
        ("ROV Keyboard Controller", (100, 200, 255)),
        (f"Serial: {port_name} @ {BAUD_RATE}", (190, 200, 210)),
        ("W / S : forward / backward", (235, 235, 235)),
        ("A / D : left / right", (235, 235, 235)),
        ("Q / E : yaw left / yaw right", (235, 235, 235)),
        ("R / F : up / down", (235, 235, 235)),
        ("SPACE : emergency stop", (255, 180, 100)),
        ("ESC : quit safely", (235, 235, 235)),
    ]

    y = 25
    for text, color in lines:
        surface = font.render(text, True, color)
        screen.blit(surface, (28, y))
        y += 39

    surge, sway, yaw, heave = control
    command = f"C,{surge},{sway},{yaw},{heave}"
    status_color = (255, 100, 100) if emergency else (120, 255, 150)
    status_text = "STOP" if emergency else command
    surface = font.render(f"TX: {status_text}", True, status_color)
    screen.blit(surface, (28, 365))

    pygame.display.flip()


def send_stop(port: serial.Serial) -> None:
    """Send an explicit stop before closing the serial connection."""
    port.write(b"STOP\n")
    port.flush()


def run(port_name: str) -> None:
    """Open the serial port and run the keyboard event loop."""
    port = serial.Serial(
        port=port_name,
        baudrate=BAUD_RATE,
        timeout=0,
        write_timeout=0.2,
    )

    # Opening a USB serial port often resets the ESP32. Allow it to boot and
    # hold neutral long enough for all ESCs to arm.
    print("Serial connected. Waiting 2.5 seconds for ESP32/ESC startup...")
    time.sleep(2.5)
    port.reset_input_buffer()

    pygame.init()
    pygame.display.set_caption("ROV Keyboard Controller")
    screen = pygame.display.set_mode(WINDOW_SIZE)
    font = pygame.font.Font(None, 30)
    clock = pygame.time.Clock()

    running = True
    try:
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                    running = False

            surge, sway, yaw, heave, emergency = read_keyboard()
            control = (surge, sway, yaw, heave)

            if emergency:
                payload = "STOP\n"
            else:
                payload = f"C,{surge},{sway},{yaw},{heave}\n"

            port.write(payload.encode("ascii"))
            read_serial_messages(port)
            draw_window(screen, font, control, emergency, port_name)
            clock.tick(SEND_RATE_HZ)
    finally:
        try:
            send_stop(port)
        finally:
            port.close()
            pygame.quit()
            print("STOP sent. Serial port closed.")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Control the ROV over an ESP32 USB serial connection."
    )
    parser.add_argument(
        "--port",
        help="ESP32 serial port, e.g. /dev/cu.usbserial-0001 or COM3",
    )
    parser.add_argument(
        "--list",
        action="store_true",
        help="list serial ports and exit",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    if args.list:
        ports = available_ports()
        if ports:
            print("\n".join(ports))
        else:
            print("No serial ports detected.")
        return

    port_name = select_port(args.port)
    try:
        run(port_name)
    except serial.SerialException as error:
        raise SystemExit(f"Serial error: {error}") from error
    except KeyboardInterrupt:
        print("\nInterrupted.")


if __name__ == "__main__":
    main()
