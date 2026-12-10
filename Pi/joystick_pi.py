#!/usr/bin/env python3
"""Raspberry Pi serial bridge for the ROV.

Listens on TCP for packets from scripts/joystick_pc.py and forwards them
to the ESP32 USB serial port:

    C,surge,sway,yaw,heave\\n
    STOP\\n

This program does not read a joystick. If the PC disconnects or stops
sending for TCP_TIMEOUT_S, it writes STOP so the thrusters go neutral.
"""

import argparse
import re
import select
import socket
import time
from typing import List, Optional, Tuple

try:
    import serial
    from serial.tools import list_ports
except ModuleNotFoundError:
    raise SystemExit(
        "Missing pyserial. Install with:\n"
        "  python3 -m pip install pyserial"
    )


BAUD_RATE = 115200
TCP_PORT = 5005
TCP_TIMEOUT_S = 0.30
SELECT_TIMEOUT_S = 0.05
BOOT_WAIT_S = 2.5

ALLOWED_BARE = {
    "STOP", "STATUS", "ZERO", "SCAN", "DIRS", "DIRRESET", "GAIN", "TGAIN", "0",
    # Stage 6 (Tiefe/Kurs halten, Kurs-Rohdatenstrom); Stage 5 antwortet darauf mit ERR.
    "VERSION", "HOLD", "PID", "YAWCAL", "I2CSTART", "I2CSTOP", "I2CSCAN",
}

_NUM = r"[+-]?\d+(?:\.\d+)?"
# Stage-6-Befehle mit Werten: (Muster, Pruefung der Zahlen). Die Firmware prueft
# die Grenzen ebenfalls; hier wird nur Unsinn gar nicht erst weitergegeben.
STAGE6_PATTERNS = [
    (re.compile(r"^HOLD,0$"), lambda v: True),
    (re.compile(r"^HOLD,[DY],[01]$"), lambda v: True),
    (re.compile(rf"^HOLD,D,1,({_NUM})$"), lambda v: 0.0 <= v[0] <= 3.0),
    (re.compile(rf"^HOLD,Y,1,({_NUM})$"), lambda v: -360.0 <= v[0] <= 360.0),
    (re.compile(rf"^PID,[DY],({_NUM}),({_NUM}),({_NUM})$"), lambda v: all(0.0 <= x <= 20000.0 for x in v)),
    (re.compile(rf"^EXPO,[DY],({_NUM})$"), lambda v: 1.0 <= v[0] <= 2.5),
    (re.compile(rf"^DBC,[DY],({_NUM})$"), lambda v: 0.0 <= v[0] <= 200.0),
    (re.compile(r"^YSIGN,([+-]?1)$"), lambda v: True),
    (re.compile(r"^RATE,(\d{1,2})$"), lambda v: 1 <= v[0] <= 50),
]


def valid_stage6(command: str) -> bool:
    for pattern, check in STAGE6_PATTERNS:
        match = pattern.match(command)
        if match:
            return check([float(g) for g in match.groups()])
    return False


def available_ports() -> List[str]:
    """Return serial port device names visible to pyserial."""
    return [port.device for port in list_ports.comports()]


def preferred_ports() -> List[str]:
    """Prefer USB serial devices over Bluetooth / unrelated ports."""
    ports = available_ports()
    usbish = [
        device
        for device in ports
        if any(token in device for token in ("USB", "ACM", "usbserial", "wchusb", "SLAB"))
    ]
    # Nur echte USB-Seriell-Ports; interne UARTs (z. B. /dev/ttyAMA10 am Pi 5)
    # sind nie der ESP32.
    return usbish


def select_port(requested_port: Optional[str]) -> str:
    """Use the requested port, or auto-select when only one USB port is present."""
    ports = preferred_ports()

    if requested_port:
        all_ports = available_ports()
        if requested_port not in all_ports:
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
        "  python3 scripts/joystick_pi.py --port /dev/ttyUSB0"
    )


def valid_command(line: str) -> bool:
    """Accept only the ESP32 control protocol, nothing else."""
    command = line.strip()
    if not command:
        return False
    if command.upper() in ALLOWED_BARE or command == "0":
        return True
    if valid_stage6(command.upper().replace(" ", "")):
        return True
    servo = re.fullmatch(r"SERVO,([78]),(\d{1,4})", command.upper().replace(" ", ""))
    if servo:  # Greifer-Servo an Ausgang S7 oder S8; 0 = Signal aus
        pulse = int(servo.group(2))
        return pulse == 0 or 500 <= pulse <= 2500
    if command.upper().startswith("TGAIN,"):
        parts = command.split(",")
        return (
            len(parts) in (3, 4)
            and parts[1].strip() in {"1", "2", "3", "4", "5", "6"}
            and all(
                part.strip().isdigit() and 50 <= int(part) <= 200
                for part in parts[2:]
            )
        )
    if command.upper().startswith("GAIN,"):
        parts = command.split(",")
        return len(parts) == 3 and all(
            part.strip().isdigit() and 50 <= int(part) <= 200 for part in parts[1:]
        )
    if command.upper().startswith("DIR,"):
        parts = command.split(",")
        return (
            len(parts) == 3
            and parts[1].strip() in {"1", "2", "3", "4", "5", "6"}
            and parts[2].strip() in {"1", "+1", "-1"}
        )
    if not command.startswith("C,"):
        return False
    parts = command.split(",")
    if len(parts) != 5:
        return False
    try:
        values = [int(part) for part in parts[1:]]
    except ValueError:
        return False
    return all(-1000 <= value <= 1000 for value in values)


def send_stop(port: serial.Serial) -> None:
    """Drive the ESP32 to neutral. Safe to call more than once."""
    try:
        port.write(b"STOP\n")
        port.flush()
    except serial.SerialException as error:
        print(f"Serial write failed: {error}")


_serial_rx = bytearray()


def read_serial_messages(
    port: serial.Serial, client: Optional[socket.socket] = None
) -> None:
    """Print status lines from the ESP32 and forward them to the PC client.

    Liest alle wartenden Bytes und gibt nur vollstaendige Zeilen weiter. (Ein
    readline() ohne Timeout lieferte halbe Zeilen, sobald die ESP32-Zeile noch
    nicht ganz angekommen war.) Messwert-Zeilen (SENS, I2C-Rohdaten) kommen
    nicht ins Journal.
    """
    try:
        waiting = port.in_waiting
        if not waiting:
            return
        _serial_rx.extend(port.read(waiting))
    except (serial.SerialException, OSError):
        return
    if len(_serial_rx) > 65536:          # ESP32 sendet Muell ohne Zeilenende
        del _serial_rx[:-1024]
    out = []
    while True:
        end = _serial_rx.find(b"\n")
        if end < 0:
            break
        line = bytes(_serial_rx[:end]).decode("utf-8", errors="replace").strip()
        del _serial_rx[:end + 1]
        if not line or line == "OK STOP":
            continue
        if not (line.startswith("SENS") or (line.startswith("I2C,") and not line.startswith("I2C,init"))):
            print(f"ESP32: {line}")
        out.append(line)
    if client is not None and out:
        try:
            client.sendall(("\n".join(out) + "\n").encode("utf-8"))
        except OSError:
            pass


def close_client(client: Optional[socket.socket]) -> None:
    if client is None:
        return
    try:
        client.close()
    except OSError:
        pass


def handle_client_data(
    client: socket.socket,
    buffer: bytes,
    port: serial.Serial,
) -> Tuple[Optional[socket.socket], bytes, bool]:
    """Read TCP bytes. Returns (client or None, leftover buffer, got_command)."""
    try:
        chunk = client.recv(1024)
    except OSError as error:
        print(f"PC socket error: {error}")
        close_client(client)
        send_stop(port)
        return None, b"", False

    if not chunk:
        print("PC disconnected.")
        close_client(client)
        send_stop(port)
        print("STOP sent.")
        return None, b"", False

    buffer += chunk
    got_command = False
    while b"\n" in buffer:
        raw, buffer = buffer.split(b"\n", 1)
        line = raw.decode("utf-8", errors="replace")
        if not valid_command(line):
            print(f"Ignored: {line.strip()!r}")
            continue
        command = line.strip().upper().replace(" ", "")
        if command == "0":
            command = "STOP"
        try:
            port.write((command + "\n").encode("ascii"))
        except serial.SerialException as error:
            print(f"Serial write failed: {error}")
            break
        got_command = True
    return client, buffer, got_command


def run(port_name: str, listen: str, tcp_port: int) -> None:
    """Accept one PC client at a time and forward lines to the ESP32."""
    port = serial.Serial(
        port=port_name,
        baudrate=BAUD_RATE,
        timeout=0,
        write_timeout=0.2,
    )
    print("Serial connected. Waiting 2.5 seconds for ESP32/ESC startup...")
    time.sleep(BOOT_WAIT_S)
    port.reset_input_buffer()
    send_stop(port)

    # "::" lauscht auf IPv6 und IPv4 zugleich. Ohne DHCP hat der Pi am
    # LAN-Kabel nur eine IPv6-Adresse (raspberrypi.local).
    family = socket.AF_INET6 if ":" in listen else socket.AF_INET
    server = socket.socket(family, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if family == socket.AF_INET6:
        server.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
    server.bind((listen, tcp_port))
    server.listen(1)
    server.setblocking(False)
    print(f"Listening on {listen}:{tcp_port}. Waiting for joystick_pc.py ...")

    client: Optional[socket.socket] = None
    buffer = b""
    last_rx = 0.0
    stopped_after_idle = True

    try:
        while True:
            readers = [server]
            if client is not None:
                readers.append(client)
            readable, _, _ = select.select(readers, [], [], SELECT_TIMEOUT_S)

            for ready in readable:
                if ready is server:
                    conn, addr = server.accept()
                    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    conn.setblocking(False)
                    if client is not None:
                        print("Replacing previous PC connection.")
                        close_client(client)
                        send_stop(port)
                    client = conn
                    buffer = b""
                    last_rx = time.monotonic()
                    stopped_after_idle = False
                    print(f"PC connected: {addr[0]}:{addr[1]}")
                elif client is not None:
                    client, buffer, got_command = handle_client_data(
                        client, buffer, port
                    )
                    if got_command:
                        last_rx = time.monotonic()
                        stopped_after_idle = False

            if client is not None and not stopped_after_idle:
                if time.monotonic() - last_rx > TCP_TIMEOUT_S:
                    send_stop(port)
                    stopped_after_idle = True
                    print("No packet from PC; STOP sent.")

            read_serial_messages(port, client)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        close_client(client)
        send_stop(port)
        port.close()
        server.close()
        print("STOP sent. Serial port closed.")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Forward PC joystick TCP packets to the ESP32 serial port."
    )
    parser.add_argument(
        "--port",
        help="ESP32 serial port, e.g. /dev/ttyUSB0 or /dev/ttyACM0",
    )
    parser.add_argument(
        "--listen",
        default="::",
        help="TCP bind address, default :: (IPv6 and IPv4)",
    )
    parser.add_argument(
        "--tcp-port",
        type=int,
        default=TCP_PORT,
        help=f"TCP listen port, default {TCP_PORT}",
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
        print("Serial ports:")
        print("\n".join(ports) if ports else "  (none)")
        return

    port_name = select_port(args.port)
    try:
        run(port_name, args.listen, args.tcp_port)
    except serial.SerialException as error:
        raise SystemExit(f"Serial error: {error}") from error


if __name__ == "__main__":
    main()
