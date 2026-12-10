"""Einzelne Befehle ueber den Pi an den ESP32 schicken und die Antwort zeigen.

Beispiele (Laufrichtung am Becken umdrehen, wird im ESP32 gespeichert):
    python3.13 rov_cmd.py DIRS               aktuelle Richtungen
    python3.13 rov_cmd.py DIR,6,+1           Thruster 6 auf +1
    python3.13 rov_cmd.py DIR,2,-1 DIRS      mehrere Befehle nacheinander
    python3.13 rov_cmd.py ZERO               Tiefe und Gyro nullen
    python3.13 rov_cmd.py GAIN               Schub-Ausgleich anzeigen
    python3.13 rov_cmd.py GAIN,100,120       Pulse unter Neutral 20 % staerker
    python3.13 rov_cmd.py TGAIN,3,100,150    Thruster 3: ueber Neutral 100 %, unter 150 %
    python3.13 rov_cmd.py SERVO,7,1500       Greifer-Servo an Ausgang S7 (oder 8 fuer S8; 500..2500 us, 0 = aus)
Steuerprogramm (joystick_pc/keyboard_pi) vorher beenden.

Ohne Pi, ESP32 direkt per USB am Laptop:
    python3.13 rov_cmd.py --port /dev/cu.usbserial-2130 SERVO,7,1500
    python3.13 rov_cmd.py --port /dev/cu.usbserial-2130         Befehle nacheinander eintippen
Beim Oeffnen der USB-Verbindung startet der ESP32 neu (ca. 3 s). Ohne Befehle
auf der Kommandozeile bleibt die Verbindung offen und nimmt Eingaben an.
"""

import argparse
import socket
import time


class TcpLink:
    def __init__(self, host: str, port: int) -> None:
        self.sock = socket.create_connection((host, port), timeout=3)
        self.sock.settimeout(0.2)

    def write(self, data: bytes) -> None:
        self.sock.sendall(data)

    def read(self) -> bytes:
        try:
            return self.sock.recv(4096)
        except socket.timeout:
            return b""

    def close(self) -> None:
        self.sock.close()


class SerialLink:
    """ESP32 direkt per USB. Das Oeffnen loest einen Neustart aus, deshalb erst warten."""

    def __init__(self, port: str, boot_wait: float = 3.5) -> None:
        import serial  # pyserial, nur fuer diesen Weg noetig
        self.ser = serial.Serial(port, 115200, timeout=0.2)
        print(f"{port} offen, warte {boot_wait:.1f} s auf den Start des ESP32 ...")
        end = time.time() + boot_wait
        boot = b""
        while time.time() < end:
            boot += self.ser.read(4096)
        for line in boot.decode("utf-8", errors="replace").splitlines():
            if line.startswith(("READY", "VERSION", "ERR")) or "PCA9685" in line:
                print(" ", line)

    def write(self, data: bytes) -> None:
        self.ser.write(data)

    def read(self) -> bytes:
        return self.ser.read(4096)

    def close(self) -> None:
        self.ser.close()


def run_command(link, command: str, wait: float = 1.0) -> None:
    link.write((command.strip() + "\n").encode("ascii", errors="ignore"))
    buffer = b""
    if command.strip().upper() == "YAWCAL":
        wait = max(wait, 2.5)      # die Firmware dreht 1,3 s und antwortet erst danach
    end = time.time() + wait
    while time.time() < end:
        buffer += link.read()
    for line in buffer.decode("utf-8", errors="replace").splitlines():
        if line and not line.startswith("SENS"):
            print(line)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("commands", nargs="*", help="z. B. DIRS oder DIR,6,+1; ohne Befehle: eintippen")
    parser.add_argument("--host", default="192.168.2.2")
    parser.add_argument("--tcp-port", type=int, default=5005)
    parser.add_argument("--port", default="", help="ESP32 direkt per USB, z. B. /dev/cu.usbserial-130 (ohne Pi)")
    args = parser.parse_args()

    link = SerialLink(args.port) if args.port else TcpLink(args.host, args.tcp_port)
    try:
        for command in args.commands:
            run_command(link, command)
        if not args.commands:
            print("Befehle eintippen (z. B. SERVO,7,1500), leere Zeile oder Strg-D beendet.")
            while True:
                try:
                    command = input("> ").strip()
                except EOFError:
                    break
                if not command:
                    break
                run_command(link, command, wait=0.6)
    finally:
        link.close()


if __name__ == "__main__":
    main()
