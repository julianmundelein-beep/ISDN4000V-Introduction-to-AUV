"""Einzelne Befehle ueber den Pi an den ESP32 schicken und die Antwort zeigen.

Beispiele (Laufrichtung am Becken umdrehen, wird im ESP32 gespeichert):
    python3.13 rov_cmd.py DIRS               aktuelle Richtungen
    python3.13 rov_cmd.py DIR,6,+1           Thruster 6 auf +1
    python3.13 rov_cmd.py DIR,2,-1 DIRS      mehrere Befehle nacheinander
    python3.13 rov_cmd.py ZERO               Tiefe und Gyro nullen
    python3.13 rov_cmd.py GAIN               Schub-Ausgleich anzeigen
    python3.13 rov_cmd.py GAIN,100,120       Pulse unter Neutral 20 % staerker
    python3.13 rov_cmd.py TGAIN,3,100,150    Thruster 3: ueber Neutral 100 %, unter 150 %
Steuerprogramm (joystick_pc/keyboard_pi) vorher beenden.
"""

import argparse
import socket
import time


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("commands", nargs="+", help="z. B. DIRS oder DIR,6,+1")
    parser.add_argument("--host", default="192.168.2.2")
    parser.add_argument("--tcp-port", type=int, default=5005)
    args = parser.parse_args()

    sock = socket.create_connection((args.host, args.tcp_port), timeout=3)
    sock.settimeout(0.2)
    buffer = b""
    for command in args.commands:
        sock.sendall((command.strip() + "\n").encode("ascii"))
        end = time.time() + 1.0
        while time.time() < end:
            try:
                chunk = sock.recv(4096)
                if not chunk:
                    break
                buffer += chunk
            except socket.timeout:
                pass
        for line in buffer.decode("utf-8", errors="replace").splitlines():
            if line and not line.startswith("SENS"):
                print(line)
        buffer = b""
    sock.close()


if __name__ == "__main__":
    main()
