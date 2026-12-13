#!/usr/bin/env python3
"""Pruefung der Pi-Bridge ohne Pi und ohne ESP32.

Ein Pseudo-Terminal spielt den ESP32 (seriell), ein lokaler TCP-Client den
Laptop. Geprueft wird: welche Befehle durchgelassen werden, dass ESP32-Zeilen
vollstaendig (nie halb) beim Laptop ankommen und dass ohne Pakete STOP kommt.

    python3.13 tests/test_bridge.py
"""
import os
import socket
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / "pi"))
import joystick_pi as bridge   # noqa: E402

GOOD = ["C,0,0,0,0", "C,-1000,1000,5,-7", "STOP", "0", "status", "ZERO", "DIRS", "GAIN", "GAIN,120,120",
        "TGAIN,3,100,125", "DIR,6,-1", "SERVO,7,1500", "servo,8,0", "SERVO,7,2500", "VERSION", "HOLD", "HOLD,0", "HOLD,D,1", "HOLD,D,0", "hold,d,1,0.80",
        "HOLD,Y,1", "HOLD,Y,1,-90", "HOLD,Y,0", "PID", "PID,D,2600,400,3000", "PID,Y,26,5,18.5",
        "EXPO,D,1.5", "DBC,Y,40", "YAWCAL", "YSIGN,-1", "YSIGN,+1", "RATE,25", "I2CSTART", "I2CSTOP", "I2CSCAN"]
BAD = ["", "C,0,0,0", "C,2000,0,0,0", "C,a,0,0,0", "HOLD,D,1,9", "HOLD,X,1", "HOLD,D,2", "PID,D,-1,0,0",
       "PID,D,1,2", "PID,Z,1,2,3", "EXPO,D,5", "DBC,Y,500", "YSIGN,2", "RATE,0", "RATE,500", "GAIN,10,10",
       "TGAIN,9,100,100", "DIR,7,1", "SERVO,6,1500", "SERVO,0,1500", "SERVO,7,3000", "SERVO,7,-5", "reboot", "HOLD,D,1,0.5;rm", "PID,D,1e9,0,0", "I2CSTART,1"]


def main() -> int:
    failures = 0
    for cmd in GOOD:
        if not bridge.valid_command(cmd):
            print("FEHLER: abgelehnt, sollte erlaubt sein:", repr(cmd)); failures += 1
    for cmd in BAD:
        if bridge.valid_command(cmd):
            print("FEHLER: erlaubt, sollte abgelehnt sein:", repr(cmd)); failures += 1
    print(f"Befehlsfilter: {len(GOOD)} erlaubte und {len(BAD)} verbotene Befehle geprueft")

    master, slave = os.openpty()
    received = bytearray()

    def fake_esp():
        while True:
            try:
                data = os.read(master, 4096)
            except OSError:
                return
            received.extend(data)

    threading.Thread(target=fake_esp, daemon=True).start()
    bridge.BOOT_WAIT_S = 0.1
    port = 5600 + os.getpid() % 300
    threading.Thread(target=bridge.run, args=(os.ttyname(slave), "127.0.0.1", port), daemon=True).start()
    time.sleep(0.6)
    client = socket.create_connection(("127.0.0.1", port), timeout=2)
    client.sendall(b"C,100,0,0,0\nhold,d,1,0.80\nreboot\nPID,D,2600,400,3000\n")
    time.sleep(0.2)
    # ESP32 sendet eine Zeile in zwei Teilen: darf nicht als zwei Zeilen ankommen
    sens = "SENS depth=0.412m p=1053.4mbar T=27.1C | roll=1.0 pitch=-2.0 yaw=33.0 deg | hold=D:0.80,Y:off | u=12,0"
    os.write(master, sens[:40].encode())
    time.sleep(0.15)
    os.write(master, (sens[40:] + "\nHOLD D:0.80 Y:off\n").encode())
    for k in range(200):   # Rohdatenstrom, schnell hintereinander
        os.write(master, f"I2C,100,{k},68=00112233445566778899AABBCCDD,76=001122334455\n".encode())
    time.sleep(0.5)
    client.settimeout(0.5)
    got = b""
    try:
        while True:
            chunk = client.recv(65536)
            if not chunk:
                break
            got += chunk
    except OSError:
        pass
    lines = got.decode().splitlines()
    forwarded = bytes(received).decode()
    checks = [
        ("Fahrbefehl weitergegeben", "C,100,0,0,0\n" in forwarded),
        ("HOLD in Grossschreibung weitergegeben", "HOLD,D,1,0.80\n" in forwarded),
        ("PID weitergegeben", "PID,D,2600,400,3000\n" in forwarded),
        ("unbekannter Befehl verworfen", "reboot" not in forwarded.lower()),
        ("geteilte SENS-Zeile kommt als eine Zeile an", sens in lines),
        ("keine halbe Zeile", all(l == sens or l.startswith(("HOLD", "I2C,100,")) for l in lines)),
        ("alle 200 Rohdaten-Zeilen vollstaendig", sum(1 for l in lines if l.startswith("I2C,100,") and l.endswith("76=001122334455")) == 200),
    ]
    time.sleep(0.5)   # keine Pakete mehr -> Bridge muss STOP schicken
    checks.append(("STOP nach Funkstille", bytes(received).decode().rstrip().endswith("STOP")))
    for name, ok in checks:
        print(("OK     " if ok else "FEHLER ") + name)
        failures += 0 if ok else 1
    print("ALLE OK" if failures == 0 else f"{failures} FEHLER")
    return failures


if __name__ == "__main__":
    sys.exit(main())
