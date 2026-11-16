#!/usr/bin/env python3
"""Prueft, ob das unveraenderte Kursskript joystick_pi(+sensor_viz).py den
Rohdatenstrom von Stage 6 (I2CSTART) versteht und richtige Werte daraus rechnet.

    python3 check_raw_stream.py <kursskript.py> <raw_stream.txt>
Erwartet werden die Werte aus fw_test.cpp: 1100 mbar, 0,1 g auf x, 10,2 dps um z.
"""
import importlib.util
import sys

spec = importlib.util.spec_from_file_location("course_pi", sys.argv[1])
course = importlib.util.module_from_spec(spec)
spec.loader.exec_module(course)

sensors = course.EspSensors()
sensors.print_samples = False
samples = []
sensors.on_sample = samples.append
with open(sys.argv[2], "rb") as handle:
    sensors.feed(handle.read())

ok = True
def check(cond, text):
    global ok
    print(("PASS  " if cond else "FAIL  ") + text)
    ok = ok and cond

check(sensors.baro_kind == "ms5837" and sensors.prom is not None, "Kursskript erkennt MS5837 und liest die Kalibrierung")
check(len(samples) >= 90, f"Kursskript dekodiert die Messzeilen ({len(samples)})")
if samples:
    imu, mbar = samples[-1]
    check(mbar is not None and abs(mbar - 1100.0) < 0.5, f"Druck stimmt: {mbar} mbar (Soll 1100)")
    check(imu is not None and abs(imu[0] - 0.1) < 0.01 and abs(imu[2] - 1.0) < 0.01, f"Beschleunigung stimmt: {imu[0]:.3f} / {imu[2]:.3f} g")
    check(imu is not None and abs(imu[5] - 10.2) < 0.05, f"Drehrate stimmt: {imu[5]:.2f} dps (Soll 10,2 inkl. Nullpunktfehler)")
sys.exit(0 if ok else 1)
