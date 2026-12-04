# ISDN4000V – Introduction to AUV (HKUST)

Firmware und Steuerprogramme für unser 6-Thruster-ROV.

## Aufbau

```
Joystick → PC (joystick_pc.py) → TCP :5005 → Raspberry Pi (Pi/joystick_pi.py) → USB-Serial → ESP32 → PCA9685 → ESCs → Thruster
```

| Pfad | Inhalt |
|---|---|
| `ESP/ROV_ESP32/` | PlatformIO-Projekt für das ESP32. Standard ist `src/main.cpp` (= Stage 5, Remote Control + Sensoren); Stage 6 (Tiefe/Kurs halten) hat ein eigenes Build-Ziel `stage6`. |
| `keyboard_control.py` | Tastatursteuerung direkt über USB-Serial (WASD/QE/RF, Leertaste = Stopp). |
| `keyboard_pi.py` | Tastatursteuerung über das Tether: PC → TCP :5005 → Pi → ESP32. Zeigt die `SENS`-Zeilen an, Z = Tiefe/Gyro nullen. |
| `joystick_pc.py` | Gamepad am PC, sendet per TCP an den Pi. Zeigt Sensorwerte, 3D-Lage (SLAM-Lab), Halte-Regler und die Task-1-Reihenfolge; Task-1-Automatik (Taste T). |
| `rov_telemetry.py` | `SENS`-Zeilen auswerten, 3D-Quader für die Lageanzeige. |
| `rov_autonomy.py` | Task 1 ohne Handsteuerung: Abfrage des Kamera-Servers, Positionshaltung vor dem Display. |
| `predive_check.py` | Pre-Dive-Check nach Project Plan: Verbindung, eingestellte Werte, Sensoren, Kamera, optional Schwebe- und Motor-Test. |
| `rov_cmd.py` | Einzelne Befehle an den ESP32 (`DIRS`, `GAIN`, `PID`, `YAWCAL` …). |
| `flash_via_pi.sh` | Firmware über den Pi flashen, `--stage 5` (Standard) oder `--stage 6`. |
| `tests/` | Tests ohne Hardware für Bridge, Steuerprogramm, Automatik und Pre-Dive-Check. |
| `Pi/joystick_pi.py` | Bridge auf dem Raspberry Pi: TCP → Serial, mit Timeout-Stopp; schickt die Ausgaben des ESP32 (z. B. `SENS`) an den PC zurück. |
| `CLAUDE.md` | Projektnotizen inkl. Kalibrierung und offener Punkte. |

## Stages (Firmware)

| Datei | Zweck |
|---|---|
| `0_PCA9685OutputCheck.cpp` | Einzelnen Ausgang testen (f/r/n) |
| `1_ThrusterTrimAdjust.cpp` | Neutralwert eines ESC in Ticks finden (+/−/p) |
| `2_ThrusterChannelMapping.cpp` | Jeden Thruster einzeln laufen lassen (1–6, 0 = Stopp) |
| `3_ThrusterMotionMatrix.cpp` | Ganze Bewegungen testen (F/B/L/R/Q/E/U/D, I1–I6 invertieren) |
| `4_RemoteControl.cpp` | Live-Steuerung: `C,surge,sway,yaw,heave` (−1000..1000), `STOP`, Watchdog 500 ms |
| `5_RemoteControlSensors.cpp` | Stage 4 + Sensorauslesung (Midterm „Sensor readout“): I²C-Scan beim Start, MS5837-Tiefe (Modell automatisch, Null an der Oberfläche), MPU6050 (Roll/Pitch/Yaw, Beschleunigung, Drehrate); Zeile `SENS …` alle 200 ms; Befehle `ZERO`, `SCAN`. Benötigt `bluerobotics/BlueRobotics MS5837 Library` (in `platformio.ini`). Läuft auf dem ROV (Pooltests Oktober 2026). |
| `6_Autonomy.cpp` | Stage 5 + Regelung fürs Final Demo: Tiefe halten und Kurs halten (PID mit 50 Hz im ESP32), Lage per Komplementärfilter mit fester Abtastrate, Drucksensor ohne Blockieren (20 Hz), optional der Rohdatenstrom des Kurses (`I2CSTART`). Kalibrierung, Richtungen, GAIN/TGAIN und Mischer sind identisch zu Stage 5 (per Test verglichen). Regelungskern: `include/rov_control.h`. **Am PC getestet, am ROV noch nicht.** |

## Kalibrierung (Neutralwerte 2026-10-10, Richtungen und Schub-Ausgleich aus den Pooltests 24./25.10.2026)

| Thruster | Position | Kanal | Neutral (µs) | direction | TGAIN über/unter Neutral |
|---|---|---:|---:|---:|---:|
| T1 | vorne links | 8 (S1) | 1650 | +1 | 100/100 |
| T2 | vorne rechts | 9 (S2) | 1646 | −1 | 100/100 |
| T3 | hinten links | 10 (S3) | 1636 | +1 | 100/125 |
| T4 | hinten rechts | 11 (S4) | 1641 | +1 | 100/100 |
| T5 | oben links | 13 (S6) | 1646 | +1 | 100/100 |
| T6 | oben rechts | 12 (S5) | 1641 | −1 | 100/100 |

GAIN 120/120. T5/T6 sind vertauscht montiert, daher die getauschten Kanäle. Diese Werte stehen als Standard im Code von Stage 5 und Stage 6; `predive_check.py` prüft, ob sie im ESP32 aktiv sind.

## Nutzung

```bash
# Firmware bauen und hochladen (im Ordner ESP/ROV_ESP32)
pio run -t upload --upload-port /dev/cu.usbserial-XXX
pio device monitor            # 115200 Baud; vor dem nächsten Upload mit Ctrl+C beenden

# Tastatursteuerung (benötigt: pip install pygame pyserial)
python3.13 keyboard_control.py --port /dev/cu.usbserial-XXX   # python3 (3.15) hat kein pygame
```

## Betrieb über das Tether (Pool)

ESP32 per USB am Pi, Pi per LAN-Kabel (Adapter an der Box) am Laptop. Benutzer `pi`.

| Gerät | Adresse am LAN-Kabel |
|---|---|
| Pi | **192.168.2.2** (fest, nach `setup_pi.sh`); zusätzlich `raspberrypi.local` über IPv6 |
| Laptop | **192.168.2.10**, Maske 255.255.255.0, manuell (Systemeinstellungen → Netzwerk → USB-LAN-Adapter → Details → TCP/IP) |

> **VPN:** NordVPN blockiert IPv6 komplett, also auch `raspberrypi.local`. Über die feste IPv4 `192.168.2.2` geht es mit VPN (getestet 2026-10-24: Laptop → Pi → ESP32 und zurück). Sonst VPN trennen; für den Betrieb wird kein Internet gebraucht. `setup_pi.sh` selbst läuft nur mit getrenntem VPN (nutzt `raspberrypi.local`).

### Einmalig: Pi einrichten
```bash
bash setup_pi.sh          # fragt zweimal nach dem Pi-Passwort
```
Kopiert `Pi/joystick_pi.py` auf den Pi, richtet den Dienst `rov-bridge` ein (startet bei jedem Einschalten, neu bei fehlendem/abgestürztem ESP32) und gibt `eth0` die feste IP 192.168.2.2 (`Pi/60-rov-eth0.yaml`). Danach erreichbar mit `bash setup_pi.sh 192.168.2.2`.

### Im Pool (ohne Internet)
1. Laptop-LAN-Adapter auf 192.168.2.10 (manuell). Falls die Verbindung nicht klappt: VPN trennen.
2. LAN-Kabel Laptop ↔ Box, Pi und ESP32 mit Strom versorgen, ~1 min warten (Pi bootet, Bridge startet selbst).
3. Prüfen, ob der Pi da ist: `ping -c 2 192.168.2.2`
4. Steuerung starten: `python3.13 keyboard_pi.py --host 192.168.2.2` (Tastatur) oder `python3.13 joystick_pc.py --host 192.168.2.2` (Controller am Laptop, Start = entsperren)
   - Fenster zeigt „connected“ und die `SENS`-Werte. WASD/QE/RF fahren, Leertaste = Stopp, Z = Tiefe/Gyro nullen, ESC = beenden.
5. Kabel ab oder Programm beendet → Pi schickt nach 0,3 s STOP, ESP32 stoppt zusätzlich nach 0,5 s selbst.

### Laufrichtung am Becken korrigieren (ohne Box öffnen)
Steuerprogramm beenden, dann z. B.:
```bash
python3.13 rov_cmd.py DIRS          # aktuelle Richtungen T1..T6
python3.13 rov_cmd.py DIR,6,+1      # T6 umdrehen (+1 oder -1), wird im ESP32 gespeichert
```
**Schräglauf bei Vorwärtsfahrt** (Propeller in eine Drehrichtung schwächer): `python3.13 rov_cmd.py GAIN,<über>,<unter>` in Prozent (50–200), z. B. `GAIN,100,120`. Wird es schlimmer, andersherum (`GAIN,120,100`). `GAIN` zeigt den aktuellen Wert. Anhaltspunkt: Beim Blue Robotics T200 (Lab-4-Folien zeigen diesen Typ) liegt der Rückwärtsschub bei ca. 76–79 % des Vorwärtsschubs (12 V: 3,71 vs. 2,92 kgf; 16 V: 5,25 vs. 4,1 kgf), Ausgleich also etwa 125–130 % auf der schwachen Seite. Quelle: bluerobotics.com, T200 Technical Details.

**Einzelner Thruster schwächer** (ROV dreht beim Vorwärts- oder Seitwärtsfahren): `python3.13 rov_cmd.py TGAIN,<n>,<über>,<unter>` in Prozent je PWM-Seite (50–200; `TGAIN,<n>,<p>` setzt beide), `TGAIN` zeigt alle. Stand Pooltest 2026-10-25, alle Richtungen gerade (als Standard im Code): Richtungen T1 +1, T2 −1, T3 +1, T4 +1, T5 +1, T6 −1; GAIN 120/120; T3 100/125. Diagnose: Klappt diagonal, aber vorwärts/seitwärts dreht → T2 und T3 ungleich (diagonal laufen nur T1+T4).

> **Achtung:** `flash_via_pi.sh` schreibt ein komplettes Image ab 0x0 und löscht dabei die gespeicherten Werte (DIR, GAIN, TGAIN, PID). Gefundene Werte deshalb vor dem nächsten Flashen als Standardwerte in `5_RemoteControlSensors.cpp` **und** `6_Autonomy.cpp` eintragen. Vor und nach dem Flashen `python3.13 predive_check.py` laufen lassen.

Neue Firmware ohne Box öffnen: `bash flash_via_pi.sh` (Stage 5 = `src/main.cpp`) bzw. `bash flash_via_pi.sh --stage 6`; flasht über den Pi mit `Pi/tools/esptool4` (esptool 4.5.1) und aktualisiert die Bridge.

## Final Demo (Project Plan)

Aufteilung: ESP32 regelt Tiefe und Kurs, der Pi sieht (Kamera-Server `YOLO-Lab/camera_stream.py --vision`, Port 8081), der Laptop steuert und zeigt an.

### Vorbereitung am Becken (einmalig, Reihenfolge einhalten)
1. `python3.13 predive_check.py` – zeigt, ob Richtungen/GAIN/TGAIN im ESP32 den Standardwerten im Code entsprechen. Weichen sie ab: erst die Werte in beide Stage-Dateien eintragen, dann flashen.
2. `bash flash_via_pi.sh --stage 6` (aktualisiert auch die Bridge, die die neuen Befehle durchlässt).
3. `python3.13 predive_check.py` – Werte müssen wieder stimmen, Firmware meldet `stage6`.
4. ROV ins Wasser, frei schwebend: `python3.13 rov_cmd.py YAWCAL` – das ROV dreht ca. 1 s und bestimmt, in welche Richtung die Gierachse des IMU zählt (wird gespeichert). Ohne diesen Schritt kann „Kurs halten“ in die falsche Richtung regeln; die Firmware schaltet dann nach 3 s ab.
5. `python3.13 joystick_pc.py --host 192.168.2.2`, Start drücken, auf ca. 0,5 m tauchen, **H** (oder LB): Tiefe halten. Stick loslassen: ROV bleibt auf der Tiefe. Stick bewegen übersteuert, beim Loslassen gilt die neue Tiefe.
6. **J** (oder RB): Kurs halten. ROV von Hand leicht verdrehen: es dreht zurück.

### Regler einstellen (nur wenn nötig, Werte bleiben im ESP32 gespeichert)
| Beobachtung | Befehl (`python3.13 rov_cmd.py …`) |
|---|---|
| aktuelle Werte | `PID` |
| Tiefe schwingt langsam auf und ab | `PID,D,1800,300,3000` (kp und ki kleiner) |
| Tiefe wird träge erreicht, bleibt daneben stehen | `PID,D,3200,500,3000` oder `DBC,D,60` (Totzonen-Ausgleich größer) |
| ROV zittert um die Zieltiefe (Thruster schalten ständig um) | `DBC,D,25` |
| Kurs schwingt | `PID,Y,18,3,18`; dreht zu träge: `PID,Y,34,6,18` |
| Kurs läuft sofort weg, Firmware meldet `HOLD Y off` | Vorzeichen falsch: `YAWCAL` wiederholen oder `YSIGN,-1` |

Startwerte (Tiefe 2600/400/3000, Kurs 26/5/18, EXPO 1,5, DBC 40) stammen aus der Simulation gegen 72 ROV-Varianten (`ESP/ROV_ESP32/test_host/sim_holds.cpp`); das echte ROV kann abweichen.

### Pre-Dive-Check vor jedem Lauf
```bash
python3.13 predive_check.py            # Verbindung, Werte, Sensoren, Kamera
python3.13 predive_check.py --hover    # dazu 20 s Schwebe-Messung
python3.13 predive_check.py --motors   # dazu jede Achse 0,8 s (ROV im Wasser)
```
Steuerprogramm dabei beenden (die Bridge nimmt nur eine Verbindung an).

### Task 1 (Dynamic Inspection)
1. Kamera-Server läuft (`bash live_view.sh --vision` im Ordner `YOLO-Lab` oder als Dienst, siehe `YOLO-Lab/setup_vision_service.sh`).
2. Im Steuerfenster steht unten die Reihenfolge der 10 Tags; gelb = sicher, `__` = noch nicht gelesen. **N** beginnt neu.
3. Von Hand: vor das Display fahren, Tiefe und Kurs halten, zwei Zyklen (je 22 s: 2 s weiß, dann 10 Tags zu je 2 s) warten.
4. Automatik: in T1 so hinstellen, dass das Display im Bild ist, der Jury „Task 1 autonom“ ansagen, **T** drücken, Hände weg von Controller und Laptop, bis die Jury die Wertung bestätigt. Das ROV hält Tiefe und Kurs, schiebt sich mittig vor den Tag und meldet `FERTIG`, sobald alle 10 Tags sicher sind (frühestens nach zwei Zyklen, also ca. 45 s). Die Reihenfolge vom Bildschirm ablesen und ansagen. Findet es den Tag 6 s lang nicht, dreht es suchend bis ±60°. Jede Stickbewegung, Back oder T bricht ab.

Regeln des finalen Project Plan (Dezember 2026): Wörterbuch `DICT_4X4_50`, jeder Tag 2 s, weißer Bildschirm 2 s. Der Kamera-Server ist darauf voreingestellt (`--aruco-dict 4X4_50 --slot-s 2.0`); mit dem festen Wörterbuch sind IDs ab 50 ausgeschlossen und ein falsch gelesenes Bit wird korrigiert.

Die Zahlen der Automatik (`Task1Config` in `rov_autonomy.py`: kleinster/größter Fahrbefehl, Sollgröße des Tags im Bild) sind Startwerte aus einer groben Bewegungssimulation und müssen am Becken eingestellt werden.

### SLAM-Lab (IMU-Lage)
Die Lage (Roll/Pitch/Yaw) rechnet der ESP32 mit einem Komplementärfilter bei fester Abtastrate (200 Hz, Zeitkonstante 0,5 s; Beschleunigung zählt nur, wenn ihr Betrag nahe 1 g liegt). `joystick_pc.py` zeichnet daraus den 3D-Quader. Für die unveränderten Kursskripte (`joystick_pi(+sensor_viz).py`) liefert Stage 6 nach `I2CSTART` den Rohdatenstrom im Kursformat (`I2C,100,<ms>,68=…,76=…`); `I2CSTOP` beendet ihn.

### Tests ohne Hardware
```bash
bash ESP/ROV_ESP32/test_host/run_tests.sh     # Regelungskern, Firmware Stage 5/6 gegen simulierte Hardware
python3.13 tests/test_bridge.py               # Bridge: Befehlsfilter, ganze Zeilen, STOP bei Funkstille
python3.13 tests/test_pc_side.py              # SENS-Auswertung, Lageanzeige, Task-1-Automatik (Simulation)
python3.13 tests/test_joystick_pc.py          # Steuerprogramm mit Schein-Controller/-ESP32/-Kamera
python3.13 tests/test_predive.py              # Pre-Dive-Check
```

### Wenn etwas nicht geht
| Problem | Prüfen |
|---|---|
| `ping` ohne Antwort | Laptop wirklich 192.168.2.10? VPN aus? LAN-Lichter an? Pi-LED flackert (bootet)? 1 min warten. |
| Fenster bleibt „NOT CONNECTED“ | Bridge-Status: `ssh pi@192.168.2.2 systemctl status rov-bridge` |
| Bridge meldet „No serial ports“ | USB-Kabel ESP32 ↔ Pi prüfen; Dienst startet von selbst neu. |
| Thruster reagieren falsch herum | `python3.13 rov_cmd.py DIR,<n>,<±1>` (siehe oben); dauerhaft im Code: `direction` in `5_` ändern, `bash flash_via_pi.sh`. |
| Live-Ausgabe der Bridge sehen | `ssh pi@192.168.2.2 journalctl -u rov-bridge -f` |
