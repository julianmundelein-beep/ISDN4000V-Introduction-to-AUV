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
| `joystick_pc.py` | Gamepad am PC, sendet per TCP an den Pi. Zeigt Sensorwerte, 3D-Lage (SLAM-Lab), Halte-Regler und die Task-1-Reihenfolge; Automatik für den Autonomie-Bonus (Tasten 1–5, T). |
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

## Kalibrierung (Neutralwerte 2026-10-10, Zuordnung und Richtungen aus dem Pooltest 09.12.2026)

| Thruster | Position | Kanal | Neutral (µs) | direction | TGAIN über/unter Neutral |
|---|---|---:|---:|---:|---:|
| T1 | vorne links | 9 (S2) | 1646 | −1 | 100/100 |
| T2 | vorne rechts | 8 (S1) | 1650 | +1 | 100/100 |
| T3 | hinten links | 11 (S4) | 1641 | +1 | 100/100 |
| T4 | hinten rechts | 10 (S3) | 1636 | +1 | 100/100 |
| T5 | oben links | 13 (S6) | 1646 | +1 | 100/100 |
| T6 | oben rechts | 12 (S5) | 1641 | −1 | 100/100 |

GAIN 120/120. Links/rechts aus Sicht des ROV in Fahrtrichtung. Seit der Neuverkabelung (08.12.) liegen die linken und rechten horizontalen Thruster auf getauschten Kanälen (Pooltest 09.12.: seitwärts und drehen waren gespiegelt, vorwärts stimmte); Neutralwert und Richtung gehören zum ESC am Kanal und sind mitgewandert. Der frühere Einzelausgleich „T3 unter Neutral 125 %" gilt nicht mehr. Beim Seitwärtsfahren nach rechts schwenkt das ROV ohne Kurs halten leicht; mit Kurs halten fährt es gerade. T5/T6 sind vertauscht montiert, daher die getauschten Kanäle. Diese Werte stehen als Standard im Code von Stage 5 und Stage 6; `predive_check.py` prüft, ob sie im ESP32 aktiv sind.

**Nicht im Code, nach jedem Flashen neu setzen:** Gier-Vorzeichen `python3.13 rov_cmd.py YSIGN,-1` (am 09.12. von Hand gesetzt; `YAWCAL` hatte +1 gemessen, damit lief Kurs halten weg). Nach dem Flashen außerdem den Hauptstrom einmal aus- und einschalten, sonst reagieren Thruster und Greifer nicht. Vor Kurs halten an der Oberfläche still halten und **Z** drücken (Gyro-Nullpunkt, Tiefe null).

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
3. Von Hand: vor das Display fahren, Tiefe und Kurs halten, zwei Zyklen warten (im Pool am 10.12. je 33 s: 3 s weiß, dann 10 Tags zu je 3 s; laut Plan 22 s).
4. Automatik: in T1 so hinstellen, dass das Display im Bild ist, der Jury „Task 1 autonom“ ansagen, **T** drücken, Hände weg von Controller und Laptop, bis die Jury die Wertung bestätigt. Das ROV hält Tiefe und Kurs, schiebt sich mittig vor den Tag und meldet `FERTIG`, sobald alle 10 Tags sicher sind (frühestens nach zwei Zyklen, also ca. 45 s). Die Reihenfolge vom Bildschirm ablesen und ansagen. Findet es den Tag 12 s lang nicht (`task1.lost_s` in `autonomie.json`, Vorgabe im Code 6 s), dreht es suchend bis ±60°. Jede Stickbewegung, Back oder T bricht ab.

Regeln des finalen Project Plan (Dezember 2026): Wörterbuch `DICT_4X4_50`, jeder Tag 2 s, weißer Bildschirm 2 s. Mit dem festen Wörterbuch sind IDs ab 50 ausgeschlossen.

Stand nach den Pool-Aufnahmen vom 10.12. (137 Bilder vom echten Display, Auswertung in `YOLO-Lab`):
- Das Display zeigte jeden Tag **3 s** (Zyklus 33 s), nicht 2 s. Der Decoder schätzt die Dauer deshalb selbst (1,7 bis 3,6 s); `--slot-s` (Vorgabe 3.0) ist nur der Startwert. Die Automatik braucht dadurch für zwei Zyklen etwa 70 s.
- Der Tag füllt das Display in der Höhe ganz aus; weiße Streifen gibt es nur links und rechts. Die Erkennung liest ihn über diese Streifen („Streifen-Pass“ in `vision/aruco_detect.py`) und nimmt nur fehlerfreie Lesungen. Auf der Serie: 81 richtige Lesungen, 0 falsche (vorher 60 richtige, 6 falsche); die Reihenfolge kommt vollständig heraus.
- Zum Lesen muss das ganze Display im Bild sein, mindestens ein Streifen und der Tag. Zu nah (Display angeschnitten) liest es nichts.

Die Zahlen der Automatik (`Task1Config` in `rov_autonomy.py`: kleinster/größter Fahrbefehl, Sollgröße des Tags im Bild) sind Startwerte aus einer groben Bewegungssimulation und müssen am Becken eingestellt werden.

### Automatik für den Autonomie-Bonus (Task 2 und Task 3)
Regel: In der Task Start Area darf das ROV von Hand ausgerichtet werden; nach der Ansage fasst niemand Controller oder Laptop an, bis die Jury wertet. Die Abläufe sind deshalb kurz. Alle brauchen Firmware Stage 6, schalten Tiefe und Kurs halten selbst ein und brechen bei jeder Stickbewegung, Back oder einem zweiten Tastendruck ab.

| Taste | Ablauf | Startlage | Bonus laut Plan |
|---|---|---|---|
| **1** / **T** | Tags lesen (siehe Task 1) | in T1, Display im Bild | +3 |
| **6** | Anfahrt und Tags lesen: erst `approach_dive_m` abtauchen, dann geradeaus (`task1.approach_s` Sekunden; oder `approach_m` Meter mit Fahrzeit aus `kal`), dann `approach_turn_deg` drehen (+ = rechts). Kommt das Display schon beim Drehen ins Bild, dreht es nicht weiter. Sieht es das Display schräg (Kurs mehr als 15° neben dem Sollkurs), geht es auf den Sollkurs zurück und schiebt seitlich darauf zu. Aus der Ferne nähert es sich an, auch wenn der Tag kurz nicht gelesen wird. Danach wie **1** | in der Startzone, Bug in Fahrtrichtung, Display liegt danach rechts | +3 |
| **2** | Ball greifen: öffnet, fährt den Ball nach dem Kamerabild an, greift zu, zieht zurück | Bug in T2A/B, Rack im Bild, etwa auf Ballhöhe | 2 statt 1,5 |
| **3** | Transit: geradeaus nach T2C (Zeitfahrt) | in T2A/B, Bug genau Richtung T2C, Tiefe über den Toren | 2 statt 1 |
| **4** | Ablegen: vor bis über die Scheibe, öffnen, zurück | in T2C, Bug zur Scheibenmitte | +2 |
| **5** | Tor 1: geradeaus durch das lila Tor | in T3A, Bug mittig aufs Tor, Tiefe auf halber Torhöhe | +1 |
| **7 8 9** | Kalibrierfahrt 1,5 / 3 / 6 s geradeaus | freie Bahn | – |
| **K** | Ball-Ziel speichern (Ball liegt zwischen den offenen Backen, Kamera-Server läuft) | – | – |

**X** am Controller: Tiefe halten fest auf der Ballhöhe am Rack (`manoever.ball_depth_m`, derzeit 0,28 m), damit beim Greifen von Hand nur noch waagerecht gesteuert wird; **LB** schaltet das Halten wieder aus.

Fotos für die Auswertung vom Controller aus (Kamera-Server läuft): **A** ein Foto, **B** Serie an/aus (1 Bild pro Sekunde), **Y** nächster Name (`tags`, `rack`, `ziel`, `tor`, `ball`); auf der Tastatur **P**, **L**, **M**. Holen mit `bash fetch_captures.sh` im Ordner `YOLO-Lab`.

Die Zahlen stehen in `autonomie.json` neben `joystick_pc.py` (fehlt die Datei, gelten die Vorgaben aus der Simulation; sie wird bei jedem Start einer Automatik neu gelesen):
```json
{
  "task1":   {"min_cmd": 450, "max_cmd": 650},
  "manoever": {
    "cmd": 700,
    "kal": [[1.5, 0.15], [3.0, 0.3], [6.0, 1.0]],
    "gate_m": 0.85, "transit_m": 3.0, "drop_m": 0.35, "back_m": 0.3,
    "ball_min_cmd": 450, "ball_max_cmd": 600, "ball_dist_m": 0.20,
    "ball_x": 0.558, "ball_y": 0.988, "ball_r": 0.125
  }
}
```
- `kal`: je Kalibrierfahrt `[Sekunden, gemessene Strecke in m bis zum Stillstand]`. Ohne diese Messung stimmen die Zeitfahrten nicht.
- `gate_m`, `transit_m`, `drop_m`: Strecken am Becken mit dem Maßband (Mitte ROV am Start bis Mitte ROV am Ziel; bei `drop_m` so weit, dass der Greifer über der Scheibenmitte steht).
- `ball_x`, `ball_y`, `ball_r`: Lage des Balls im Greifer als Anteil der Bildbreite/-höhe. Eingetragen ist der Median aus 126 Fotos vom 10.12. mit Ball im Greifer; die Taste **K** überschreibt sie mit dem aktuellen Bild. `ball_dist_m` ist der Abstand Linse–Ball in dieser Lage (geschätzt).
- `ball_depth_m`, `drop_depth_m`: feste Tiefen in m (Wert aus der Anzeige). „Ball greifen“ startet auf `ball_depth_m` (danach regelt die Kamera nach), „Ablegen“ fährt zuerst auf `drop_depth_m` und erst dann vor. 0 = aus, die Automatik hält die Tiefe vom Start. Eingetragen am 10.12.: 0,28 m und 0,57 m. Die Werte gelten nur mit demselben Nullpunkt: vor dem Lauf an der Oberfläche **Z** drücken.
- Alle Namen: `Task1Config` und `ManoeuvreConfig` in `rov_autonomy.py`.

Im Simulator laufen dieselben Abläufe mit denselben Tasten (`sim_autopilot.py` liefert der Automatik Sensorwerte und Erkennungen im Format des echten ROV); **F1–F5** setzen das ROV in die passende Startlage. Das prüft die Logik, nicht die Zahlen: Geschwindigkeit, Bildwinkel und Anlaufschwelle der Thruster sind dort Annahmen.

### SLAM-Lab (IMU-Lage)
Die Lage (Roll/Pitch/Yaw) rechnet der ESP32 mit einem Komplementärfilter bei fester Abtastrate (200 Hz, Zeitkonstante 0,5 s; Beschleunigung zählt nur, wenn ihr Betrag nahe 1 g liegt). `joystick_pc.py` zeichnet daraus den 3D-Quader. Für die unveränderten Kursskripte (`joystick_pi(+sensor_viz).py`) liefert Stage 6 nach `I2CSTART` den Rohdatenstrom im Kursformat (`I2C,100,<ms>,68=…,76=…`); `I2CSTOP` beendet ihn.

### Fahrsimulator (ohne Becken)
```bash
python3.13 simulator.py                       # nur Simulation, Controller oder Tastatur
python3.13 simulator.py --rov 192.168.2.2     # das echte ROV fährt mit (Thruster und Greifer laufen!)
```
Becken nach der Skizze „Field Setup“ im Project Plan (ca. 3,70 × 1,85 m, aus der Skizze abgelesen): drei Tore, Display mit Tag-Folge, Rack mit Bällen, Zielscheibe. Links das Kamerabild mit Greifer (Geometrie aus dem Kamerabild vom 09.12.), rechts Karte, Tiefe und Punkte nach dem Plan (ohne Autonomie-Bonus). Bedienung wie `joystick_pc.py`; Tasten stehen im Fenster, die Automatik (1–5, Startlagen F1–F5) steht im Abschnitt „Automatik für den Autonomie-Bonus“. Was der Plan nicht nennt (Wassertiefe, Höhe von Display und Rack, Geschwindigkeiten, Bildwinkel unter Wasser), steht in `sim_world.py` als ANNAHME. `--frei` schaltet das Run-Ende beim Auftauchen ab, `--kamera-neigung` und `--bildwinkel` stellen die Kamera ein. Mit `--rov` darf kein anderes Steuerprogramm verbunden sein (die Bridge nimmt nur eine Verbindung an).

### Foxglove (Anzeige und Bedienung in der Foxglove-App, optional)
```bash
python3.13 -m pip install foxglove-sdk              # einmalig
python3.13 simulator.py --foxglove                  # Simulator; ohne --foxglove ändert sich nichts
python3.13 joystick_pc.py --host 192.168.2.2 --foxglove
python3.13 rov_foxglove.py --demo                   # Testdaten ohne ROV und ohne Simulator
```
In der Foxglove-App: „Open connection“ → „Foxglove WebSocket“ → `ws://localhost:8770` (nicht der Standard 8765; anderer Port mit `--foxglove-port`). Layout: „Layouts“ → „Import from file…“ → `foxglove/ROV-Layout.json` (neu erzeugen mit `python3.13 foxglove/make_layout.py`).

- **Anzeige:** Kamerabild mit Ball-Kreisen und Tag-Rahmen (`/camera/image`, `/camera/annotations`), Tiefe und Kurs mit Sollwert (`/rov/state`), Fahrbefehl (`/rov/command`), Automatik (`/rov/auto`), Tag-Folge (`/vision/sequence`), Lage im 3D-Panel (`/tf`, `/rov/scene`), Meldungen (`/log`).
- **Bedienen (Panel „Service Call“, Reiter „Bedienen“):** Automatik 1–5 starten und beenden, Tiefe/Kurs halten, DISARM, Tags neu, Foto, Serie. **ARMED schaltet nur der Controller (Start)**, nie die App.
- **Werte (Panel „Parameters“):** die Zahlen aus `autonomie.json`; Ändern speichert in die Datei, die nächste Automatik liest sie neu.
- **Fahren aus der App (Panel „Teleop“):** nur mit `--foxglove-steuern`, nur ARMED, nur solange weder Stick noch Automatik fahren; Schub höchstens 600 von 1000, ohne neue Nachricht steht das ROV nach 0,6 s.
- **Aufzeichnen:** `--foxglove-mcap fahrt.mcap` schreibt alles in eine Datei, die sich später in der App abspielen lässt.

Der Server ist nur vom eigenen Laptop aus erreichbar (127.0.0.1). Fehlt das Paket, läuft das Steuerprogramm ohne Foxglove weiter und meldet das beim Start.

### Automatik nach Kamerabild: Scheibe, Tore, Kette (`rov_objects.py`)

Stand 11.12.: im Simulator und an Beckenfotos geprüft, **im Wasser noch nicht gefahren**. Die erprobten Tasten 1–6 sind davon unberührt.

Der Kamera-Server meldet zusätzlich zur Tag- und Ball-Erkennung Zielscheibe, Torpfosten und Tore (`YOLO-Lab/vision/pool_detect.py`, in `/detections` unter `objects`). Aus der bekannten Größe (Scheibe 0,48 m, Tor 0,5 m) folgt eine grobe 3D-Lage **relativ zum Objekt**: Abstand nach vorn, Seitenversatz, Höhe. Darauf wird geregelt wie vor dem Tag-Display. Eine Beckenkarte gibt es nicht; die Strecken zwischen den Aufgaben bleiben Zeitfahrten, deren Fehler die Regelung am nächsten Objekt ausgleicht.

| Taste | Ablauf | Startlage |
|---|---|---|
| **B** | Ablegen nach Bild: auf `drop_depth_m` gehen, Scheibe suchen (zurücksetzen, wenn sie zu nah unter dem Bildrand liegt), mittig anfahren. Das letzte Stück fährt es ohne Bild, weil die Scheibe vor dem Ziel unten aus dem Bild wandert; die Länge folgt aus der zuletzt gemessenen Lage. Dann öffnen und zurück | Ball im Greifer, Scheibe grob voraus |
| **V** | Tor nach Bild: Tor suchen (roter Pfosten links), bei geradem Kurs mittig davorsetzen, durchfahren. Sieht es nur einen Pfosten, schätzt es die Tormitte daneben. Suche: erst 60° nach rechts und links; ist dort nichts, einmal ganz herum (20° je 1,5 s). Ein Tor, das dabei weit ab vom Startkurs auftaucht, wird zum neuen Sollkurs, wenn es breit genug im Bild steht (`gate_min_aspect`); fast von der Seite gesehene Tore und Tore von hinten bleiben außen vor. `search_rounds: 0` schaltet die Rundumsuche ab (Tether!) | Tor grob voraus, mindestens etwa 0,7 m entfernt (sonst passen nicht beide Pfosten ins Bild) |
| **U** | Transit und Ablegen nach Bild (11.12., nach den Beobachtungen am Becken): `transit_side_s` Sekunden seitlich nach rechts am orangen Tor vorbei, dann geradeaus (höchstens `transit_advance_m`), bis die Scheibe im Bild ist, mittig anfahren wie beim Tag. Mit `drop_view: true` fährt es weiter, bis die blaue Mitte unten aus dem Bild ist, dann noch `drop_extra_m` und lässt los. Tiefe: `disc_depth_m` (0,50 m) | Ball im Greifer, vor dem Rack, Bug zur Scheibenseite (wie Taste 3) |
| **0** | Kette aus `autonomie.json`, Abschnitt `kette`: mehrere Aufgaben nacheinander mit Zwischenstrecken | wie die erste Stufe |

Werte im Abschnitt `objekte` von `autonomie.json` (fehlende bleiben beim Vorgabewert, siehe `ObjectConfig`):

- `cam_f_px`, `cam_tilt_deg`: Brennweite in Pixeln und Kameraneigung. **Annahmen** (736 px, 14°), nur für die Meter-Angaben und das letzte Stück beim Ablegen. Landet der Ball zu kurz oder zu weit, `drop_extra_m` nachstellen (+ = weiter vor).
- `gate_depth_m`: feste Tiefe für die Tordurchfahrt (0 = Tiefe beim Start behalten), `gate_blind_m`: Strecke durch das Tor ohne Bild. Eingetragen: 0,40 m.
- `disc_depth_m`: Tiefe für „Ablegen nach Bild“ (0 = `drop_depth_m`). Eingetragen: 0,30 m, weil die Kamera die Scheibe aus 0,57 m Tiefe nur ganz flach sieht; der Ball fällt dann etwa 0,3 m. Beide Tiefen sind aus den Fotos geschätzt (Boden bei etwa 0,6 m Anzeige), nicht im Wasser geprüft.
- `min_cmd`, `max_cmd`, `k_sway`: wie bei `task1`.

In `autonomie.json` steht seit 11.12. eine Kette für das echte Becken (Kurse in Grad relativ zum Startkurs, + = rechts). Strecken und Kurse stammen aus dem Simulator-Becken, die Tiefen aus den Fotos; **nichts davon ist im Wasser gefahren**. Route: Start wie Taste 6 → Tags → zum Rack (0,95 m zurück, 0,95 m quer) → Ball → 0,62 m zur Beckenmitte → 1,5 m Transit auf der Mittellinie (frei zwischen dem orangen Tor und den Toren an der Display-Seite, die Scheibe liegt voraus) → Ablegen nach Bild → über die Scheibe nach T3A → lila Tor auf Zeit → oranges und gelbes Tor nach Bild. Der Weg führt nicht durch T2C; der Transit-Punkt dorthin entfällt damit.

Für die langen Strecken steht in `manoever.kal` ein vierter Punkt `[15.0, 2.1]`: Er stammt aus Ablauf 6 (15 s Fahrt von der Startzone bis vor das Display, im Becken eingestellt). Ohne ihn rechnet die Fortschreibung der drei Kalibrierfahrten Strecken über 1 m zu schnell. Er verlängert auch die Zeitfahrt von Taste 3 (3,0 m: 22 s statt 15 s).

Aufgaben: `tags` (mit `"anfahrt": true` wie Taste 6), `strecke` (`kurs`, `tiefe_m`, `strecke_m`, alle wahlweise), `ball` (erst Ball suchen, dann greifen), `ablegen`, `tor` (nach Bild, `farbe` wahlweise), `tor_zeit` (Zeitfahrt wie Taste 5). Scheitert eine Stufe, endet die Kette dort mit einer Meldung. Im Simulator (Becken der Skizze, Taste 0, Startlage F9) läuft die ganze Kette in 8 von 10 Startlagen bis zum Ende; der Rest scheitert meist daran, dass nach einer Zeitfahrt das nächste Objekt nicht im Bild liegt.

### Tag-Test mit dem Display am USB
Das Tag-Display (ESP32-S3) meldet sich am USB als serielles Gerät und zeigt auf den Befehl `R` eine neue Zufallsfolge, die es als `Sequence: ...` zurückmeldet. `tag_test.py` nutzt das als Wahrheit:
```
python3.13 tag_test.py              # Display starten (R), 3 Zyklen zusehen, vergleichen
python3.13 tag_test.py --zyklen 2
python3.13 tag_test.py --ohne-display --wahrheit 2,41,11,34,32,31,47,45,7,5
```
Der Test fährt nichts: Er spricht nur das Display an und liest den Kamera-Server (das Steuerprogramm kann nebenher laufen). Ergebnis: gelesene Folge gegen die Wahrheit, je Tag die Zahl der Bilder, falsch gelesene Nummern, Lücken; Bilder aus Lücken und von Falschlesungen landen als `tagtest_*.jpg` in `YOLO-Lab/captures`. Das ROV muss dabei ruhig vor dem Display stehen. Das Öffnen des Anschlusses startet das Display neu.

### Tests ohne Hardware
```bash
python3.13 tests/test_foxglove.py            # Foxglove-Anbindung (Dienste, Parameter, Teleop, Simulator)
python3.13 tests/test_objects.py              # Automatik nach Kamerabild: Scheibe, Tor, Kette (im Simulator)
python3.13 tests/test_sim.py                  # Fahrsimulator: Regeln, Punkte, Fenster, Mitfahren des echten ROV
python3.13 tests/test_autonomie.py            # Automatik (Tor 1, Ball greifen, Transit, Ablegen, Tags) in der Simulation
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
