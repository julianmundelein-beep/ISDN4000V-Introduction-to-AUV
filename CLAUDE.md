# ISDN4000V ROV – Lab 6 (HKUST)

Unterwasser-ROV mit 6 Thrustern. Kommunikation mit dem User auf Deutsch, Schritt für Schritt (User bedient Hardware und Serial Monitor, Claude baut und lädt hoch).

## Signalkette
Joystick → PC (`joystick_pc.py`) → TCP :5005 → Raspberry Pi (`Pi/joystick_pi.py`) → USB-Serial → ESP32 → I²C (21/22) → PCA9685 (0x40) → ESC → Thruster
Alternativ direkt: `keyboard_control.py` → USB-Serial → ESP32 (getestet, läuft).
Pool-Betrieb über Pi: `keyboard_pi.py --host <Pi-IP>` (Tastatur, zeigt SENS) → TCP :5005 → `Pi/joystick_pi.py` (leitet ESP32-Ausgaben zurück). Pi hat am LAN-Kabel die feste IP **192.168.2.2** (Laptop 192.168.2.10/24), Bridge läuft als Dienst `rov-bridge`. Ende-zu-Ende getestet 2026-10-24, auch mit aktivem NordVPN (IPv6/`raspberrypi.local` geht mit VPN nicht). Hinweis: Programme ohne macOS-Berechtigung „Lokales Netzwerk“ bekommen „No route to host“ (z. B. python3.13 aus der Claude-App); im Terminal funktioniert es.

## Firmware (`ESP/ROV_ESP32/`, PlatformIO)
- Es läuft nur `src/main.cpp`. Für jede Stage den Inhalt der Stage-Datei dorthin kopieren: `0_` Output Check, `1_` Trim, `2_` Channel Mapping, `3_` Motion Matrix, `4_` Remote Control, `5_` Remote Control + Sensoren (MS5837, MPU6050; `SENS`-Zeile alle 200 ms, `ZERO`, `SCAN`; noch ungetestet). **Aktuell in main.cpp: Stage 5** (seit 2026-10-24; I²C-Scan fand nur den PCA9685 an 0x40, keine Sensoren an SDA 21/SCL 22).
- Protokoll Stage 4: `C,surge,sway,yaw,heave\n` (je −1000..1000), `STOP`, `STATUS`. Watchdog 500 ms → alle neutral.
- Build/Upload: `~/.platformio/penv/bin/pio run -t upload --upload-port /dev/cu.usbserial-130` (im Ordner `ESP/ROV_ESP32`). Port vorher prüfen (`ls /dev/cu.usb*`), ESP32 hängt über einen USB-Hub.
- Serial Monitor startet der User selbst (`pio device monitor`, 115200, send_on_enter). **Upload schlägt fehl („port is busy“), solange der Monitor läuft** → User vorher Ctrl+C drücken lassen.
- Build- und Lib-Ordner liegen außerhalb der iCloud (`~/.pio-build/ROV_ESP32`, siehe `platformio.ini`), sonst dauern Builds Minuten.

## Kalibrierung (Neutralwerte 2026-10-05/10; Richtungen final aus Pooltest 2026-10-25, siehe Abgleich)
| Thruster | Position | Kanal | Neutral (µs / Ticks) | direction |
|---|---|---:|---:|---:|
| T1 | vorne links | 8 (S1) | 1650 / 338 | +1 |
| T2 | vorne rechts | 9 (S2) | 1646 / 337 | −1 |
| T3 | hinten links | 10 (S3) | 1636 / 335 | +1 |
| T4 | hinten rechts | 11 (S4) | 1641 / 336 | +1 |
| T5 | oben links | **13 (S6)** | 1646 / 337 | +1 |
| T6 | oben rechts | **12 (S5)** | 1641 / 336 | −1 |

- T5/T6 sind vertauscht montiert, deshalb Kanäle getauscht. Neutralwert gehört zum ESC am Kanal, nicht zur T-Nummer.
- `neutralUs` ist in µs; µs = Ticks × 20000 / 4096. Umrechnung im Code rundet (`usToTicks`).
- `direction`: positiv = vorwärts bzw. hoch. Im Wasser bestätigt (Pooltests 24./25.10.2026).

## Raspberry Pi (laut SD-Karte, Raspberry Pi Imager / cloud-init, 2026-10-24)
- Hostname `raspberrypi`, Benutzer `pi`, SSH an (Passwort-Login).
- `eth0` per **DHCP**, keine feste IP → direkt am Laptop ohne DHCP-Server bekommt der Pi keine IPv4. Lösung: macOS-Internetfreigabe (WLAN → USB-LAN-Adapter), dann vergibt der Mac 192.168.2.x.
- `wlan0`: eduroam (Zugangsdaten auf der Karte, nicht übernehmen).

## Abgleich (Pooltest 2026-10-25, final)
- Richtungen: T1 +1, T2 −1, T3 +1, T4 +1, T5 +1, T6 −1 (T3 war der Grund für die Drehungen).
- GAIN 120/120, TGAIN T3 100/125, sonst 100. Als Standard in `5_RemoteControlSensors.cpp` und im NVS des ESP32.
- Diagnose-Regel: diagonal vorne-rechts nutzt nur T1+T4, diagonal vorne-links nur T2+T3.

## Stage 6 und Final Demo (2026-11-16, am PC getestet, am ROV noch nicht)
- `6_Autonomy.cpp` + `include/rov_control.h`: Tiefe/Kurs halten (Befehle `HOLD`, `PID`, `EXPO`, `DBC`, `YAWCAL`, `YSIGN`, `RATE`, `VERSION`, `I2CSTART/STOP`). Kalibrierblock wörtlich aus Stage 5; `test_host/run_tests.sh` vergleicht die PWM-Ticks beider Stufen. Bauen: `pio run -e stage6`; flashen: `bash flash_via_pi.sh --stage 6`. `src/main.cpp` bleibt Stage 5.
- Werte, die am Becken geändert werden, in **beiden** Stage-Dateien und in `predive_check.py` (`EXPECTED_*`) nachziehen.
- Bridge (`Pi/joystick_pi.py`): lässt die Stage-6-Befehle mit Wertebereichsprüfung durch, gibt nur ganze Zeilen weiter (vorher konnten halbe SENS-Zeilen ankommen). Wird von `flash_via_pi.sh` und `setup_pi.sh` auf den Pi kopiert.
- Laptop: `joystick_pc.py` (H/LB Tiefe, J/RB Kurs, T Task-1-Automatik, N Reihenfolge neu), `rov_telemetry.py`, `rov_autonomy.py`, `predive_check.py`; Tests in `tests/`. Ablauf am Becken: README, Abschnitt „Final Demo“.
- Kamera/Erkennung liegt in `../YOLO-Lab` (kein Git-Repo): `camera_stream.py` (Endpunkte `/detections`, `/sequence`, `/health`, `/mode`), `vision/aruco_detect.py`, `vision/aruco_sequence.py`, Tests `tests/sim_task1.py`, `tests/test_camera_stream.py`.
- Finaler Project Plan (2026-12): Task 1 = `DICT_4X4_50`, 2 s je Tag, 2 s weiß (Zyklus 22 s); Kamera-Server und Decoder sind darauf voreingestellt (`--aruco-dict 4X4_50 --slot-s 2.0`). Session 15 min, Aufgaben in beliebiger Reihenfolge, Pre-Dive: Leak, Electrical Safety, Buoyancy (20 s, ohne Nutzlast, kein Bodenkontakt).
- Offene Fragen an die TAs: Hat der angezeigte Tag einen weißen Rand? Zählt Rechnen auf dem Laptop als autonom, solange niemand die Steuerung berührt? Wird der Task-1-Bonus anteilig je Tag vergeben? Darf das ROV in der TSA von Hand ausgerichtet werden?

## Offen
- Stage 6 am ROV: YAWCAL, Halte-Regler einstellen, Task-1-Automatik einstellen.
- Controller: Logitech F310, **Schalter hinten auf D** (X-Modus wird von macOS nicht erkannt; nach Umschalten neu einstecken). Gemessen 2026-10-24: Start=9, Back=8, linker Stick 0/1, rechter Stick 3/4, Steuerkreuz = Hat 0 → in `joystick_pc.py` eingetragen. Fahrtest mit Controller steht aus. Docstrings verweisen noch auf nicht existierende `scripts/`-Pfade.

## Umgebung
- `pio` liegt im PATH über `~/.zshrc` (Homebrew-PlatformIO wurde entfernt, war veraltet). pygame + pyserial für Python 3.13 installiert.
- Ausführliche Lab-Notizen (Obsidian): `~/Library/Mobile Documents/com~apple~CloudDocs/Gedankenpalast/Studium/HKUST/ISDN4000V-Unterwasserdrohne/Übungen/ISDN4000V Lab 5 - Thruster Check und Trim.md`
- `../ROV_ESP32/` (neben Lab6) ist die alte Lab-5-Kopie ohne Stage 4 und ohne Kalibrierung – nicht verwenden.
- Git: Lab6 ist das Repo, Remote `github.com/julianmundelein-beep/ISDN4000V-Intoduction-to-AUV` (privat), Branch `main`. README.md enthält die Team-Übersicht – bei Kalibrieränderungen README und CLAUDE.md mitpflegen.
