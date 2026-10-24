# ISDN4000V – Introduction to AUV (HKUST)

Firmware und Steuerprogramme für unser 6-Thruster-ROV.

## Aufbau

```
Joystick → PC (joystick_pc.py) → TCP :5005 → Raspberry Pi (Pi/joystick_pi.py) → USB-Serial → ESP32 → PCA9685 → ESCs → Thruster
```

| Pfad | Inhalt |
|---|---|
| `ESP/ROV_ESP32/` | PlatformIO-Projekt für das ESP32. Es läuft nur `src/main.cpp`; die Stage-Dateien `0_`–`4_` werden je nach Test dorthin kopiert (aktuell: Stage 5, Remote Control + Sensoren). |
| `keyboard_control.py` | Tastatursteuerung direkt über USB-Serial (WASD/QE/RF, Leertaste = Stopp). |
| `keyboard_pi.py` | Tastatursteuerung über das Tether: PC → TCP :5005 → Pi → ESP32. Zeigt die `SENS`-Zeilen an, Z = Tiefe/Gyro nullen. |
| `joystick_pc.py` | Gamepad am PC, sendet per TCP an den Pi. |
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
| `5_RemoteControlSensors.cpp` | Stage 4 + Sensorauslesung (Midterm „Sensor readout“): I²C-Scan beim Start, MS5837-Tiefe (Modell automatisch, Null an der Oberfläche), MPU6050 (Roll/Pitch/Yaw, Beschleunigung, Drehrate); Zeile `SENS …` alle 200 ms; Befehle `ZERO`, `SCAN`. Benötigt `bluerobotics/BlueRobotics MS5837 Library` (in `platformio.ini`). Kompiliert, an Hardware noch ungetestet. |

## Kalibrierung (Stand 2026-10-10)

| Thruster | Position | Kanal | Neutral (µs) | direction |
|---|---|---:|---:|---:|
| T1 | vorne links | 8 (S1) | 1650 | +1 |
| T2 | vorne rechts | 9 (S2) | 1646 | +1 |
| T3 | hinten links | 10 (S3) | 1636 | −1 |
| T4 | hinten rechts | 11 (S4) | 1641 | −1 |
| T5 | oben links | 13 (S6) | 1646 | −1 |
| T6 | oben rechts | 12 (S5) | 1641 | −1 |

T5/T6 sind vertauscht montiert, daher die getauschten Kanäle. Richtung von T5/T6 noch im Wasser bestätigen.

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

> **Achtung:** `flash_via_pi.sh` schreibt ein komplettes Image ab 0x0 und löscht dabei die gespeicherten Werte (DIR, GAIN, TGAIN). Gefundene Werte deshalb vor dem nächsten Flashen als Standardwerte in `5_RemoteControlSensors.cpp` eintragen.

Neue Firmware ohne Box öffnen: `bash flash_via_pi.sh` (baut `src/main.cpp`, flasht über den Pi mit `Pi/tools/esptool4` (esptool 4.5.1), aktualisiert die Bridge).

### Wenn etwas nicht geht
| Problem | Prüfen |
|---|---|
| `ping` ohne Antwort | Laptop wirklich 192.168.2.10? VPN aus? LAN-Lichter an? Pi-LED flackert (bootet)? 1 min warten. |
| Fenster bleibt „NOT CONNECTED“ | Bridge-Status: `ssh pi@192.168.2.2 systemctl status rov-bridge` |
| Bridge meldet „No serial ports“ | USB-Kabel ESP32 ↔ Pi prüfen; Dienst startet von selbst neu. |
| Thruster reagieren falsch herum | `python3.13 rov_cmd.py DIR,<n>,<±1>` (siehe oben); dauerhaft im Code: `direction` in `5_` ändern, `bash flash_via_pi.sh`. |
| Live-Ausgabe der Bridge sehen | `ssh pi@192.168.2.2 journalctl -u rov-bridge -f` |
