# ISDN4000V ROV (HKUST, Herbst 2026) – Arbeitsnotizen

Projekt abgeschlossen (Final Demo 11.12.2026). Kommunikation mit Julian auf Deutsch, Schritt für Schritt: Julian bedient die Hardware und beschreibt, was passiert; Claude baut, prüft und erklärt. Die Dokumentation für Außenstehende ist englisch (README.md, docs/, README je Ordner).

## Aufbau des Repos
| Ordner | Inhalt |
|---|---|
| `firmware/` | PlatformIO-Projekt ESP32 (früher `ESP/ROV_ESP32/`). `src/main.cpp` = Stage 5, Build-Ziel `stage6` = `6_Autonomy.cpp`. Build-/Lib-Ordner außerhalb der iCloud: `~/.pio-build/ROV_ESP32`. |
| `pi/` | Bridge `joystick_pi.py` (Dienst `rov-bridge`), `setup_pi.sh`, `flash_via_pi.sh`, esptool 4.5.1 |
| `laptop/` | Steuerprogramm, Automatik, Simulator, Foxglove, `autonomie.json`, Tests (`laptop/tests/`) |
| `camera/` | Kamera-Server für den Pi und Erkennung (früher `../YOLO-Lab`, dort liegen weiter Kursmaterial, Datensätze und die Beckenfotos `captures/`) |
| `hardware/gripper/` | Greifbacken, Rohrhalter, Henkel: STL, Generatoren, Vorschauen (Kopie aus `../Greifer/`) |
| `docs/` | OPERATIONS.md (Betrieb am Becken), AUTONOMY.md, Bilder |

Alle Befehle laufen aus der Repo-Wurzel, z. B. `python3.13 laptop/joystick_pc.py --host 192.168.2.2 --foxglove`, `bash camera/live_view.sh --vision`, `bash pi/flash_via_pi.sh --stage 6`.

## Wichtig beim Arbeiten
- Die Bridge nimmt nur **eine** Verbindung an: nie `rov_cmd.py`, `predive_check.py` oder eigene Skripte verbinden, solange Julians Steuerprogramm läuft. Zustand ohne Störung über Foxglove (`ws://localhost:8770`) lesen. Port 8765 gehört Julians Crypto-Scanner.
- Thruster und Greifer am echten ROV nur auf Julians ausdrückliche Bitte bewegen; ARMED schaltet nur der Controller.
- Pi-Passwort tippt Julian selbst (SSH, live_view.sh, flash_via_pi.sh). SD-Karte enthält eduroam-Zugangsdaten: nicht auslesen.
- Flashen löscht die gespeicherten Werte: am Becken gefundene Werte vorher als Standard in `5_RemoteControlSensors.cpp` **und** `6_Autonomy.cpp` eintragen und in `laptop/predive_check.py` (`EXPECTED_*`). Nach dem Flashen `YSIGN,-1` setzen und den Hauptstrom einmal aus/an.
- Der Tiefensensor wird nur beim Einschalten des ESP32 eingebunden; nach Wackelkontakt ROV aus- und einschalten.
- Programme ohne macOS-Berechtigung „Lokales Netzwerk“ bekommen „No route to host“ (z. B. Python aus der Claude-App); im Terminal geht es. pygame sieht den Controller in der Sandbox nicht.
- Python: `python3.13` (pygame, foxglove-sdk) für `laptop/`; `~/.cache/isdn-venv/bin/python` (numpy, cv2) für `camera/`.

## Tests
`python3.13 laptop/tests/test_*.py` (8 Dateien), `bash firmware/test_host/run_tests.sh`, `~/.cache/isdn-venv/bin/python camera/tests/{test_camera_stream,test_pool_detect,sim_task1}.py`, mit `ROV_CAPTURES=../YOLO-Lab/captures` gegen die echten Beckenfotos. Stand 13.12.2026: alle bestanden.

## Wo was steht
Kalibrierung, Netzwerk, Regler einstellen, Fehlersuche: `docs/OPERATIONS.md`. Automatik und `autonomie.json`: `docs/AUTONOMY.md`. Firmware-Protokoll: `firmware/README.md`. Projektverlauf und Entscheidungen: Obsidian-Vault, `Studium/5. Semester/ISDN4000V-Unterwasserdrohne/Kontext-Unterwasserdrohne.md`.

Git: Remote `github.com/julianmundelein-beep/ISDN4000V-Introduction-to-AUV` (privat), Branch `main`. Commit-Nachrichten ohne Attribution-Zeilen.
