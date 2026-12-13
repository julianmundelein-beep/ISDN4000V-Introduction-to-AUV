#!/bin/bash
# ESP32-Firmware ueber den Raspberry Pi aufspielen (ESP32 bleibt in der Box).
# Baut src/main.cpp, kopiert Firmware, esptool und die aktuelle Bridge auf den
# Pi, stoppt dort kurz die Bridge, flasht und startet sie wieder (auch bei Fehler).
# esptool 4.5.1 (pi/tools/esptool4, braucht nur pyserial) nutzt am Pi den
# zuverlaessigeren UnixTightReset; esptool 3.x kam nicht in den Download-Modus.
# Fragt nach dem Pi-Passwort (SSH und sudo).
#
#   bash pi/flash_via_pi.sh            Stage 5 = src/main.cpp (Pi = 192.168.2.2)
#   bash pi/flash_via_pi.sh <Pi-Adresse>
#   bash pi/flash_via_pi.sh --stage 6     Stage 6 = 6_Autonomy.cpp (Tiefe/Kurs halten)
#   bash pi/flash_via_pi.sh --stage 5     zurueck auf Stage 5
#
# Das Flashen loescht die im ESP32 gespeicherten Einstellungen (DIR, GAIN, TGAIN,
# PID). Die am Becken eingestellten Werte stehen als Standard im Code beider
# Stufen und sind danach wieder aktiv; pruefen mit: python3.13 laptop/predive_check.py
set -e
PI="192.168.2.2"
STAGE=5
while [ $# -gt 0 ]; do
  case "$1" in
    --stage) STAGE="$2"; shift 2 ;;
    --stage=*) STAGE="${1#--stage=}"; shift ;;
    -h|--help) sed -n 2,17p "$0"; exit 0 ;;
    *) PI="$1"; shift ;;
  esac
done
case "$STAGE" in
  5) ENV=esp32dev; SRC="src/main.cpp" ;;
  6) ENV=stage6;   SRC="6_Autonomy.cpp" ;;
  *) echo "Unbekannte Stufe: $STAGE (5 oder 6)"; exit 1 ;;
esac
cd "$(dirname "$0")"
PIO="$HOME/.platformio/penv/bin/pio"
FW="$HOME/.pio-build/ROV_ESP32/$ENV/firmware.factory.bin"

echo "1/3 Baue Firmware Stage $STAGE ($SRC) ..."
(cd ../firmware && "$PIO" run -e "$ENV" | tail -3)
[ -f "$FW" ] || { echo "Firmware-Datei fehlt: $FW"; exit 1; }

echo "2/3 Kopiere Firmware, esptool und Bridge auf pi@$PI ..."
scp "$FW" joystick_pi.py "pi@$PI:~/"
scp -r -q tools/esptool4 "pi@$PI:~/"

echo "3/3 Flashe ESP32 ueber den Pi ..."
ssh -t "pi@$PI" '
  sudo -v
  trap "sudo systemctl start rov-bridge.service; sleep 4; journalctl -u rov-bridge.service -n 6 --no-pager" EXIT
  sudo systemctl stop rov-bridge.service
  PORT=$(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1)
  if [ -z "$PORT" ]; then echo "Kein ESP32 am Pi gefunden (USB-Kabel?)"; exit 1; fi
  echo "ESP32 an $PORT"
  # Alte esptool-3-Datei aus frueheren Versuchen entfernen: python3 -m esptool
  # wuerde sie sonst aus dem aktuellen Ordner laden. Im esptool4-Ordner starten.
  rm -f ~/esptool.py
  cd ~/esptool4
  ESPTOOL="python3 -m esptool --chip esp32 --port $PORT"
  $ESPTOOL version
  $ESPTOOL --baud 460800 write_flash 0x0 ~/firmware.factory.bin \
    || $ESPTOOL --baud 115200 write_flash 0x0 ~/firmware.factory.bin \
    || { echo "Dritter Versuch mit laengerer Reset-Wartezeit ..."
         printf "[esptool]\nreset_delay = 0.5\n" > esptool.cfg
         $ESPTOOL --baud 115200 write_flash 0x0 ~/firmware.factory.bin; RC=$?
         rm -f esptool.cfg; [ $RC -eq 0 ]; } \
    || { echo "FLASHEN FEHLGESCHLAGEN - alte Firmware laeuft weiter"; exit 1; }
  echo "FLASHEN OK"
'
echo "Fertig (Stage $STAGE). Einstellungen pruefen:  python3.13 laptop/predive_check.py --host $PI"
echo "Steuerung neu starten:                        python3.13 laptop/joystick_pc.py --host $PI"
if [ "$STAGE" = 6 ]; then
  echo "Stage 6, einmalig im Wasser: python3.13 laptop/rov_cmd.py YAWCAL   (ROV dreht sich kurz; bestimmt das Vorzeichen der Gierachse)"
fi
