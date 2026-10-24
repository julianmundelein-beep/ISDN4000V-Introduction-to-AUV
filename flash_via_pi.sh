#!/bin/bash
# ESP32-Firmware ueber den Raspberry Pi aufspielen (ESP32 bleibt in der Box).
# Baut src/main.cpp, kopiert Firmware, esptool und die aktuelle Bridge auf den
# Pi, stoppt dort kurz die Bridge, flasht und startet sie wieder (auch bei Fehler).
# esptool 4.5.1 (Pi/tools/esptool4, braucht nur pyserial) nutzt am Pi den
# zuverlaessigeren UnixTightReset; esptool 3.x kam nicht in den Download-Modus.
# Fragt nach dem Pi-Passwort (SSH und sudo).
#
#   bash flash_via_pi.sh               (Pi = 192.168.2.2)
#   bash flash_via_pi.sh <Pi-Adresse>
set -e
PI="${1:-192.168.2.2}"
cd "$(dirname "$0")"
PIO="$HOME/.platformio/penv/bin/pio"
FW="$HOME/.pio-build/ROV_ESP32/esp32dev/firmware.factory.bin"

echo "1/3 Baue Firmware (src/main.cpp) ..."
(cd ESP/ROV_ESP32 && "$PIO" run | tail -3)

echo "2/3 Kopiere Firmware, esptool und Bridge auf pi@$PI ..."
scp "$FW" Pi/joystick_pi.py "pi@$PI:~/"
scp -r -q Pi/tools/esptool4 "pi@$PI:~/"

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
echo "Fertig. Steuerung neu starten: python3.13 joystick_pc.py --host $PI"
