#!/bin/bash
# Einmalige Einrichtung des Raspberry Pi vom Laptop aus (VPN vorher trennen).
# Kopiert die Bridge auf den Pi und richtet sie als Dienst ein, der bei
# jedem Einschalten automatisch startet. Fragt nach dem Pi-Passwort.
#
#   bash setup_pi.sh            (Pi = raspberrypi.local)
#   bash setup_pi.sh <Pi-IP>
set -e
PI="${1:-raspberrypi.local}"
cd "$(dirname "$0")"

echo "1/3 Kopiere Bridge und Dienst auf pi@$PI ..."
scp Pi/joystick_pi.py Pi/rov-bridge.service "pi@$PI:~/"

echo "2/3 Richte Dienst ein (sudo-Passwort = Pi-Passwort) ..."
ssh -t "pi@$PI" '
  set -e
  python3 -c "import serial" 2>/dev/null || sudo apt-get install -y python3-serial
  sudo cp ~/rov-bridge.service /etc/systemd/system/rov-bridge.service
  sudo systemctl daemon-reload
  sudo systemctl enable --now rov-bridge.service
  sudo systemctl restart rov-bridge.service
  sleep 4
  systemctl --no-pager --lines=8 status rov-bridge.service || true
'

echo "3/3 Fertig. Steuerung starten mit:"
echo "    python3.13 keyboard_pi.py --host $PI"
