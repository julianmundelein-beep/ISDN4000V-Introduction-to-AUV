#!/bin/bash
# Einmalige Einrichtung des Raspberry Pi vom Laptop aus (VPN vorher trennen).
# Kopiert die Bridge auf den Pi und richtet sie als Dienst ein, der bei
# jedem Einschalten automatisch startet. Fragt nach dem Pi-Passwort.
#
#   bash pi/setup_pi.sh            (Pi = raspberrypi.local)
#   bash pi/setup_pi.sh <Pi-IP>
set -e
PI="${1:-raspberrypi.local}"
cd "$(dirname "$0")"

echo "1/3 Kopiere Bridge und Dienst auf pi@$PI ..."
scp joystick_pi.py rov-bridge.service 60-rov-eth0.yaml "pi@$PI:~/"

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
  # Feste IPv4 am LAN-Kabel; netplan apply laeuft verzoegert im Hintergrund,
  # weil eth0 dabei kurz neu startet und die SSH-Sitzung abbrechen kann.
  # Mit netplan (cloud-init) ueber Datei, sonst direkt per NetworkManager.
  if command -v netplan >/dev/null 2>&1; then
    sudo install -m 600 ~/60-rov-eth0.yaml /etc/netplan/60-rov-eth0.yaml
    sudo systemd-run --on-active=3 --unit=rov-netplan-apply netplan apply
  else
    CON=$(nmcli -g GENERAL.CONNECTION device show eth0)
    sudo nmcli connection modify "$CON" ipv4.method manual ipv4.addresses 192.168.2.2/24
    sudo systemd-run --on-active=3 --unit=rov-eth0-up nmcli connection up "$CON"
  fi
  echo "Feste IP 192.168.2.2 wird in 3 s gesetzt (SSH kann dabei abbrechen, das ist normal)."
'

echo "3/3 Fertig. Laptop-LAN-Adapter manuell auf 192.168.2.10 / 255.255.255.0 stellen, dann:"
echo "    ping -c 2 192.168.2.2"
echo "    python3.13 laptop/keyboard_pi.py --host 192.168.2.2"
echo "    python3.13 laptop/joystick_pc.py --host 192.168.2.2"
