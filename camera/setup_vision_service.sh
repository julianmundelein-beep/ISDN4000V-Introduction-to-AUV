#!/bin/bash
# Kamera-Server als Dienst auf dem Pi einrichten: startet bei jedem Einschalten
# von selbst (wie die Bridge). Damit ist das Kamerabild beim Pre-Dive-Check
# sofort da, ohne Terminal. Kopiert die aktuellen Skripte und Modelle mit.
# Fragt nach dem Pi-Passwort (SSH und sudo).
#
#   bash setup_vision_service.sh             einrichten / aktualisieren (Pi = 192.168.2.2)
#   bash setup_vision_service.sh --remove    Dienst wieder entfernen
#
# Danach:  http://192.168.2.2:8081   (Bild, Fotos, Task-1-Reihenfolge)
# Protokoll auf dem Pi: journalctl -u rov-vision -n 30
set -e
PI="192.168.2.2"
REMOVE=0
for arg in "$@"; do
  case "$arg" in
    --remove) REMOVE=1 ;;
    *) PI="$arg" ;;
  esac
done
HERE="$(cd "$(dirname "$0")" && pwd)"
CTL="$(mktemp -d)/ssh-ctl"
SSH_OPTS=(-o ControlMaster=auto -o ControlPath="$CTL" -o ControlPersist=2m)

if [ "$REMOVE" = 1 ]; then
  ssh -t "${SSH_OPTS[@]}" "pi@$PI" 'sudo systemctl disable --now rov-vision.service; sudo rm -f /etc/systemd/system/rov-vision.service; sudo systemctl daemon-reload; echo "Dienst entfernt."'
  exit 0
fi

echo "1/2 Kopiere Skripte und Modelle auf pi@$PI ..."
ssh "${SSH_OPTS[@]}" "pi@$PI" "mkdir -p ~/yolo-lab/vision ~/yolo-lab/models"
scp "${SSH_OPTS[@]}" -q "$HERE/camera_stream.py" "$HERE/pi/rov-vision.service" "pi@$PI:yolo-lab/"
scp "${SSH_OPTS[@]}" -q "$HERE"/vision/*.py "pi@$PI:yolo-lab/vision/"
scp "${SSH_OPTS[@]}" -q -r "$HERE"/models/* "pi@$PI:yolo-lab/models/"

echo "2/2 Richte Dienst ein (sudo-Passwort = Pi-Passwort) ..."
ssh -t "${SSH_OPTS[@]}" "pi@$PI" '
  set -e
  [ -x ~/yolo-lab/venv/bin/python ] || { echo "Python-Umgebung ~/yolo-lab/venv fehlt - zuerst bash run_bench_pi.sh ausfuehren"; exit 1; }
  sudo cp ~/yolo-lab/rov-vision.service /etc/systemd/system/rov-vision.service
  sudo systemctl daemon-reload
  sudo systemctl enable rov-vision.service
  sudo systemctl restart rov-vision.service
  sleep 6
  systemctl --no-pager --lines=6 status rov-vision.service || true
'
echo "Fertig. Im Browser: http://$PI:8081"
