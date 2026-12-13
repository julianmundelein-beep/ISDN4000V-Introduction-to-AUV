#!/bin/bash
# Live-Kamerabild vom Pi im Browser am Mac (Pi-Passwort wird einmal abgefragt).
#   bash live_view.sh            nur Kamera
#   bash live_view.sh --detect   mit YOLO-Erkennung (NCNN FP16, Bildgroesse 320)
#   bash live_view.sh --vision --detect   Ball (Farbe+Kreis) + ArUco + YOLO
# Erkennungsdaten als JSON: http://<Pi-IP>:8081/detections
# Task-1-Reihenfolge:        http://<Pi-IP>:8081/sequence  (braucht --vision)
# Beenden: Strg+C in diesem Terminal.
#
# Laeuft der Kamera-Dienst (setup_vision_service.sh), werden nur die Skripte
# aktualisiert, der Dienst neu gestartet und der Browser geoeffnet - die Kamera
# kann nur ein Programm gleichzeitig oeffnen.
set -e
PI="192.168.2.2"
PORT=8081
HERE="$(cd "$(dirname "$0")" && pwd)"
CTL="$(mktemp -d)/ssh-ctl"
SSH_OPTS=(-o ControlMaster=auto -o ControlPath="$CTL" -o ControlPersist=2m)
ssh "${SSH_OPTS[@]}" "pi@$PI" "mkdir -p ~/yolo-lab/vision ~/yolo-lab/models"
scp "${SSH_OPTS[@]}" -q "$HERE/camera_stream.py" "pi@$PI:yolo-lab/"
scp "${SSH_OPTS[@]}" -q "$HERE"/vision/*.py "pi@$PI:yolo-lab/vision/"
scp "${SSH_OPTS[@]}" -q -r "$HERE"/models/* "pi@$PI:yolo-lab/models/"
if ssh "${SSH_OPTS[@]}" "pi@$PI" "systemctl is-active --quiet rov-vision.service"; then
  echo "Kamera-Dienst laeuft auf dem Pi: starte ihn mit den neuen Skripten neu (sudo-Passwort = Pi-Passwort)."
  ssh -t "${SSH_OPTS[@]}" "pi@$PI" "sudo systemctl restart rov-vision.service"
  sleep 6
  open "http://$PI:$PORT"
  echo "Browser: http://$PI:$PORT   (Optionen des Dienstes stehen in pi/rov-vision.service)"
  exit 0
fi
( sleep 8; open "http://$PI:$PORT" ) &
echo "Browser oeffnet sich gleich: http://$PI:$PORT   (Beenden mit Strg+C)"
ssh -t "${SSH_OPTS[@]}" "pi@$PI" "cd ~/yolo-lab && venv/bin/python camera_stream.py --port $PORT $*"
