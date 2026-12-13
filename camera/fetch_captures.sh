#!/bin/bash
# Alle aufgenommenen Fotos (~/yolo-lab/captures auf dem Pi) auf den Mac holen.
# Ziel: YOLO-Lab/captures/  (bereits vorhandene Dateien werden uebersprungen)
set -e
PI="${1:-192.168.2.2}"
HERE="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$HERE/captures"
echo "Hole Fotos von pi@$PI (Passwort) ..."
rsync -a --ignore-existing --info=progress2 "pi@$PI:yolo-lab/captures/" "$HERE/captures/" 2>/dev/null \
  || rsync -a --ignore-existing "pi@$PI:yolo-lab/captures/" "$HERE/captures/"
N=$(ls "$HERE/captures"/*.jpg 2>/dev/null | wc -l | tr -d ' ')
echo "Fertig: $N Fotos in $HERE/captures"
open "$HERE/captures"
