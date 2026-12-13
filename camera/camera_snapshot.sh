#!/bin/bash
# Ein Kamerabild vom Pi auf den Mac holen (Pi-Passwort wird einmal abgefragt).
# Probiert zuerst USB-Kameras (UVC, ueber OpenCV aus ~/yolo-lab/venv), dann
# ein Pi-Kameramodul (rpicam-still). Ergebnis: camera/snap.jpg, wird geoeffnet.
#
#   bash camera_snapshot.sh            (Pi = 192.168.2.2)
set -e
PI="${1:-192.168.2.2}"
HERE="$(cd "$(dirname "$0")" && pwd)"
CTL="$(mktemp -d)/ssh-ctl"
SSH_OPTS=(-o ControlMaster=auto -o ControlPath="$CTL" -o ControlPersist=5m)
mkdir -p "$HERE/camera"

ssh "${SSH_OPTS[@]}" "pi@$PI" 'bash -s' <<'REMOTE'
cd ~
echo "--- USB-Geraete:"; lsusb 2>/dev/null | grep -v -i "hub" || true
echo "--- Kameras (v4l2):"; ls -l /dev/v4l/by-id/ 2>/dev/null || echo "keine USB-Videogeraete unter /dev/v4l/by-id"
rm -f ~/snap.jpg
if [ -x ~/yolo-lab/venv/bin/python ] && ls /dev/v4l/by-id/*video-index0 >/dev/null 2>&1; then
  ~/yolo-lab/venv/bin/python - <<'PY'
import glob, os, cv2
devs = sorted(glob.glob("/dev/v4l/by-id/*video-index0"))
for dev in devs:
    cap = cv2.VideoCapture(os.path.realpath(dev), cv2.CAP_V4L2)
    if not cap.isOpened():
        print("nicht zu oeffnen (evtl. belegt):", dev); continue
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    frame = None
    for _ in range(15):  # erste Bilder sind oft dunkel (Belichtung)
        ok, img = cap.read()
        if ok: frame = img
    cap.release()
    if frame is not None:
        cv2.imwrite(os.path.expanduser("~/snap.jpg"), frame)
        print("BILD OK von", dev, "->", os.path.realpath(dev), frame.shape)
        break
else:
    print("USB-Kamera lieferte kein Bild")
PY
fi
if [ ! -f ~/snap.jpg ] && command -v rpicam-still >/dev/null; then
  echo "--- Versuche Pi-Kameramodul (rpicam-still) ..."
  rpicam-still -n -t 800 --width 1280 --height 720 -o ~/snap.jpg 2>&1 | tail -3 || true
fi
[ -f ~/snap.jpg ] && echo "SNAPSHOT_OK" || echo "KEIN BILD - Kamera angeschlossen/erkannt?"
REMOTE

if scp "${SSH_OPTS[@]}" -q "pi@$PI:snap.jpg" "$HERE/camera/snap.jpg" 2>/dev/null; then
  echo "Bild gespeichert: $HERE/camera/snap.jpg"
  open "$HERE/camera/snap.jpg"
fi
ssh "${SSH_OPTS[@]}" -O exit "pi@$PI" 2>/dev/null || true
