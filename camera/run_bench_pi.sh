#!/bin/bash
# YOLO-Benchmark auf dem Pi ausfuehren (Pi-Passwort wird einmal abgefragt).
# Kopiert Gewichte (aus ~/Downloads/weights.zip), Pruefbilder und bench.py nach
# ~/yolo-lab auf dem Pi, richtet beim ersten Mal eine Python-Umgebung ein und
# holt die Ergebnisse zurueck. Der Pi braucht KEIN Internet: Die Pakete werden
# am Mac fuer ARM64-Linux heruntergeladen (Cache ~/.cache/isdn-yolo-wheels) und
# per LAN-Kabel kopiert.
#
#   bash run_bench_pi.sh            (Pi = 192.168.2.2)
set -e
PI="${1:-192.168.2.2}"
HERE="$(cd "$(dirname "$0")" && pwd)"
WEIGHTS_ZIP="$HOME/Downloads/weights.zip"
DATASET="$HOME/Downloads/dataset"
STAGE="$(mktemp -d)"
CTL="$STAGE/ssh-ctl"
SSH_OPTS=(-o ControlMaster=auto -o ControlPath="$CTL" -o ControlPersist=15m)

echo "1/4 Bereite Dateien vor ..."
unzip -q "$WEIGHTS_ZIP" -d "$STAGE"
find "$STAGE/weights" -name "__pycache__" -prune -exec rm -rf {} +
mkdir -p "$STAGE/dataset/images" "$STAGE/dataset/labels"
cp -R "$DATASET/images/val" "$STAGE/dataset/images/"
cp -R "$DATASET/labels/val" "$STAGE/dataset/labels/"
printf "path: /home/pi/yolo-lab/dataset\ntrain: images/val\nval: images/val\nnames:\n  0: snack_package\n  1: box\n" > "$STAGE/dataset/data_pi.yml"
cp "$HERE/bench.py" "$STAGE/"

echo "2/4 Verbinde mit pi@$PI (Passwort) und kopiere ..."
ssh "${SSH_OPTS[@]}" "pi@$PI" "mkdir -p ~/yolo-lab && rm -rf ~/yolo-lab/weights ~/yolo-lab/dataset"
scp "${SSH_OPTS[@]}" -q -r "$STAGE/weights" "$STAGE/dataset" "$STAGE/bench.py" "$HERE/models" "pi@$PI:yolo-lab/"

echo "3/4 Python-Umgebung auf dem Pi pruefen ..."
if ! ssh "${SSH_OPTS[@]}" "pi@$PI" 'cd ~/yolo-lab && venv/bin/python -c "import ultralytics, onnxruntime" 2>/dev/null'; then
  PYTAG=$(ssh "${SSH_OPTS[@]}" "pi@$PI" 'python3 -c "import sys; print(\"%d.%d\" % sys.version_info[:2])"')
  CACHE="$HOME/.cache/isdn-yolo-wheels/cp${PYTAG/./}"
  echo "    Pi hat Python $PYTAG - lade Pakete am Mac nach $CACHE ..."
  mkdir -p "$CACHE"
  PLAT=(--only-binary=:all: --python-version "$PYTAG" --timeout 120 --retries 5
        --platform manylinux_2_28_aarch64 --platform manylinux_2_17_aarch64
        --platform manylinux2014_aarch64 --platform linux_aarch64 --platform any)
  if ! ls "$CACHE"/torch-*+cpu-*.whl >/dev/null 2>&1 || ! ls "$CACHE"/ultralytics-*.whl >/dev/null 2>&1; then
    # Zuerst PyTorch als CPU-Build (der PyPI-Build fuer ARM64-Linux ist die
    # CUDA-Variante und braucht Nvidia-Bibliotheken, die am Mac nicht mitgeladen werden).
    python3 -m pip download torch torchvision -q -d "$CACHE" --no-deps \
      --index-url https://download.pytorch.org/whl/cpu "${PLAT[@]}"
    for PKG in "ultralytics onnx onnxruntime" ncnn MNN; do
      python3 -m pip download $PKG -q -d "$CACHE" --find-links "$CACHE" "${PLAT[@]}" \
        || echo "    Hinweis: $PKG nicht fuer den Pi verfuegbar, wird uebersprungen"
    done
    rm -f "$CACHE"/torch-[0-9]*[0-9]-cp*-manylinux*.whl  # CUDA-Build entfernen, falls doch geladen
  else
    echo "    Pakete schon im Cache."
  fi
  echo "    Kopiere Pakete auf den Pi (einige 100 MB) ..."
  ssh "${SSH_OPTS[@]}" "pi@$PI" "rm -rf ~/yolo-lab/wheels"
  scp "${SSH_OPTS[@]}" -q -r "$CACHE" "pi@$PI:yolo-lab/wheels"
  echo "    Installiere ohne Internet ..."
  ssh "${SSH_OPTS[@]}" "pi@$PI" '
    set -e
    cd ~/yolo-lab
    rm -rf venv
    python3 -m venv venv || { echo "python3-venv fehlt auf dem Pi"; exit 1; }
    venv/bin/pip install -q --no-index --find-links wheels ultralytics onnx onnxruntime
    venv/bin/pip install -q --no-index --find-links wheels ncnn || echo "    ncnn nicht installiert"
    venv/bin/pip install -q --no-index --find-links wheels MNN || echo "    MNN nicht installiert"
  '
fi

echo "    Benchmark laeuft (einige Minuten) ..."
ssh "${SSH_OPTS[@]}" "pi@$PI" 'cd ~/yolo-lab && YOLO_OFFLINE=true venv/bin/python bench.py --rounds 3'

echo "4/4 Hole Ergebnisse ..."
mkdir -p "$HERE/results"
scp "${SSH_OPTS[@]}" -q "pi@$PI:yolo-lab/results/*" "$HERE/results/"
ssh "${SSH_OPTS[@]}" -O exit "pi@$PI" 2>/dev/null || true
rm -rf "$STAGE"
echo "Fertig. Tabelle: $HERE/results/results.md (Beispielbilder daneben)"
