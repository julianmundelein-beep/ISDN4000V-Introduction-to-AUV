#!/usr/bin/env python3
"""YOLO26n gegen YOLO11n auf dem Golfball-Datensatz vergleichen (am Mac).

Beide Modelle starten von den offiziellen COCO-Gewichten und werden mit
denselben Einstellungen wie unser bisheriges Golfball-Modell trainiert
(imgsz 320, 100 Epochen, seed 0). Danach: Genauigkeit auf den Pruefbildern und
Export nach NCNN FP16 fuer den Geschwindigkeitstest auf dem Pi.

ACHTUNG: Beim ersten Lauf laedt Ultralytics yolo26n.pt und yolo11n.pt (je ca.
5 MB) von github.com/ultralytics/assets herunter.

    ~/.cache/isdn-venv/bin/python compare_yolo26.py            beide trainieren und vergleichen
    ~/.cache/isdn-venv/bin/python compare_yolo26.py --epochs 30   schneller Probelauf

Ergebnis: results/yolo26_vs_yolo11.md und models/golfball26-fp16-320_ncnn_model
(nur wenn YOLO26n besser ist, lohnt der Tausch; Geschwindigkeit entscheidet der Pi:
bash run_bench_pi.sh).

Einordnung: Ein unabhaengiger Benchmark auf dem Pi 5 (ONNX, CPU) fand YOLO26n nur
ca. 12 % schneller als YOLO11n; der Hersteller nennt bis zu 43 % (CPU, ONNX).
Der Vorteil von YOLO26 liegt im NMS-freien Kopf - wie viel davon mit NCNN FP16
bei 320 px uebrig bleibt, zeigt nur die Messung.
"""
import argparse
import os
import shutil
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
WORK = Path(os.path.expanduser("~/.cache/isdn-yolo-train"))
DATA = WORK / "data" / "data.yml"


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--device", default="mps")
    args = parser.parse_args()
    if not DATA.exists():
        raise SystemExit(f"Datensatz fehlt: {DATA}")
    from ultralytics import YOLO

    os.chdir(WORK)   # heruntergeladene Gewichte landen hier, nicht in iCloud
    rows = []
    for tag, weights in (("yolo11n", "yolo11n.pt"), ("yolo26n", "yolo26n.pt")):
        name = f"cmp_{tag}_320"
        started = time.time()
        model = YOLO(weights)
        model.train(data=str(DATA), epochs=args.epochs, patience=30, imgsz=320, batch=16, seed=0,
                    device=args.device, workers=2, project=str(WORK / "runs"), name=name, exist_ok=True,
                    verbose=False)
        best = WORK / "runs" / name / "weights" / "best.pt"
        metrics = YOLO(str(best)).val(data=str(DATA), imgsz=320, device=args.device, verbose=False)
        exported = YOLO(str(best)).export(format="ncnn", half=True, imgsz=320)
        target = HERE / "models" / f"golfball{tag[4:6]}-cmp-fp16-320_ncnn_model"
        if target.exists():
            shutil.rmtree(target)
        shutil.copytree(exported, target)
        rows.append((tag, metrics.box.map50, metrics.box.map, metrics.box.mp, metrics.box.mr,
                     (time.time() - started) / 60.0, target.name))

    out = HERE / "results" / "yolo26_vs_yolo11.md"
    out.parent.mkdir(exist_ok=True)
    lines = ["| Modell | mAP50 | mAP50-95 | Precision | Recall | Trainingszeit (min) | NCNN-Export |",
             "|---|---:|---:|---:|---:|---:|---|"]
    for tag, m50, m, p, r, minutes, export in rows:
        lines.append(f"| {tag} | {m50:.3f} | {m:.3f} | {p:.3f} | {r:.3f} | {minutes:.0f} | `models/{export}` |")
    lines.append("")
    lines.append(f"Datensatz: {DATA} (Golfball, 1 Klasse), imgsz 320, {args.epochs} Epochen, seed 0. "
                 "Bisheriges Modell (Start: pretrained.pt aus dem Lab): mAP50 0,86 / mAP50-95 0,55.")
    out.write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"\nGeschrieben: {out}")


if __name__ == "__main__":
    main()
