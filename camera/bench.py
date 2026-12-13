#!/usr/bin/env python3
"""YOLO-Benchmark auf dem Raspberry Pi 5: alle exportierten Formate vergleichen.

Misst je Format und Genauigkeit:
  - FPS: reine Erkennung (ohne Laden), ueber alle Pruefbilder, mehrere Runden
  - mAP50 / mAP50-95 auf den Pruefbildern (dataset/images/val)
  - Dateigroesse
Speichert je Modell ein Beispielbild mit Kaesten und eine Tabelle (results.md/.csv).
"""
import argparse
import csv
import time
from pathlib import Path

import cv2
from ultralytics import YOLO

MODELS = [
    ("PyTorch", "FP32", "best.pt"),
    ("ONNX", "FP32", "yolo11n-fp32.onnx"),
    ("ONNX", "FP16", "yolo11n-fp16.onnx"),
    ("ONNX", "INT8", "yolo11n-int8.onnx"),
    ("NCNN", "FP32", "yolo11n-fp32_ncnn_model"),
    ("NCNN", "FP16", "yolo11n-fp16_ncnn_model"),
    ("MNN", "FP32", "yolo11n-fp32.mnn"),
    ("MNN", "FP16", "yolo11n-fp16.mnn"),
    ("MNN", "INT8", "yolo11n-int8.mnn"),
    ("NCNN", "FP16 @416", "models/yolo11n-fp16-416_ncnn_model", 416),
    ("NCNN", "FP16 @320", "models/yolo11n-fp16-320_ncnn_model", 320),
]


def size_mb(path: Path) -> float:
    if path.is_dir():
        return sum(f.stat().st_size for f in path.rglob("*") if f.is_file()) / 1e6
    return path.stat().st_size / 1e6


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", default="weights")
    parser.add_argument("--data", default="dataset/data_pi.yml")
    parser.add_argument("--images", default="dataset/images/val")
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--out", default="results")
    args = parser.parse_args()

    images = sorted(str(p) for p in Path(args.images).glob("*.jp*g"))
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = []

    for entry in MODELS:
        fmt, prec, name = entry[:3]
        imgsz = entry[3] if len(entry) > 3 else args.imgsz
        path = Path(name) if name.startswith("models/") else Path(args.weights) / name
        row = {"format": fmt, "precision": prec, "file": name}
        if not path.exists():
            row["note"] = "fehlt"
            rows.append(row)
            continue
        row["size_mb"] = round(size_mb(path), 1)
        print(f"\n=== {fmt} {prec} ({name}) ===", flush=True)
        try:
            model = YOLO(str(path), task="detect")
            for _ in range(2):  # Aufwaermen (erste Laeufe sind langsamer)
                model.predict(images[0], imgsz=imgsz, verbose=False)
            n = 0
            start = time.perf_counter()
            for _ in range(args.rounds):
                for img in images:
                    model.predict(img, imgsz=imgsz, conf=0.3, verbose=False)
                    n += 1
            elapsed = time.perf_counter() - start
            row["fps"] = round(n / elapsed, 1)
            row["ms_per_frame"] = round(1000 * elapsed / n, 1)
            sample = model.predict(images[0], imgsz=imgsz, conf=0.3, verbose=False)[0]
            cv2.imwrite(str(out / f"{fmt}_{prec.replace(' ', '').replace('@', '_')}.jpg"), sample.plot())
            val = model.val(data=args.data, split="val", imgsz=imgsz, batch=1,
                            device="cpu", plots=False, verbose=False)
            row["mAP50"] = round(float(val.box.map50), 3)
            row["mAP50_95"] = round(float(val.box.map), 3)
            print(f"-> {row['fps']} FPS, mAP50-95 {row['mAP50_95']}", flush=True)
        except Exception as error:  # ein Format darf die anderen nicht abbrechen
            row["note"] = f"{type(error).__name__}: {str(error)[:80]}"
            print(f"-> Fehler: {row['note']}", flush=True)
        rows.append(row)

    fields = ["format", "precision", "file", "size_mb", "fps", "ms_per_frame",
              "mAP50", "mAP50_95", "note"]
    with open(out / "results.csv", "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    lines = [
        f"Raspberry Pi 5, CPU, imgsz {args.imgsz}, {len(images)} Pruefbilder x {args.rounds} Runden",
        "",
        "| Format | Genauigkeit | Groesse (MB) | FPS | ms/Bild | mAP50 | mAP50-95 | Hinweis |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        lines.append("| {format} | {precision} | {s} | {f} | {m} | {a} | {b} | {n} |".format(
            s=r.get("size_mb", ""), f=r.get("fps", ""), m=r.get("ms_per_frame", ""),
            a=r.get("mAP50", ""), b=r.get("mAP50_95", ""), n=r.get("note", ""), **r))
    (out / "results.md").write_text("\n".join(lines) + "\n")
    print("\n" + "\n".join(lines))


if __name__ == "__main__":
    main()
