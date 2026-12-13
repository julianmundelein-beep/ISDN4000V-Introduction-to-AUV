| Modell | mAP50 | mAP50-95 | Precision | Recall | Trainingszeit (min) | NCNN-Export |
|---|---:|---:|---:|---:|---:|---|
| yolo11n | 0.917 | 0.566 | 0.892 | 0.920 | 3 | `models/golfball11-cmp-fp16-320_ncnn_model` |
| yolo26n | 0.863 | 0.539 | 0.850 | 0.889 | 2 | `models/golfball26-cmp-fp16-320_ncnn_model` |

Datensatz: /Users/julianmundelein/.cache/isdn-yolo-train/data/data.yml (Golfball, 1 Klasse), imgsz 320, 100 Epochen, seed 0. Bisheriges Modell (Start: pretrained.pt aus dem Lab): mAP50 0,86 / mAP50-95 0,55.

Hinweise (2026-11-16): Beide Trainings endeten vorzeitig (keine Verbesserung ueber 30 Epochen): YOLO11n nach 70 Epochen (bestes Modell aus Epoche 40), YOLO26n nach 58 (Epoche 28). Ein Lauf je Modell, Pruefsatz mit 27 Baellen - Unterschiede von wenigen Hundertsteln sind nicht belastbar. Geschwindigkeit auf dem Pi ist noch nicht gemessen.
