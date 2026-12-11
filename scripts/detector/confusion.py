"""Class confusion matrix of a detector on a labelled folder (images/, labels/), at the flights' threshold.

    python confusion.py WEIGHTS IMGSZ DATA_DIR OUT_DIR [CONF] [LIMIT]

Rows are the labelled print class (backpack, bottle, cup) plus "background"; columns are what
the detector reported for it at confidence >= CONF (default 0.25, as in flight):
  - a print class, if the most confident box overlapping the label (IoU >= 0.5) has that class;
  - "other COCO" if that box is another of the 80 classes (e.g. handbag, suitcase);
  - "missed" if no box overlaps it.
The background row counts boxes of the three print classes that match no label (false boxes).
Use it on the same held-out folders as evaluate.py; the labels of real frames with several
prints come from detector passes, so a print that no pass found is not counted (see
research/DETECTOR.md).
"""
import os
import pathlib
import sys

root = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root/"src"))
os.environ["YOLO_CONFIG_DIR"] = str(root/"runs"/"detector"/"cfg")
from objectpilot import confusion  # noqa: E402

NAMES = {24: "backpack", 39: "bottle", 41: "cup"}
ROWS = [*NAMES.values(), "background"]
COLUMNS = [*NAMES.values(), "other COCO", "missed"]
DISPLAY = {"background": "false box"}   # row: boxes on no print, by the class reported


def iou(a, b):
    ax0, ay0, ax1, ay1 = a[0]-a[2]/2, a[1]-a[3]/2, a[0]+a[2]/2, a[1]+a[3]/2
    bx0, by0, bx1, by1 = b[0]-b[2]/2, b[1]-b[3]/2, b[0]+b[2]/2, b[1]+b[3]/2
    inter = max(0, min(ax1, bx1)-max(ax0, bx0))*max(0, min(ay1, by1)-max(ay0, by0))
    return inter/max(a[2]*a[3]+b[2]*b[3]-inter, 1e-9)


def classify(gt, det, conf):
    """(pairs, false boxes) for one image. gt: [[cls, x, y, w, h]]; det: [(cls, score, [x, y, w, h])]."""
    pairs, used = [], set()
    for g in gt:
        cls, box = int(g[0]), g[1:5]
        if cls not in NAMES:
            continue
        over = sorted(((s, i, c) for i, (c, s, b) in enumerate(det) if s >= conf and iou(box, b) >= .5), reverse=True)
        same = [o for o in over if o[2] == cls]
        if same:                      # the right class anywhere on the print counts as found
            used.add(same[0][1])
            pairs.append((NAMES[cls], NAMES[cls]))
        elif over:
            c = over[0][2]
            pairs.append((NAMES[cls], NAMES.get(c, "other COCO")))
            used.add(over[0][1])
        else:
            pairs.append((NAMES[cls], "missed"))
    false = [NAMES[c] for i, (c, s, b) in enumerate(det)
             if c in NAMES and s >= conf and i not in used
             and not any(int(g[0]) == c and iou(g[1:5], b) >= .5 for g in gt)]
    return pairs, false


def main(argv):
    if len(argv) < 4:
        print(__doc__)
        return 1
    from ultralytics import YOLO
    weights, imgsz, data, out = argv[0], int(argv[1]), pathlib.Path(argv[2]), pathlib.Path(argv[3])
    conf = float(argv[4]) if len(argv) > 4 else .25
    limit = int(argv[5]) if len(argv) > 5 else None
    model = YOLO(weights)
    images = sorted((data/"images").glob("*.jpg"))[:limit]
    pairs, false_boxes = [], []
    for k in range(0, len(images), 8):
        batch = images[k:k+8]
        for path, r in zip(batch, model.predict([str(p) for p in batch], imgsz=imgsz, conf=.10, verbose=False)):
            label = data/"labels"/(path.stem+".txt")
            gt = [[float(v) for v in line.split()] for line in (label.read_text().splitlines() if label.exists() else [])]
            det = [(int(c), float(s), list(map(float, b)))
                   for c, s, b in zip(r.boxes.cls.tolist(), r.boxes.conf.tolist(), r.boxes.xywhn.tolist())]
            p, f = classify(gt, det, conf)
            pairs += p
            false_boxes += f
    counts = confusion.matrix(pairs + [("background", c) for c in false_boxes], ROWS, COLUMNS)
    name = f"detector_confusion_{pathlib.Path(weights).stem}_{imgsz}"
    summary = confusion.save_all(counts, ROWS, out, name, display=DISPLAY,
                                 title=f"{pathlib.Path(weights).name}, {imgsz} px, conf {conf}, {len(images)} images",
                                 extra=dict(images=len(images), conf=conf,
                                            false_boxes_per_image=round(len(false_boxes)/max(1, len(images)), 3)))
    print(confusion.to_markdown(counts, ROWS, DISPLAY))
    print({k: v for k, v in summary.items() if k != "counts"})
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
