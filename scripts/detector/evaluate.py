"""Recall of a detector on a labelled folder (images/, labels/), at the confidence the flights use.

    python evaluate.py WEIGHTS IMGSZ DATA_DIR OUT_JSON [LIMIT]
"""
import json, os, pathlib, sys
root = pathlib.Path(__file__).resolve().parents[2]
os.environ["YOLO_CONFIG_DIR"] = str(root/"runs"/"detector"/"cfg")
from ultralytics import YOLO
weights, imgsz, data, out = sys.argv[1], int(sys.argv[2]), pathlib.Path(sys.argv[3]), sys.argv[4]
limit = int(sys.argv[5]) if len(sys.argv) > 5 else None
NAMES = {24: "backpack", 39: "bottle", 41: "cup"}
BINS = (("far, under 0.12", 0, .12), ("0.12 to 0.25", .12, .25), ("near, over 0.25", .25, 9))

def iou(a, b):
    ax0, ay0, ax1, ay1 = a[0]-a[2]/2, a[1]-a[3]/2, a[0]+a[2]/2, a[1]+a[3]/2
    bx0, by0, bx1, by1 = b[0]-b[2]/2, b[1]-b[3]/2, b[0]+b[2]/2, b[1]+b[3]/2
    inter = max(0, min(ax1, bx1)-max(ax0, bx0))*max(0, min(ay1, by1)-max(ay0, by0))
    return inter/max(a[2]*a[3]+b[2]*b[3]-inter, 1e-9)

model = YOLO(weights)
images = sorted((data/"images").glob("*.jpg"))[:limit]
rows, false_boxes, other = [], 0, {}
for k in range(0, len(images), 8):
    batch = images[k:k+8]
    for path, r in zip(batch, model.predict([str(p) for p in batch], imgsz=imgsz, conf=.10, verbose=False)):
        label = data/"labels"/(path.stem+".txt")
        gt = [[float(v) for v in line.split()] for line in (label.read_text().splitlines() if label.exists() else [])]
        det = [(int(c), float(s), [float(v) for v in xywhn]) for c, s, xywhn in zip(r.boxes.cls.tolist(), r.boxes.conf.tolist(), r.boxes.xywhn.tolist())]
        used = set()
        for g in gt:
            cls, box = int(g[0]), g[1:5]
            same = [(s, i) for i, (c, s, b) in enumerate(det) if c == cls and iou(box, b) >= .5]
            best = max(same, default=(0., None))
            if best[1] is not None:
                used.add(best[1])
            wrong = max(((s, c) for c, s, b in det if c != cls and iou(box, b) >= .5), default=(0., None))
            if best[0] < .25 and wrong[0] >= .25:
                key = f"{NAMES.get(cls, cls)} -> {model.names[wrong[1]]}"
                other[key] = other.get(key, 0)+1
            rows.append(dict(cls=cls, h=box[3], conf=best[0]))
        false_boxes += sum(1 for i, (c, s, b) in enumerate(det) if c in NAMES and s >= .25 and i not in used
                           and not any(int(g[0]) == c and iou(g[1:5], b) >= .5 for g in gt))
summary = dict(weights=weights, imgsz=imgsz, data=str(data), images=len(images), targets=len(rows),
               false_boxes_per_image=round(false_boxes/max(1, len(images)), 3), taken_for=other, by_class={}, by_size={})
for cls, name in NAMES.items():
    part = [r for r in rows if r["cls"] == cls]
    if part:
        summary["by_class"][name] = dict(n=len(part), found_at_025=round(sum(r["conf"] >= .25 for r in part)/len(part), 3),
                                         found_at_050=round(sum(r["conf"] >= .5 for r in part)/len(part), 3))
        for label, low, high in BINS:
            sub = [r for r in part if low <= r["h"] < high]
            if sub:
                summary["by_size"][f"{name}, {label}"] = dict(n=len(sub), found_at_025=round(sum(r["conf"] >= .25 for r in sub)/len(sub), 3))
pathlib.Path(out).write_text(json.dumps(summary, indent=1))
print(json.dumps(summary, indent=1))
