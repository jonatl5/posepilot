"""One fine-tuned model in one pass against the two stock models the flights use together.

    python compare_one_pass.py NEW_WEIGHTS DATA_DIR[,DATA_DIR...] OUT_JSON

For every labelled target: the best confidence of a matching box (same class, IoU 0.5 or more)
from each of: stock YOLO11s at 640, stock YOLO11m at 960, the new model at 640, the new model at 960.
"Stock, both" is what the flights do while the target is small or unseen: found if either finds it.
"""
import json
import os
import pathlib
import sys

root = pathlib.Path(__file__).resolve().parents[2]
os.environ["YOLO_CONFIG_DIR"] = str(root/"runs"/"detector"/"cfg")
from ultralytics import YOLO

new, folders, out = sys.argv[1], [pathlib.Path(p) for p in sys.argv[2].split(",")], sys.argv[3]
NAMES = {24: "backpack", 39: "bottle", 41: "cup"}
RUNS = (("stock_s640", str(root/"models"/"yolo11s.pt"), 640), ("stock_m960", str(root/"models"/"yolo11m.pt"), 960),
        ("new_640", new, 640), ("new_960", new, 960))
BINS = (("under 0.08", 0, .08), ("0.08 to 0.12", .08, .12), ("0.12 to 0.20", .12, .20), ("over 0.20", .20, 9))


def iou(a, b):
    ax0, ay0, ax1, ay1 = a[0]-a[2]/2, a[1]-a[3]/2, a[0]+a[2]/2, a[1]+a[3]/2
    bx0, by0, bx1, by1 = b[0]-b[2]/2, b[1]-b[3]/2, b[0]+b[2]/2, b[1]+b[3]/2
    inter = max(0, min(ax1, bx1)-max(ax0, bx0))*max(0, min(ay1, by1)-max(ay0, by0))
    return inter/max(a[2]*a[3]+b[2]*b[3]-inter, 1e-9)


images = [p for f in folders for p in sorted((f/"images").glob("*.jpg"))]
targets = []
for p in images:
    label = p.parent.parent/"labels"/(p.stem+".txt")
    for line in (label.read_text().splitlines() if label.exists() else []):
        v = [float(x) for x in line.split()]
        targets.append(dict(image=str(p), cls=int(v[0]), box=v[1:5], conf={}))
by_image = {}
for t in targets:
    by_image.setdefault(t["image"], []).append(t)
extra = {}
for tag, weights, imgsz in RUNS:
    model, count = YOLO(weights), 0
    for k in range(0, len(images), 8):
        batch = images[k:k+8]
        for p, r in zip(batch, model.predict([str(x) for x in batch], imgsz=imgsz, conf=.10, verbose=False)):
            det = [(int(c), float(s), [float(v) for v in b]) for c, s, b in zip(r.boxes.cls.tolist(), r.boxes.conf.tolist(), r.boxes.xywhn.tolist())]
            gts = by_image.get(str(p), [])
            for t in gts:
                t["conf"][tag] = max((s for c, s, b in det if c == t["cls"] and iou(t["box"], b) >= .5), default=0.)
            count += sum(1 for c, s, b in det if c in NAMES and s >= .25 and not any(g["cls"] == c and iou(g["box"], b) >= .5 for g in gts))
    extra[tag] = round(count/max(1, len(images)), 3)


def found(t, tags):
    return any(t["conf"].get(tag, 0.) >= .25 for tag in tags)


WAYS = (("stock, both models", ("stock_s640", "stock_m960")), ("new model, one pass at 640", ("new_640",)),
        ("new model, one pass at 960", ("new_960",)), ("new model, both sizes", ("new_640", "new_960")))
summary = dict(new=new, data=[str(f) for f in folders], images=len(images), targets=len(targets), boxes_matching_no_label_per_image=extra, found={})
for name, tags in WAYS:
    rows = {}
    for cls, cname in NAMES.items():
        for label, low, high in BINS:
            part = [t for t in targets if t["cls"] == cls and low <= t["box"][3] < high]
            if part:
                rows[f"{cname}, box height {label}"] = [round(sum(found(t, tags) for t in part)/len(part), 3), len(part)]
        part = [t for t in targets if t["cls"] == cls]
        if part:
            rows[f"{cname}, all"] = [round(sum(found(t, tags) for t in part)/len(part), 3), len(part)]
    summary["found"][name] = rows
pathlib.Path(out).write_text(json.dumps(summary, indent=1))
keys = list(summary["found"][WAYS[0][0]])
print(f"{'':34s}"+"".join(f"{name[:26]:>28s}" for name, _ in WAYS))
for key in keys:
    print(f"{key:34s}"+"".join(f"{summary['found'][name][key][0]:>21.0%} (n {summary['found'][name][key][1]:3d})"[-28:] for name, _ in WAYS))
print("boxes matching no label, per image:", extra)
