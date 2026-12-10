"""Labels for real flight frames with SEVERAL prints in view, from detector passes over the frames.

    python real_labels_multi.py PASS_TAG[,PASS_TAG...] [OUT_SUFFIX]

One hover observation is six frames of the same view. The boxes of all passes over those six frames
are grouped by overlap; a group found often enough is one print, and every frame of the observation
gets it (its own box, or the group's median where it was missed). The class is the vote of the group.
A group around a whole sheet (it contains another group and is taller) is dropped.
Observations without any group are left out. Writes runs/detector/data/real2_train and real2_val;
the val flights are the ones whose labels were checked by eye.
"""
import json
import os
import pathlib
import shutil
import statistics
import sys

import cv2
import numpy as np

ROOTS = [pathlib.Path(p) for p in os.environ.get("OBJECTPILOT_RUNS", "runs").split(os.pathsep)]


def flight_dir(name):
    """The folder of a flight under one of the run folders in OBJECTPILOT_RUNS (default: runs)."""
    for root in ROOTS:
        if (root/name/"flight.jsonl").exists():
            return root/name
    raise SystemExit(f"flight {name} not found under {[str(r) for r in ROOTS]}")
DATA = pathlib.Path("runs/detector/data")
A, B = pathlib.PurePosixPath("approach-2026-11-13"), pathlib.PurePosixPath("approach-2026-11-14")
FLIGHTS = [
    (A/"03-search-1.8m-distractors", "approach-2026-11-13__03-search-1.8m-distractors", "train"),
    (A/"03-search-1.8m-distractors_harderss", "approach-2026-11-13__03-search-1.8m-distractors_harderss", "train"),
    (B/"01-outOfSight-distraction-1.8m", "approach-2026-11-14__01-outOfSight-distraction-1.8m", "train"),
    (B/"03-outOfSight-distraction-1.8m", "approach-2026-11-14__03-outOfSight-distraction-1.8m", "train"),
    (B/"04-outOfSight-distraction-1.8m", "approach-2026-11-14__04-outOfSight-distraction-1.8m", "train"),
    (B/"06-outOfSight-distraction-2.5m", "approach-2026-11-14__06-outOfSight-distraction-2.5m", "train"),
    (B/"07-outOfSight-distraction-2.5m", "approach-2026-11-14__07-outOfSight-distraction-2.5m", "val"),
    ("approach-voice-06", "approach-voice-06", "train"), ("approach-voice-07", "approach-voice-07", "train"),
    ("free-2026-11-24"+"/"+"01-100cm-straight-1.8m", "free-2026-11-24__01-100cm-straight-1.8m", "train"),
    ("free-2026-11-24"+"/"+"03-93cm-2.3m", "free-2026-11-24__03-93cm-2.3m", "train"),
    ("free-2026-11-24"+"/"+"03-93cm-2.3m-part2", "free-2026-11-24__03-93cm-2.3m-part2", "train"),
    ("tour-close-01", "tour-close-01", "train"), ("tour-close-02", "tour-close-02", "train"),
    ("tour-close-03", "tour-close-03", "val"),
    ("track-10", "track-10", "train"), ("track-13", "track-13", "train"),
]
SAME = {24: 24, 26: 24, 28: 24, 39: 39, 41: 41}      # a print of a backpack was called handbag or suitcase
passes = sys.argv[1].split(",")
suffix = sys.argv[2] if len(sys.argv) > 2 else "real2"


def iou(a, b):
    ax0, ay0, ax1, ay1 = a[0]-a[2]/2, a[1]-a[3]/2, a[0]+a[2]/2, a[1]+a[3]/2
    bx0, by0, bx1, by1 = b[0]-b[2]/2, b[1]-b[3]/2, b[0]+b[2]/2, b[1]+b[3]/2
    inter = max(0, min(ax1, bx1)-max(ax0, bx0))*max(0, min(ay1, by1)-max(ay0, by0))
    return inter/max(a[2]*a[3]+b[2]*b[3]-inter, 1e-9)


def is_print(image, box):
    """A picture on a white sheet: paper around the box on most sides, colour or dark inside it.
    Chairs, wall panels, blank board and real bags fail one of the two."""
    hgt, wid = image.shape[:2]
    cx, cy, w, h = box[0]*wid, box[1]*hgt, box[2]*wid, box[3]*hgt
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    sat, lum = hsv[..., 1].astype(np.float32), hsv[..., 2].astype(np.float32)
    top = np.percentile(lum, 95)

    def part(x0, y0, x1, y1):
        x0, y0, x1, y1 = (int(round(v)) for v in (max(0, x0), max(0, y0), min(wid, x1), min(hgt, y1)))
        return (sat[y0:y1, x0:x1], lum[y0:y1, x0:x1]) if x1-x0 >= 2 and y1-y0 >= 2 else None
    m = .16
    strips = [part(cx-w/2-m*w, cy-h/2, cx-w/2-.03*w, cy+h/2), part(cx+w/2+.03*w, cy-h/2, cx+w/2+m*w, cy+h/2),
              part(cx-w/2, cy-h/2-m*h, cx+w/2, cy-h/2-.03*h), part(cx-w/2, cy+h/2+.03*h, cx+w/2, cy+h/2+m*h)]
    paper = [float(((s < 55) & (v > .7*top)).mean()) for s, v in (x for x in strips if x is not None)]
    inside = part(cx-.4*w, cy-.4*h, cx+.4*w, cy+.4*h)
    if inside is None or len(paper) < 2:
        return False
    filled = float(((inside[0] > 70) | (inside[1] < .45*top)).mean())
    return sum(v > .5 for v in paper) >= max(2, len(paper)-1) and filled > .2


def groups_of(found, need=3):
    """found: [(frame index, class, conf, box)]. Returns [(class, median box, {frame index: box})]."""
    groups = []
    for item in sorted(found, key=lambda v: -v[2]):
        for g in groups:
            if iou(g["box"], item[3]) >= .45:
                g["items"].append(item)
                break
        else:
            groups.append(dict(box=item[3], items=[item]))
    out = []
    for g in groups:
        items = g["items"]
        if len(items) < need or max(i[2] for i in items) < .5:
            continue
        votes = {}
        for _, cls, conf, _ in items:
            votes[cls] = votes.get(cls, 0.)+conf
        cls = max(votes, key=votes.get)
        box = tuple(statistics.median(i[3][k] for i in items) for k in range(4))
        own = {}
        for frame, _, conf, b in sorted(items, key=lambda v: v[2]):
            own[frame] = b
        out.append((cls, box, own))
    # a group around the whole sheet: it holds another group's centre and is taller
    keep = []
    for k, (cls, box, own) in enumerate(out):
        inner = any(j != k and abs(o[1][0]-box[0]) < box[2]/2 and abs(o[1][1]-box[1]) < box[3]/2 and box[3] > 1.25*o[1][3]
                    for j, o in enumerate(out))
        if not inner:
            keep.append((cls, box, own))
    return keep


for folder, key, split in FLIGHTS:
    folder = flight_dir(str(folder))
    rows = [json.loads(line) for line in open(folder/"flight.jsonl", encoding="utf-8")]
    found = {}
    for tag in passes:
        path = pathlib.Path("runs/detector/passes")/tag/f"{key}.json"
        if not path.exists():
            continue
        base = tag.startswith("m960") or tag.startswith("s640")       # the stock models: map their classes
        for name, boxes in json.loads(path.read_text()).items():
            for b in boxes:
                if b[0] in (24, 39, 41) or (base and b[0] in SAME):
                    found.setdefault(name, []).append((SAME[b[0]], b[1], tuple(b[2:6])))
    out_images, out_labels = DATA/f"{suffix}_{split}"/"images", DATA/f"{suffix}_{split}"/"labels"
    out_images.mkdir(parents=True, exist_ok=True)
    out_labels.mkdir(parents=True, exist_ok=True)
    kept = targets = filled = 0
    for r in rows:
        if r.get("event") != "observe" or not r.get("images"):
            continue
        names = [n for n in r["images"] if (folder/"frames"/n).exists()]
        every = [(k, cls, conf, box) for k, n in enumerate(names) for cls, conf, box in found.get(n, []) if conf >= .25]
        first = cv2.imread(str(folder/"frames"/names[0])) if names else None
        groups = [g for g in groups_of(every) if is_print(first, g[1])]
        if not groups:
            continue
        for k, name in enumerate(names):
            lines = []
            for cls, box, own in groups:
                cx, cy, w, h = own.get(k, box)
                filled += k not in own
                x0, y0, x1, y1 = max(0., cx-w/2), max(0., cy-h/2), min(1., cx+w/2), min(1., cy+h/2)
                lines.append(f"{cls} {(x0+x1)/2:.5f} {(y0+y1)/2:.5f} {x1-x0:.5f} {y1-y0:.5f}\n")
            global_name = f"{key}__{name}"
            shutil.copyfile(folder/"frames"/name, out_images/global_name)
            (out_labels/(pathlib.Path(global_name).stem+".txt")).write_text("".join(lines))
            kept += 1
            targets += len(lines)
    print(f"{key:58s} {split:5s} frames {kept:4d} targets {targets:4d} filled in {filled}")
