"""Labels for real flight frames with ONE print in view, from the flight log and a detector pass.

    python real_labels.py PASS_TAG[,PASS_TAG...]

Within one hover observation (six frames a second apart, the aircraft still) the target's box hardly
moves: frames where the detector missed it get the median box of the frames where it was found. That
turns the detector's misses into labelled images. A box around the whole sheet (1.3 to 1.8 times as
tall) is dropped. Observations without a confident box are left out, never used as images without a target.
Writes runs/detector/data/real_train and real_val (images copied, YOLO labels).
"""
import json
import os
import pathlib
import shutil
import statistics
import sys

ROOTS = [pathlib.Path(p) for p in os.environ.get("OBJECTPILOT_RUNS", "runs").split(os.pathsep)]


def flight_dir(name):
    """The folder of a flight under one of the run folders in OBJECTPILOT_RUNS (default: runs)."""
    for root in ROOTS:
        if (root/name/"flight.jsonl").exists():
            return root/name
    raise SystemExit(f"flight {name} not found under {[str(r) for r in ROOTS]}")
DATA = pathlib.Path("runs/detector/data")
CUP = 41
# flight folder, pass file name, split: every one has a single cup print on the wall
FLIGHTS = [
    ("approach-2026-11-13"+"/"+"01-straight-1.5maaa", "approach-2026-11-13__01-straight-1.5maaa", "train"),
    ("approach-2026-11-13"+"/"+"02-oblique-30deg-1.8m", "approach-2026-11-13__02-oblique-30deg-1.8m", "train"),
    ("step-ground-check-2", "step-ground-check-2", "train"),
    ("track-02", "track-02", "train"), ("track-04", "track-04", "train"), ("track-05", "track-05", "train"),
    ("track-06", "track-06", "val"), ("track-14", "track-14", "val"),
]
passes = sys.argv[1].split(",")


def target_group(boxes):
    """The boxes of the object itself among (conf, cx, cy, w, h): the sheet's box is taller."""
    strong = [b for b in boxes if b[0] >= .3]
    if not strong:
        return []
    heights = sorted(b[4] for b in strong)
    ref = heights[int(.3*(len(heights)-1))]
    return [b for b in strong if .8*ref <= b[4] <= 1.22*ref]


def median_box(group):
    return tuple(statistics.median(b[k] for b in group) for k in (1, 2, 3, 4))


counts = {}
for folder, key, split in FLIGHTS:
    folder = flight_dir(str(folder))
    rows = [json.loads(line) for line in open(folder/"flight.jsonl", encoding="utf-8")]
    found = {}
    for tag in passes:
        path = pathlib.Path("runs/detector/passes")/tag/f"{key}.json"
        if path.exists():
            for name, boxes in json.loads(path.read_text()).items():
                found.setdefault(name, []).extend((b[1], *b[2:6]) for b in boxes if b[0] == CUP)
    out_images, out_labels = DATA/f"real_{split}"/"images", DATA/f"real_{split}"/"labels"
    out_images.mkdir(parents=True, exist_ok=True)
    out_labels.mkdir(parents=True, exist_ok=True)
    kept = filled = 0

    def write(name, box):
        global_name = f"{key}__{name}"
        shutil.copyfile(folder/"frames"/name, out_images/global_name)
        cx, cy, w, h = box
        x0, y0, x1, y1 = max(0., cx-w/2), max(0., cy-h/2), min(1., cx+w/2), min(1., cy+h/2)
        (out_labels/(pathlib.Path(global_name).stem+".txt")).write_text(
            f"{CUP} {(x0+x1)/2:.5f} {(y0+y1)/2:.5f} {x1-x0:.5f} {y1-y0:.5f}\n")

    for r in rows:
        if r.get("event") == "observe" and r.get("images"):
            names = r["images"]
            per = []
            for name, logged in zip(names, r.get("frames") or [[]]*len(names)):
                boxes = [(b[5], b[1], b[2], b[3], b[4]) for b in logged if b[0] == "cup"]+found.get(name, [])
                per.append(boxes)
            group = target_group([b for boxes in per for b in boxes])
            confident = [b for b in group if b[0] >= .5]
            if len(confident) < 2 and not any(b[0] >= .7 for b in group):
                continue
            mid = median_box(group)
            if max(abs(b[1]-mid[0])+abs(b[2]-mid[1]) for b in group) > .06:
                continue                                # the view moved during the observation
            for name, boxes in zip(names, per):
                if not (folder/"frames"/name).exists():
                    continue
                own = [b for b in boxes if b in group]
                write(name, max(own)[1:] if own else mid)
                kept += 1
                filled += not own
        elif r.get("event") == "track" and r.get("image") and r.get("box"):
            if (folder/"frames"/r["image"]).exists():
                write(r["image"], tuple(r["box"][:4]))
                kept += 1
    counts[key] = (split, kept, filled)
    print(f"{key:45s} {split:5s} labelled {kept:4d}, of them filled in from neighbours {filled}")
print({s: sum(v[1] for v in counts.values() if v[0] == s) for s in ("train", "val")})
