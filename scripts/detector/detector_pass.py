"""Run a detector over the saved frames of real flights; one JSON per flight folder, resumable.

    python detector_pass.py WEIGHTS IMGSZ TAG BUDGET_S FLIGHT_FOLDER...
Writes runs/detector/passes/TAG/<flight>.json: {image name: [[class id, conf, cx, cy, w, h], ...]}
"""
import json, os, pathlib, sys, time
os.environ.setdefault("YOLO_OFFLINE", "1")
from ultralytics import YOLO
weights, imgsz, tag, budget = sys.argv[1], int(sys.argv[2]), sys.argv[3], float(sys.argv[4])
KEEP = {24, 26, 28, 39, 41}          # backpack, handbag, suitcase, bottle, cup
flights = [pathlib.Path(p) for p in sys.argv[5:]]
out = pathlib.Path("runs/detector/passes")/tag
out.mkdir(parents=True, exist_ok=True)
model, began, done = None, time.time(), 0
for d in flights:
    name = "__".join(d.parts[-2:]) if d.parent.name.startswith(("approach-2026", "free-2026")) else d.name
    target = out/f"{name}.json"
    if target.exists():
        continue
    if time.time()-began > budget:
        print("budget reached;", sum(not (out/f).exists() for f in []), "more to do")
        sys.exit(3)
    model = model or YOLO(weights)
    result = {}
    images = sorted((d/"frames").glob("*.jpg"))
    t0 = time.time()
    for k in range(0, len(images), 8):
        batch = images[k:k+8]
        for path, r in zip(batch, model.predict([str(p) for p in batch], imgsz=imgsz, conf=.10, verbose=False)):
            b = r.boxes
            result[path.name] = [[int(c), round(float(s), 3)]+[round(float(v), 4) for v in xywhn]
                                 for c, s, xywhn in zip(b.cls.tolist(), b.conf.tolist(), b.xywhn.tolist()) if int(c) in KEEP]
    target.write_text(json.dumps(result))
    done += len(images)
    print(name, len(images), "images", f"{(time.time()-t0)/max(1, len(images)):.3f} s each, total {time.time()-began:.0f} s", flush=True)
print("all done")
