"""What a detector returns on the first frame of every observation of some flights: a contact sheet.

    python prediction_sheet.py WEIGHTS IMGSZ OUT.jpg COLS FLIGHT_DIR[@STEP] ...
"""
import os, pathlib, sys
root = pathlib.Path(__file__).resolve().parents[2]
os.environ["YOLO_CONFIG_DIR"] = str(root/"runs"/"detector"/"cfg")
from PIL import Image, ImageDraw
from ultralytics import YOLO
NAMES = {24: "backpack", 39: "bottle", 41: "cup"}
COLOR = {24: (255, 0, 0), 39: (0, 200, 255), 41: (255, 0, 255)}
weights, imgsz, out, cols = sys.argv[1], int(sys.argv[2]), sys.argv[3], int(sys.argv[4])
picks = []
for spec in sys.argv[5:]:
    folder, step = (spec.rsplit("@", 1)+["1"])[:2]
    picks += sorted((pathlib.Path(folder)/"frames").glob("obs*_0.jpg"))[::int(step)]
model = YOLO(weights)
tw, th = 320, 240
sheet = Image.new("RGB", (cols*(tw+4), -(-len(picks)//cols)*(th+4)), (60, 60, 60))
boxes_total = 0
for k in range(0, len(picks), 8):
    batch = picks[k:k+8]
    for j, (p, r) in enumerate(zip(batch, model.predict([str(x) for x in batch], imgsz=imgsz, conf=.25, verbose=False))):
        im = Image.open(p).convert("RGB")
        dr = ImageDraw.Draw(im)
        for c, s, xyxy in zip(r.boxes.cls.tolist(), r.boxes.conf.tolist(), r.boxes.xyxy.tolist()):
            if int(c) not in NAMES:
                continue
            boxes_total += 1
            dr.rectangle(xyxy, outline=COLOR[int(c)], width=5)
            dr.text((xyxy[0], max(0, xyxy[1]-34)), f"{NAMES[int(c)]} {s:.2f}", fill=COLOR[int(c)], font_size=32)
        dr.text((6, 6), f"{p.parent.parent.name[:10]} {p.stem[3:7]}", fill=(255, 255, 0), font_size=34)
        n = k+j
        sheet.paste(im.resize((tw, th)), ((n % cols)*(tw+4)+2, (n//cols)*(th+4)+2))
sheet.save(out, quality=80)
print(len(picks), "frames,", boxes_total, "boxes")
