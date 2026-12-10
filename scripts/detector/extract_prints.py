"""Take the one image out of each print PDF (ReportLab: ASCII85 + Flate, raw RGB), render the A4 page
around it, and find the object's box on the page (the picture is on white).

    python extract_prints.py PDF_FOLDER

Writes runs/detector/prints/NAME_image.png, NAME_page.png and boxes.json.
"""
import base64, json, pathlib, re, sys, zlib
import numpy as np
from PIL import Image
src = pathlib.Path(sys.argv[1])
out = pathlib.Path("runs/detector/prints")
out.mkdir(parents=True, exist_ok=True)

def stream(data, start):
    a = data.index(b"stream", start)+6
    a += 2 if data[a:a+2] == b"\r\n" else 1
    b = data.index(b"endstream", a)
    raw = data[a:b].strip()
    return zlib.decompress(base64.a85decode(raw[:-2]) if raw.endswith(b"~>") else raw)

for p in sorted(src.rglob("*.pdf")):
    data = p.read_bytes()
    m = re.search(rb"<<(?:(?!endobj).)*?/Subtype\s*/Image(?:(?!endobj).)*?>>\s*stream", data, re.S)
    d = m.group(0)
    w, h = int(re.search(rb"/Width\s+(\d+)", d).group(1)), int(re.search(rb"/Height\s+(\d+)", d).group(1))
    space = re.search(rb"/ColorSpace\s*(/\w+|\[[^\]]*\])", d).group(1).decode()
    pixels = stream(data, m.start())
    channels = len(pixels)//(w*h)
    image = Image.fromarray(np.frombuffer(pixels, np.uint8).reshape(h, w, channels).squeeze(), "RGB" if channels == 3 else "L").convert("RGB")
    # the page content: where the image is drawn (points; A4 is 595.28 x 841.89)
    place = None
    for c in re.finditer(rb"<<(?:(?!endobj).)*?>>\s*stream", data, re.S):
        if b"/Subtype" in c.group(0) and b"/Image" in c.group(0):
            continue
        try:
            text = stream(data, c.start()).decode("latin1")
        except Exception:
            continue
        q = re.search(r"([\d.\-]+) 0 0 ([\d.\-]+) ([\d.\-]+) ([\d.\-]+) cm\s*/\S+ Do", text)
        if q:
            place = tuple(float(v) for v in q.groups())
            others = [l for l in text.split("\n") if l.strip() and "cm" not in l and "Do" not in l][:12]
    pw, ph = 595.2756, 841.8898
    scale = 2.0                                   # 2 px per point: 1191 x 1684
    page = Image.new("RGB", (round(pw*scale), round(ph*scale)), "white")
    iw, ih, x, y = place
    page.paste(image.resize((round(iw*scale), round(ih*scale)), Image.LANCZOS), (round(x*scale), round((ph-y-ih)*scale)))
    name = p.stem
    image.save(out/f"{name}_image.png")
    page.save(out/f"{name}_page.png")
    print(name, (w, h), space, channels, "drawn at", place, "page text ops:", others[:6])

out_boxes = {}
for p in sorted(out.glob("*_page.png")):
    a = np.asarray(Image.open(p).convert("RGB")).astype(int)
    sat = a.max(2)-a.min(2)
    mask = (a.min(2) < 200) | (sat > 40)               # not white: dark or coloured
    rows, cols = mask.mean(1) > .01, mask.mean(0) > .01
    ys, xs = np.where(rows)[0], np.where(cols)[0]
    h, w = mask.shape
    box = [int(xs[0]), int(ys[0]), int(xs[-1])+1, int(ys[-1])+1]
    out_boxes[p.stem[:-5]] = dict(size=[w, h], box=box)
    print(p.stem[:-5], "page", (w, h), "object box", box, "share of page height", round((box[3]-box[1])/h, 3), "width", round((box[2]-box[0])/w, 3))
(out/"boxes.json").write_text(json.dumps(out_boxes, indent=1))
