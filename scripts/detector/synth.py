"""Paste the A4 prints into real TT frames the way the TT camera would see them on a wall.

    python synth.py OUT_DIR COUNT SEED BACKGROUND_LIST.txt

Writes OUT_DIR/images/*.jpg (960x720) and OUT_DIR/labels/*.txt (YOLO: COCO class id, cx, cy, w, h).
The label is the object in the picture, not the sheet. Sheets without an object are pasted too
and get no label.
"""
import json
import math
import pathlib
import sys

import cv2
import numpy as np

W, H, FOCAL = 960, 720, 942.            # 54 degrees across 960 px
A4 = (.210, .297)
CLASS = dict(backpack=24, bottle=39, cup=41)
PRINTS = pathlib.Path("runs/detector/prints")


def load_prints():
    boxes = json.loads((PRINTS/"boxes.json").read_text())
    out = []
    for name, info in sorted(boxes.items()):
        page = cv2.imread(str(PRINTS/f"{name}_page.png"))
        out.append(dict(name=name, cls=CLASS[name.split("_")[0]], page=page, box=info["box"]))
    return out


def blank_sheet(rng, size):
    """A sheet that is not a target: empty, or with lines of text and blocks of colour."""
    w, h = size
    page = np.full((h, w, 3), 255, np.uint8)
    kind = rng.integers(0, 3)
    if kind == 1:
        for y in range(int(h*.12), int(h*.88), int(h*rng.uniform(.03, .06))):
            cv2.line(page, (int(w*.1), y), (int(w*rng.uniform(.5, .9)), y), (60, 60, 60), max(1, int(h*.006)))
    elif kind == 2:
        for _ in range(rng.integers(1, 4)):
            x0, y0 = int(rng.uniform(.1, .6)*w), int(rng.uniform(.1, .6)*h)
            color = tuple(int(v) for v in rng.integers(30, 230, 3))
            cv2.rectangle(page, (x0, y0), (x0+int(rng.uniform(.15, .35)*w), y0+int(rng.uniform(.1, .3)*h)), color, -1)
    return page


def corners_3d(rng, distance, yaw_sd=18., pitch_sd=7., roll_sd=4.):
    """The four page corners (top-left, top-right, bottom-right, bottom-left) in camera metres."""
    yaw, pitch, roll = (math.radians(float(np.clip(rng.normal(0, sd), -2.5*sd, 2.5*sd))) for sd in (yaw_sd, pitch_sd, roll_sd))
    cy, sy, cx, sx, cz, sz = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    r = (np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
         @ np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]))
    w, h = A4
    pts = np.array([[-w/2, -h/2, 0], [w/2, -h/2, 0], [w/2, h/2, 0], [-w/2, h/2, 0]]) @ r.T
    return pts+np.array([0, 0, distance])


def paste(rng, image, page, box, height_px, allow_cut):
    """Paste one sheet so that the object box (page pixels) is about height_px tall. Returns the
    object's box in the image (x0, y0, x1, y1), clipped, or None if too little of it is in view."""
    ph, pw = page.shape[:2]
    object_m = (box[3]-box[1])/ph*A4[1]
    distance = FOCAL*object_m/height_px
    pts = corners_3d(rng, distance)
    uv = np.stack([FOCAL*pts[:, 0]/pts[:, 2], FOCAL*pts[:, 1]/pts[:, 2]], 1)
    # where: the object's centre anywhere in the frame, a part of it outside only if allowed
    src = np.array([[0, 0], [pw, 0], [pw, ph], [0, ph]], np.float32)
    hom = cv2.getPerspectiveTransform(src, uv.astype(np.float32))
    obj = cv2.perspectiveTransform(np.array([[[box[0], box[1]], [box[2], box[1]], [box[2], box[3]], [box[0], box[3]]]], np.float32), hom)[0]
    ox0, oy0, ox1, oy1 = obj[:, 0].min(), obj[:, 1].min(), obj[:, 0].max(), obj[:, 1].max()
    margin = -.25 if allow_cut else .02
    low_x, high_x = -ox0+margin*(ox1-ox0), W-ox1-margin*(ox1-ox0)
    low_y, high_y = -oy0+margin*(oy1-oy0), H-oy1-margin*(oy1-oy0)
    if high_x <= low_x or high_y <= low_y:
        return None
    shift = np.array([rng.uniform(low_x, high_x), rng.uniform(low_y, high_y)])
    uv, obj = uv+shift, obj+shift
    hom = cv2.getPerspectiveTransform(src, uv.astype(np.float32))
    # the paper as this camera shows it next to this wall: dimmer, less colour, the room's tint
    x0, y0, x1, y1 = (int(np.clip(v, 0, lim)) for v, lim in ((uv[:, 0].min(), W-1), (uv[:, 1].min(), H-1), (uv[:, 0].max(), W), (uv[:, 1].max(), H)))
    patch = image[y0:max(y1, y0+1), x0:max(x1, x0+1)].reshape(-1, 3).astype(np.float32)
    wall = patch.mean(0) if len(patch) else np.array([128., 128., 128.])
    level = float(np.clip(wall.mean()*rng.uniform(1.05, 1.8), 120, 250))
    tint = wall/max(wall.mean(), 1.)
    tint = 1+(tint-1)*rng.uniform(.3, .9)
    # scale down first, then colour and warp: the warp alone would alias a 1700 px page into 150 px
    edge = max(np.linalg.norm(uv[0]-uv[3]), np.linalg.norm(uv[1]-uv[2]), 8.)
    k = float(np.clip(1.6*edge/ph, .03, 1.))
    small = cv2.resize(page, (max(4, int(pw*k)), max(4, int(ph*k))), interpolation=cv2.INTER_AREA)
    sh, sw = small.shape[:2]
    sheet = small.astype(np.float32)/255.
    gray = sheet.mean(2, keepdims=True)
    sheet = gray+(sheet-gray)*rng.uniform(.55, 1.05)                      # saturation
    sheet = np.clip(sheet, 0, 1)**rng.uniform(.8, 1.35)                   # gamma
    floor = rng.uniform(.0, .12)                                          # blacks are never black in this video
    sheet = floor+(1-floor)*sheet
    gx, gy = rng.uniform(-.12, .12), rng.uniform(-.12, .12)
    shade = 1+gx*np.linspace(-1, 1, sw)[None, :, None]+gy*np.linspace(-1, 1, sh)[:, None, None]
    sheet = np.clip(sheet*shade*level*tint, 0, 255)
    if rng.random() < .2:                                                 # a fold across the sheet
        y = int(rng.uniform(.3, .7)*sh)
        sheet[max(0, y-1):y+2] *= rng.uniform(.85, .95)
    small = sheet
    hom_small = hom @ np.diag([1/k, 1/k, 1.])
    warped = cv2.warpPerspective(small, hom_small, (W, H), flags=cv2.INTER_LINEAR, borderValue=0)
    alpha = cv2.warpPerspective(np.ones(small.shape[:2], np.float32), hom_small, (W, H), flags=cv2.INTER_LINEAR, borderValue=0)
    if rng.random() < .7:                                                 # the sheet's shadow on the wall
        off = rng.uniform(1, 6, 2)*rng.choice([-1, 1], 2)
        shadow = cv2.warpAffine(alpha, np.float32([[1, 0, off[0]], [0, 1, off[1]]]), (W, H))
        shadow = cv2.GaussianBlur(shadow, (0, 0), rng.uniform(1.5, 5))
        image[:] = np.clip(image*(1-rng.uniform(.1, .35)*shadow[..., None]), 0, 255)
    image[:] = image*(1-alpha[..., None])+warped*alpha[..., None]
    if rng.random() < .35:                                                # tape at the top edge
        for corner in rng.choice([0, 1], rng.integers(1, 3), replace=False):
            c = uv[corner]+rng.normal(0, edge*.02, 2)
            size = (edge*rng.uniform(.06, .12), edge*rng.uniform(.03, .05))
            rect = cv2.boxPoints(((float(c[0]), float(c[1])), size, float(rng.uniform(-40, 40)))).astype(np.int32)
            layer = image.copy()
            cv2.fillPoly(layer, [rect], tuple(float(v) for v in np.clip(wall*rng.uniform(.8, 1.2)+rng.uniform(-10, 25), 0, 255)))
            image[:] = image*.45+layer*.55
    bx0, by0, bx1, by1 = obj[:, 0].min(), obj[:, 1].min(), obj[:, 0].max(), obj[:, 1].max()
    cx0, cy0, cx1, cy1 = np.clip(bx0, 0, W), np.clip(by0, 0, H), np.clip(bx1, 0, W), np.clip(by1, 0, H)
    visible = (cx1-cx0)*(cy1-cy0)/max((bx1-bx0)*(by1-by0), 1e-6)
    return (cx0, cy0, cx1, cy1, alpha) if visible >= .6 else (None, None, None, None, alpha)


def background(rng, paths):
    if rng.random() < .25:                                                # a plain wall, mostly grey
        base = np.clip(rng.uniform(90, 200)+rng.normal(0, 12 if rng.random() < .8 else 45, 3), 40, 235)
        gx, gy = rng.uniform(-25, 25), rng.uniform(-25, 25)
        img = base[None, None, :]+gx*np.linspace(-1, 1, W)[None, :, None]+gy*np.linspace(-1, 1, H)[:, None, None]
        return np.clip(img, 0, 255).astype(np.float32)
    img = cv2.imread(str(paths[rng.integers(len(paths))]))
    img = cv2.resize(img, (W, H))
    if rng.random() < .5:
        img = img[:, ::-1]
    zoom = rng.uniform(1., 1.5)
    if zoom > 1.02:
        w, h = int(W/zoom), int(H/zoom)
        x, y = rng.integers(0, W-w+1), rng.integers(0, H-h+1)
        img = cv2.resize(img[y:y+h, x:x+w], (W, H), interpolation=cv2.INTER_LINEAR)
    img = img.astype(np.float32)*rng.uniform(.7, 1.25)+rng.uniform(-15, 15)
    return np.clip(img*rng.uniform(.93, 1.07, 3), 0, 255)


def camera(rng, image):
    """What the TT video adds: softness, block noise, sometimes motion blur."""
    img = image
    if rng.random() < .8:
        k = rng.uniform(.55, 1.)
        img = cv2.resize(cv2.resize(img, (int(W*k), int(H*k)), interpolation=cv2.INTER_AREA), (W, H), interpolation=cv2.INTER_LINEAR)
    img = cv2.GaussianBlur(img, (0, 0), rng.uniform(.4, 1.5))
    if rng.random() < .15:
        n = int(rng.integers(3, 11))
        kernel = np.zeros((n, n), np.float32)
        if rng.random() < .5:
            kernel[n//2] = 1/n
        else:
            kernel[:, n//2] = 1/n
        img = cv2.filter2D(img, -1, kernel)
    img = img+rng.normal(0, rng.uniform(.5, 4.), img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    ok, data = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(rng.integers(30, 85))])
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def overlap(a, b):
    x0, y0, x1, y1 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    return max(0, x1-x0)*max(0, y1-y0)


def make(rng, prints, paths, forced=None):
    image = background(rng, paths)
    labels, taken = [], []
    count = int(rng.choice([1, 1, 1, 2, 2, 3]))
    order = [forced] if forced is not None else []
    order += [prints[i] for i in rng.permutation(len(prints))[:count-len(order)]]
    if rng.random() < .3:
        order.insert(int(rng.integers(0, len(order)+1)), None)            # a sheet that is not a target
    for item in order:
        for _ in range(6):
            trial = image.copy()
            if item is None:
                page = blank_sheet(rng, (1191, 1684))
                box, cls = [100, 200, 1090, 1480], None
            else:
                page, box, cls = item["page"], item["box"], item["cls"]
            height_px = H*math.exp(rng.uniform(math.log(.06), math.log(.6)))
            got = paste(rng, trial, page, box, height_px, allow_cut=rng.random() < .15)
            if got is None:
                continue
            x0, y0, x1, y1, alpha = got
            ys, xs = np.where(alpha > .5)
            if len(xs) == 0:
                continue
            area = (xs.min(), ys.min(), xs.max(), ys.max())
            if any(overlap(area, t) > 0 for t in taken):
                continue
            if cls is not None and x0 is None:
                continue                                                  # mostly out of view: would be an unlabelled target
            image = trial
            taken.append(area)
            if cls is not None:
                labels.append((cls, (x0+x1)/2/W, (y0+y1)/2/H, (x1-x0)/W, (y1-y0)/H))
            break
    return camera(rng, image), labels


if __name__ == "__main__":
    out, count, seed = pathlib.Path(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3])
    paths = [pathlib.Path(line.strip()) for line in open(sys.argv[4], encoding="utf-8") if line.strip()]
    (out/"images").mkdir(parents=True, exist_ok=True)
    (out/"labels").mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    prints = load_prints()
    if len(sys.argv) > 5:
        prints = [p for p in prints if p["name"].split("_")[0] in sys.argv[5].split(",")]
    for k in range(count):
        image, labels = make(rng, prints, paths, forced=prints[k % len(prints)] if k % 8 else None)
        name = f"synth_{seed}_{k:05d}"
        cv2.imwrite(str(out/"images"/f"{name}.jpg"), image, [cv2.IMWRITE_JPEG_QUALITY, 90])
        (out/"labels"/f"{name}.txt").write_text("".join(f"{c} {x:.5f} {y:.5f} {w:.5f} {h:.5f}\n" for c, x, y, w, h in labels))
    print("wrote", count, "images to", out)
