"""Real prints, cut out of flight frames and pasted into frames without prints.

    python patches.py OUT_DIR COUNT SEED BACKGROUND_LIST.txt SOURCE_DIR[,SOURCE_DIR...]

A flight frame with several prints on the wall cannot be trained on as it is unless every print in
it is labelled: one that is not becomes an example of "no target here". The labelled ones can still
be used: each is cut out with the sheet around it and pasted, at about the size the camera saw it,
into a real frame that shows no print. The result has the real look of a print in this camera and
labels that are complete. Boxes whose shape does not fit their class are not cut out (a wide box
on a wall panel labelled cup).
"""
import pathlib
import sys

import cv2
import numpy as np

W, H = 960, 720
SHAPE = {24: (.5, 1.1), 39: (.15, .5), 41: (.7, 1.5)}          # width / height of the box, by class


def cutouts(sources, every=2):
    out = []
    for src in sources:
        for path in sorted((src/"images").glob("*.jpg"))[::every]:
            label = src/"labels"/(path.stem+".txt")
            rows = [[float(v) for v in line.split()] for line in label.read_text().splitlines()] if label.exists() else []
            if not rows:
                continue
            image = cv2.imread(str(path))
            hgt, wid = image.shape[:2]
            for cls, cx, cy, w, h in rows:
                cls = int(cls)
                bw, bh = w*wid, h*hgt
                low, high = SHAPE[cls]
                if not low <= bw/max(bh, 1) <= high or bh < 30 or bh > .7*hgt:
                    continue
                if cx-w/2 < .01 or cx+w/2 > .99 or cy-h/2 < .01 or cy+h/2 > .99:
                    continue                                    # cut by the frame: not a whole print
                mx, my = .28*bw, .22*bh                          # the sheet's margin around the picture
                x0, y0, x1, y1 = (int(round(v)) for v in (cx*wid-bw/2-mx, cy*hgt-bh/2-my, cx*wid+bw/2+mx, cy*hgt+bh/2+my))
                x0, y0, x1, y1 = max(0, x0), max(0, y0), min(wid, x1), min(hgt, y1)
                if any(o is not r and x0 < o[1]*wid < x1 and y0 < o[2]*hgt < y1 for o in rows for r in [[cls, cx, cy, w, h]] if o != r):
                    continue                                    # another print inside the cut-out
                patch = image[y0:y1, x0:x1].copy()
                box = (cx*wid-bw/2-x0, cy*hgt-bh/2-y0, cx*wid+bw/2-x0, cy*hgt+bh/2-y0)
                out.append((cls, patch, box))
    return out


def background(rng, paths):
    img = cv2.resize(cv2.imread(str(paths[rng.integers(len(paths))])), (W, H))
    if rng.random() < .5:
        img = img[:, ::-1]
    img = img.astype(np.float32)*rng.uniform(.8, 1.2)+rng.uniform(-10, 10)
    return np.clip(img, 0, 255)


def make(rng, library, paths):
    image = background(rng, paths)
    labels, taken = [], []
    for _ in range(int(rng.choice([0, 1, 1, 2, 2, 3]))):
        cls, patch, box = library[rng.integers(len(library))]
        k = float(rng.uniform(.55, 1.25))
        ph, pw = patch.shape[:2]
        if rng.random() < .5:                                    # mirrored
            patch = patch[:, ::-1]
            box = (pw-box[2], box[1], pw-box[0], box[3])
        size = (max(8, int(pw*k)), max(8, int(ph*k)))
        if size[0] >= W-4 or size[1] >= H-4:
            continue
        small = cv2.resize(patch, size, interpolation=cv2.INTER_AREA if k < 1 else cv2.INTER_LINEAR).astype(np.float32)
        for _ in range(8):
            x, y = int(rng.integers(0, W-size[0])), int(rng.integers(0, H-size[1]))
            area = (x, y, x+size[0], y+size[1])
            if not any(min(area[2], t[2]) > max(area[0], t[0]) and min(area[3], t[3]) > max(area[1], t[1]) for t in taken):
                break
        else:
            continue
        # match the patch's wall to the wall it is pasted on, then feather its edge
        edge = np.concatenate([small[0], small[-1], small[:, 0], small[:, -1]]).mean(0)
        there = image[y:y+size[1], x:x+size[0]].reshape(-1, 3).mean(0)
        gain = np.clip(there/np.maximum(edge, 1.), .6, 1.6)
        small = np.clip(small*(1+(gain-1)*rng.uniform(.5, 1.)), 0, 255)
        alpha = np.ones(size[::-1], np.float32)
        f = max(2, int(.06*min(size)))
        ramp = np.linspace(0, 1, f)
        alpha[:f] *= ramp[:, None]
        alpha[-f:] *= ramp[::-1, None]
        alpha[:, :f] *= ramp[None, :]
        alpha[:, -f:] *= ramp[None, ::-1]
        region = image[y:y+size[1], x:x+size[0]]
        image[y:y+size[1], x:x+size[0]] = region*(1-alpha[..., None])+small*alpha[..., None]
        taken.append(area)
        bx0, by0, bx1, by1 = (x+box[0]*k, y+box[1]*k, x+box[2]*k, y+box[3]*k)
        labels.append((cls, (bx0+bx1)/2/W, (by0+by1)/2/H, (bx1-bx0)/W, (by1-by0)/H))
    img = np.clip(image+rng.normal(0, rng.uniform(.3, 2.), image.shape), 0, 255).astype(np.uint8)
    ok, data = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(rng.integers(55, 92))])
    return cv2.imdecode(data, cv2.IMREAD_COLOR), labels


if __name__ == "__main__":
    out, count, seed = pathlib.Path(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3])
    paths = [pathlib.Path(line.strip()) for line in open(sys.argv[4], encoding="utf-8") if line.strip()]
    library = cutouts([pathlib.Path(s) for s in sys.argv[5].split(",")])
    by_class = {c: sum(1 for item in library if item[0] == c) for c in SHAPE}
    print("cut-outs by class (24 backpack, 39 bottle, 41 cup):", by_class, flush=True)
    (out/"images").mkdir(parents=True, exist_ok=True)
    (out/"labels").mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    for n in range(count):
        image, labels = make(rng, library, paths)
        name = f"patch_{seed}_{n:05d}"
        cv2.imwrite(str(out/"images"/f"{name}.jpg"), image, [cv2.IMWRITE_JPEG_QUALITY, 92])
        (out/"labels"/f"{name}.txt").write_text("".join(f"{c} {x:.5f} {y:.5f} {w:.5f} {h:.5f}\n" for c, x, y, w, h in labels))
    print("wrote", count, "images to", out)
