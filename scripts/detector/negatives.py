"""Real frames without any print, as images without labels: runs/detector/data/real_neg_train and real_neg_val."""
import pathlib, shutil
for split in ("train", "val"):
    out = pathlib.Path("runs/detector/data")/f"real_neg_{split}"
    (out/"images").mkdir(parents=True, exist_ok=True)
    (out/"labels").mkdir(parents=True, exist_ok=True)
    n = 0
    for line in open(f"runs/detector/bg_{split}.txt", encoding="utf-8"):
        p = pathlib.Path(line.strip())
        if not line.strip():
            continue
        name = f"neg_{p.parent.parent.name[:24].replace(' ', '_')}__{p.name}"
        shutil.copyfile(p, out/"images"/name)
        (out/"labels"/(pathlib.Path(name).stem+".txt")).write_text("")
        n += 1
    print(split, n)
