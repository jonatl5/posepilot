"""Confusion matrices for the report: counting, per-class scores, CSV and a PNG figure.

Shared by the voice evaluation (objectpilot.voice_eval) and the detector evaluation
(scripts/detector/confusion.py). Rows are the true class, columns the predicted class.
"""
import csv
import json
from pathlib import Path

# Sequential blue ramp, light to dark (lightest = near zero, allowed to recede to the page).
RAMP = ("#ffffff", "#cce3fd", "#9dc8f7", "#6aabf1", "#338ced", "#2370cd", "#1757ac", "#0e3d7e")
INK, INK_ON_DARK, MUTED = "#1f1f1f", "#ffffff", "#6b6b6b"


def matrix(pairs, labels, columns=None):
    """Counts[true][pred] over (true, pred) pairs. Rows are `labels`, columns `columns` (default
    the same, a square matrix). Unknown labels raise, so a typo in a folder name cannot
    silently vanish from the table."""
    counts = {t: {p: 0 for p in (columns or labels)} for t in labels}
    for true, pred in pairs:
        if true not in counts or pred not in counts[true]:
            raise ValueError(f"Unknown label in pair ({true!r}, {pred!r}); rows {labels}, columns {columns or labels}")
        counts[true][pred] += 1
    return counts


def scores(counts, labels, negative=None):
    """Per-class recall, precision and F1, overall accuracy and, when a negative class
    (nothing said / no object) is given, the false-accept rate: how often a negative was
    taken for a target."""
    total = sum(sum(row.values()) for row in counts.values())
    correct = sum(counts[k].get(k, 0) for k in labels)
    per_class = {}
    for k in labels:
        row = sum(counts[k].values())
        col = sum(counts[t].get(k, 0) for t in labels)
        recall = counts[k].get(k, 0)/row if row else None
        precision = counts[k].get(k, 0)/col if col else None
        f1 = (2*recall*precision/(recall+precision)) if recall and precision else (0. if row and col else None)
        per_class[k] = dict(n=row, recall=_r(recall), precision=_r(precision), f1=_r(f1))
    out = dict(n=total, accuracy=_r(correct/total if total else None), per_class=per_class)
    if negative is not None:
        neg = sum(counts[negative].values())
        out["false_accept_rate"] = _r((neg-counts[negative][negative])/neg if neg else None)
        out["n_negative"] = neg
        targets = [k for k in labels if k != negative]
        pos = sum(sum(counts[k].values()) for k in targets)
        out["target_accuracy"] = _r(sum(counts[k][k] for k in targets)/pos if pos else None)
        out["target_rejected_rate"] = _r(sum(counts[k][negative] for k in targets)/pos if pos else None)
    return out


def _r(v):
    return None if v is None else round(v, 3)


def _columns(counts):
    return list(next(iter(counts.values())))


def write_csv(counts, labels, path):
    columns = _columns(counts)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["true \\ predicted", *columns, "total"])
        for t in labels:
            w.writerow([t, *(counts[t][p] for p in columns), sum(counts[t].values())])


def to_markdown(counts, labels, display=None):
    """A Markdown table with counts and row percentages, for pasting into notes."""
    name, columns = display or {}, _columns(counts)
    lines = ["| true \\ predicted | " + " | ".join(name.get(p, p) for p in columns) + " | n |",
             "|---|" + "---|"*(len(columns)+1)]
    for t in labels:
        n = sum(counts[t].values())
        cells = [f"{counts[t][p]} ({100*counts[t][p]/n:.0f}%)" if n else "0" for p in columns]
        lines.append(f"| **{name.get(t, t)}** | " + " | ".join(cells) + f" | {n} |")
    return "\n".join(lines)


def plot(counts, labels, path, title=None, display=None, xlabel="Predicted", ylabel="True"):
    """Heatmap coloured by row share (recall), each cell labelled with count and share.
    Grey italic dash for empty rows. Saved as PNG (and PDF if the path ends in .pdf)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.patches import Rectangle

    name, columns = display or {}, _columns(counts)
    cmap = LinearSegmentedColormap.from_list("seq", RAMP)
    n, m = len(labels), len(columns)
    fig, ax = plt.subplots(figsize=(1.6+0.85*m, 1.0+0.85*n), dpi=200)
    plt.rcParams["font.family"] = "DejaVu Sans"
    for i, t in enumerate(labels):
        row = sum(counts[t].values())
        for j, p in enumerate(columns):
            share = counts[t][p]/row if row else 0.
            # 2 px-ish surface gap between cells: inset each rectangle.
            ax.add_patch(Rectangle((j+.02, i+.02), .96, .96, facecolor=cmap(share) if row else "#f4f4f4",
                                   edgecolor="none"))
            if row:
                ink = INK_ON_DARK if share >= .55 else INK
                ax.text(j+.5, i+.44, f"{counts[t][p]}", ha="center", va="center", fontsize=11,
                        color=ink, fontweight="bold" if t == p else "normal")
                ax.text(j+.5, i+.70, f"{100*share:.0f}%", ha="center", va="center", fontsize=8, color=ink)
            else:
                ax.text(j+.5, i+.5, "-", ha="center", va="center", fontsize=10, color=MUTED, style="italic")
    ax.set_xlim(0, m)
    ax.set_ylim(n, 0)
    ax.set_xticks([k+.5 for k in range(m)], [name.get(p, p) for p in columns], fontsize=9)
    ax.set_yticks([k+.5 for k in range(n)],
                  [f"{name.get(t, t)}  (n={sum(counts[t].values())})" for t in labels], fontsize=9)
    ax.xaxis.tick_top()
    ax.xaxis.set_label_position("top")
    ax.set_xlabel(xlabel, fontsize=9, color=MUTED, labelpad=10)
    ax.set_ylabel(ylabel, fontsize=9, color=MUTED)
    ax.tick_params(length=0, colors=INK)
    for s in ax.spines.values():
        s.set_visible(False)
    if title:
        fig.suptitle(title, fontsize=10, color=INK, y=0.02, va="bottom")
    fig.tight_layout(rect=(0, 0.05 if title else 0, 1, 1))
    fig.savefig(path)
    plt.close(fig)
    return Path(path)


def save_all(counts, labels, out_dir, stem, title=None, display=None, negative=None, extra=None):
    """CSV, Markdown, PNG and a JSON summary under out_dir; returns the summary."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    write_csv(counts, labels, out/f"{stem}.csv")
    (out/f"{stem}.md").write_text(to_markdown(counts, labels, display)+"\n", encoding="utf-8")
    plot(counts, labels, out/f"{stem}.png", title, display)
    summary = dict(labels=labels, counts=counts, **scores(counts, labels, negative), **(extra or {}))
    (out/f"{stem}.json").write_text(json.dumps(summary, indent=1, ensure_ascii=False), encoding="utf-8")
    return summary
