"""Evaluate spoken target selection on recorded clips: confusion matrix, per-class scores, latency.

The clips are scored with the same recognizer and the same decision rule as a flight
(objectpilot.voice: Vosk grammar mode, match_target, resolve_by_confidence). Nothing here
needs the aircraft.

Folder layout (one folder per true label; "none" = no target should be chosen):

    clips/
      cup/       eric_quiet_01.wav  jonathan_props_03.wav ...
      bottle/    ...
      handbag/   ...           (the vocabulary label for "bag" / "backpack")
      none/      eric_quiet_word-hello_01.wav  harshith_quiet_silence_02.wav ...
      handbag+cup/ ...         (optional: two targets in one utterance, scored for order separately)

File names are <speaker>_<condition>_<anything>.wav; the condition (e.g. quiet, props,
chatter) is optional and is used for the per-condition breakdown.

    python -m objectpilot.voice_eval record --speaker eric --condition quiet --reps 10
    python -m objectpilot.voice_eval run data/voice_clips --out runs/voice_eval
"""
import argparse
import csv
import random
import sys
import time
from collections import defaultdict
from pathlib import Path

from . import confusion
from .voice import (DEFAULT_MODEL_DIR, DEFAULT_VOCABULARY, ROOT, Match, load_vocabulary, load_wav, match_target,
                    resolve_by_confidence, save_wav, spoken_labels)

NONE = "none"
DEFAULT_CLIPS = ROOT/"data"/"voice_clips"
DISPLAY = {"handbag": "bag", NONE: "no target"}
# Prompts for the "none" class: words that should NOT start a flight. A few sound like targets.
NEGATIVE_PROMPTS = ("hello", "stop", "book", "cop", "cap", "battle", "back", "phone", "chair", "go",
                    "\u4f60\u597d",          # ni hao (hello)
                    "\u5929\u6c14",          # tian qi (weather)
                    "(stay silent)", "(cough or click the keyboard)")


def decide(text, detail, vocabulary):
    """The label a flight would take from one recognition, or NONE. Same rule as voice.ask_target."""
    match = match_target(text, vocabulary)
    if match.reason == "ambiguous" and detail:
        label = resolve_by_confidence(detail, vocabulary)
        if label:
            match = Match(label, "matched_by_confidence", match.phrases)
    return (match.label or NONE), match.reason


def parse_name(path):
    """(speaker, condition) from <speaker>_<condition>_<rest>.wav; condition '-' when absent."""
    parts = path.stem.split("_")
    return parts[0] or "?", (parts[1] if len(parts) > 2 else "-")


def find_clips(root, labels):
    """[(path, true label or 'a+b' sequence)] for every WAV under a known label folder."""
    root = Path(root)
    if not root.is_dir():
        raise SystemExit(f"No clip folder {root}. Record clips first (see --help) or pass the folder.")
    clips, skipped = [], []
    for folder in sorted(p for p in root.iterdir() if p.is_dir()):
        parts = folder.name.split("+")
        if all(p in labels for p in parts):
            clips += [(wav, folder.name) for wav in sorted(folder.glob("*.wav"))]
        else:
            skipped.append(folder.name)
    if skipped:
        print(f"skipped folders that are not labels: {', '.join(skipped)} (labels: {', '.join(labels)})")
    return clips


def evaluate(clips, recognize, vocabulary, echo=print):
    """One row per clip; recognize(audio) -> (text, detail) as voice.KeywordRecognizer."""
    rows = []
    for k, (path, true) in enumerate(clips, 1):
        audio = load_wav(path)
        start = time.perf_counter()
        text, detail = recognize(audio)
        seconds = time.perf_counter()-start
        pred, reason = decide(text, detail, vocabulary)
        speaker, condition = parse_name(path)
        heard = " | ".join(f"{lang}: " + (" ".join(f"{w[0]} {w[1]:.2f}" for w in words) or "-")
                           for lang, words in (detail or {}).items())
        row = dict(clip=str(path), true=true, predicted=pred, reason=reason, speaker=speaker, condition=condition,
                   heard=heard, audio_s=round(len(audio)/16000, 2), recognize_s=round(seconds, 3))
        if "+" in true:
            order = spoken_labels(detail or {}, vocabulary)
            row.update(predicted="+".join(order) or NONE, reason="sequence")
        rows.append(row)
        mark = "ok " if row["predicted"] == true else "ERR"
        echo(f"[{k:>3}/{len(clips)}] {mark} {Path(path).parent.name}/{Path(path).name}: {heard or '-'} -> {row['predicted']}")
    return rows


def report(rows, labels, out_dir, echo=print):
    """Write per-clip CSV, the overall matrix (CSV, MD, PNG, JSON) and one matrix per condition."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    with open(out/"clips.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    single = [r for r in rows if "+" not in r["true"]]
    sequences = [r for r in rows if "+" in r["true"]]
    breakdown = {}
    for key in ("speaker", "condition"):
        groups = defaultdict(list)
        for r in single:
            groups[r[key]].append(r["predicted"] == r["true"])
        breakdown[key] = {g: dict(n=len(v), accuracy=round(sum(v)/len(v), 3)) for g, v in sorted(groups.items())}
    latency = sorted(r["recognize_s"] for r in rows)
    extra = dict(by_speaker=breakdown["speaker"], by_condition=breakdown["condition"],
                 recognize_s_median=latency[len(latency)//2] if latency else None,
                 recognize_s_max=latency[-1] if latency else None)
    if sequences:
        extra["sequences"] = dict(n=len(sequences),
                                  exact_order=round(sum(r["predicted"] == r["true"] for r in sequences)/len(sequences), 3))
    summary = None
    if single:
        counts = confusion.matrix([(r["true"], r["predicted"]) for r in single], labels)
        summary = confusion.save_all(counts, labels, out, "voice_confusion", display=DISPLAY, negative=NONE,
                                     title=f"Spoken target, {len(single)} clips", extra=extra)
        echo("\n"+confusion.to_markdown(counts, labels, DISPLAY))
        conditions = sorted({r["condition"] for r in single})
        if len(conditions) > 1:
            for c in conditions:
                part = [(r["true"], r["predicted"]) for r in single if r["condition"] == c]
                confusion.save_all(confusion.matrix(part, labels), labels, out/"by_condition", f"voice_confusion_{c}",
                                   display=DISPLAY, negative=NONE, title=f"Condition: {c}, {len(part)} clips")
        echo(f"\naccuracy {summary['accuracy']}, targets correct {summary['target_accuracy']}, "
             f"targets rejected {summary['target_rejected_rate']} (no takeoff), "
             f"false accepts {summary['false_accept_rate']} of {summary['n_negative']} non-target clips")
    if sequences:
        echo(f"two-target utterances: {extra['sequences']['exact_order']} exact order of {len(sequences)}")
    echo(f"by speaker: {breakdown['speaker']}\nby condition: {breakdown['condition']}")
    echo(f"recognition time: median {extra['recognize_s_median']} s, max {extra['recognize_s_max']} s")
    echo(f"written to {out}")
    return summary


def record_session(vocabulary, out_root, speaker, condition, reps, device=None, seed=None, input_fn=input, echo=print,
                   listen=None):
    """Prompt one speaker through reps clips of every label plus reps non-target clips, in random
    order, and save each as out_root/<label>/<speaker>_<condition>_<NN>.wav."""
    from .voice import record_utterance
    listen = listen or (lambda: record_utterance(device, echo=echo))
    rng = random.Random(seed)
    plan = [(label, None) for label in vocabulary for _ in range(reps)]
    plan += [(NONE, rng.choice(NEGATIVE_PROMPTS)) for _ in range(reps)]
    rng.shuffle(plan)
    saved, counter = [], defaultdict(int)
    for path in Path(out_root).glob(f"*/{speaker}_{condition}_*.wav"):
        counter[path.parent.name] += 1
    for k, (label, prompt) in enumerate(plan, 1):
        say = prompt or f"{rng.choice(vocabulary[label][:3])}  (or any word for {DISPLAY.get(label, label)})"
        while True:
            answer = input_fn(f"[{k}/{len(plan)}] Say: {say}   -- Enter to record, s to skip, q to quit: ").strip().lower()
            if answer == "q":
                return saved
            if answer == "s":
                break
            audio, info = listen()
            if audio is None or not len(audio):
                echo("  nothing recorded, try again")
                continue
            counter[label] += 1
            tag = "" if prompt is None else "_" + "".join(ch for ch in prompt if ch.isascii() and ch.isalnum())
            path = Path(out_root)/label/f"{speaker}_{condition}{tag}_{counter[label]:02d}.wav"
            path.parent.mkdir(parents=True, exist_ok=True)
            save_wav(path, audio)
            saved.append(path)
            echo(f"  saved {path} ({len(audio)/16000:.1f} s)")
            break
    return saved


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    parser = argparse.ArgumentParser(description="Voice command evaluation: record clips, then score them")
    parser.add_argument("--vocabulary", default=str(DEFAULT_VOCABULARY))
    parser.add_argument("--models", default=str(DEFAULT_MODEL_DIR), help="folder with the Vosk models")
    sub = parser.add_subparsers(dest="mode", required=True)
    rec = sub.add_parser("record", help="prompt one speaker through a recording session")
    rec.add_argument("--speaker", required=True, help="a short name without underscores, e.g. eric")
    rec.add_argument("--condition", default="quiet", help="e.g. quiet, props (propellers running), chatter")
    rec.add_argument("--reps", type=int, default=10, help="clips per label (and this many non-target clips)")
    rec.add_argument("--clips", default=str(DEFAULT_CLIPS))
    rec.add_argument("--mic", type=int, default=None)
    rec.add_argument("--seed", type=int, default=None)
    run = sub.add_parser("run", help="score every clip and write the confusion matrix")
    run.add_argument("clips", nargs="?", default=str(DEFAULT_CLIPS))
    run.add_argument("--out", default=str(ROOT/"runs"/"voice_eval"))
    a = parser.parse_args(argv)
    vocabulary = load_vocabulary(a.vocabulary)
    labels = [*vocabulary, NONE]
    if a.mode == "record":
        if "_" in a.speaker or "_" in a.condition:
            parser.error("speaker and condition may not contain underscores")
        saved = record_session(vocabulary, a.clips, a.speaker, a.condition, a.reps, a.mic, a.seed)
        print(f"{len(saved)} clips saved under {a.clips}")
        return 0
    from .voice import KeywordRecognizer
    clips = find_clips(a.clips, labels)
    if not clips:
        print(f"No WAV clips under {a.clips}/<label>/ for labels {labels}")
        return 1
    rows = evaluate(clips, KeywordRecognizer(vocabulary, a.models), vocabulary)
    report(rows, labels, a.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
