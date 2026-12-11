import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from objectpilot import confusion
from objectpilot.voice import load_vocabulary, save_wav
from objectpilot.voice_eval import NONE, decide, evaluate, find_clips, main, parse_name, record_session, report

VOCABULARY = load_vocabulary()
LABELS = [*VOCABULARY, NONE]
ROOT = Path(__file__).resolve().parents[1]


def make_clips(root, spec):
    """spec: {folder: [file stem, ...]}; each clip is 0.5 s of quiet noise."""
    rng = np.random.default_rng(0)
    for folder, stems in spec.items():
        for stem in stems:
            path = Path(root)/folder/f"{stem}.wav"
            path.parent.mkdir(parents=True, exist_ok=True)
            save_wav(path, rng.normal(0, .01, 8000).astype(np.float32))


def fake_recognizer(answers):
    """recognize(audio) returning the scripted (text, detail) for each clip in order."""
    queue = list(answers)

    def recognize(audio):
        text, detail = queue.pop(0)
        return text, detail
    return recognize


def test_decide_uses_the_flight_rule():
    assert decide("cup", {"en": [["cup", 1., 0, .3]]}, VOCABULARY) == ("cup", "matched")
    assert decide("", {"en": [["[unk]", 1., 0, .3]]}, VOCABULARY) == (NONE, "empty")
    assert decide("hello", {}, VOCABULARY) == (NONE, "no_target_word")
    # Two labels heard: the clearly more confident one wins, as in voice.ask_target.
    detail = {"en": [["cup", .95, 0, .3]], "zh": [["\u74f6\u5b50", .5, 0, .3]]}
    assert decide("cup \u74f6\u5b50", detail, VOCABULARY) == ("cup", "matched_by_confidence")
    tie = {"en": [["cup", .8, 0, .3]], "zh": [["\u74f6\u5b50", .7, 0, .3]]}
    assert decide("cup \u74f6\u5b50", tie, VOCABULARY)[0] == NONE


def test_parse_name():
    assert parse_name(Path("eric_props_03.wav")) == ("eric", "props")
    assert parse_name(Path("eric_01.wav")) == ("eric", "-")


def test_find_clips_skips_unknown_folders(tmp_path, capsys):
    make_clips(tmp_path, {"cup": ["eric_quiet_01"], "cups": ["eric_quiet_01"], "handbag+cup": ["eric_quiet_01"]})
    clips = find_clips(tmp_path, LABELS)
    assert sorted(t for _, t in clips) == ["cup", "handbag+cup"]
    assert "cups" in capsys.readouterr().out


def test_evaluate_and_report_write_the_matrix(tmp_path):
    make_clips(tmp_path/"clips", {
        "cup": ["eric_quiet_01", "eric_props_02"], "bottle": ["jon_quiet_01"], "handbag": ["jon_props_01"],
        "none": ["eric_quiet_hello_01", "jon_props_silence_01"], "handbag+cup": ["eric_quiet_01"]})
    clips = find_clips(tmp_path/"clips", LABELS)
    answers = {  # keyed by clip so the order of find_clips does not matter
        "bottle/jon_quiet_01": ("bottle", {"en": [["bottle", 1., 0, .4]]}),
        "cup/eric_props_02": ("bottle", {"en": [["bottle", .7, 0, .4]]}),          # an error, with propellers
        "cup/eric_quiet_01": ("cup", {"en": [["cup", 1., 0, .3]]}),
        "handbag/jon_props_01": ("", {"en": [["[unk]", 1., 0, .3]]}),               # rejected: no takeoff
        "handbag+cup/eric_quiet_01": ("bag cup", {"en": [["bag", .9, 0, .3], ["cup", .9, .4, .7]]}),
        "none/eric_quiet_hello_01": ("", {"en": [["[unk]", 1., 0, .3]]}),
        "none/jon_props_silence_01": ("cup", {"en": [["cup", .6, 0, .3]]}),         # a false accept
    }
    script = [answers[f"{Path(p).parent.name}/{Path(p).stem}"] for p, _ in clips]
    rows = evaluate(clips, fake_recognizer(script), VOCABULARY, echo=lambda *_: None)
    summary = report(rows, LABELS, tmp_path/"out", echo=lambda *_: None)
    assert summary["counts"]["cup"] == {"cup": 1, "bottle": 1, "handbag": 0, NONE: 0}
    assert summary["counts"]["handbag"][NONE] == 1
    assert summary["counts"][NONE]["cup"] == 1
    assert summary["n"] == 6 and summary["accuracy"] == pytest.approx(3/6, abs=1e-3)
    assert summary["false_accept_rate"] == .5 and summary["target_rejected_rate"] == .25
    assert summary["sequences"] == {"n": 1, "exact_order": 1.}
    assert summary["by_condition"]["props"] == {"n": 3, "accuracy": 0.}
    for name in ("clips.csv", "voice_confusion.csv", "voice_confusion.md", "voice_confusion.png", "voice_confusion.json",
                 "by_condition/voice_confusion_props.png"):
        assert (tmp_path/"out"/name).is_file(), name
    assert json.loads((tmp_path/"out"/"voice_confusion.json").read_text())["n_negative"] == 2


def test_record_session_saves_each_prompt(tmp_path):
    answers = iter(["", "s"]+[""]*20)
    saved = record_session({"cup": ["cup"], "bottle": ["bottle"]}, tmp_path, "eric", "quiet", reps=1, seed=1,
                           input_fn=lambda _: next(answers), echo=lambda *_: None,
                           listen=lambda: (np.zeros(8000, np.float32), {}))
    assert len(saved) == 2       # three prompts, one skipped
    assert all(p.name.startswith("eric_quiet") for p in saved)


def test_run_without_clips_says_so(tmp_path):
    with pytest.raises(SystemExit):
        main(["run", str(tmp_path/"missing")])


def test_confusion_non_square_and_unknown_labels(tmp_path):
    counts = confusion.matrix([("cup", "cup"), ("cup", "missed"), ("background", "cup")],
                              ["cup", "background"], ["cup", "missed"])
    s = confusion.scores(counts, ["cup", "background"])
    assert s["per_class"]["cup"] == {"n": 2, "recall": .5, "precision": .5, "f1": .5}
    confusion.plot(counts, ["cup", "background"], tmp_path/"m.png")
    with pytest.raises(ValueError):
        confusion.matrix([("cup", "mug")], ["cup"])


def load_detector_script():
    spec = importlib.util.spec_from_file_location("detector_confusion", ROOT/"scripts"/"detector"/"confusion.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_detector_classify():
    m = load_detector_script()
    gt = [[41, .5, .5, .2, .3], [24, .2, .5, .1, .2], [39, .8, .5, .1, .2]]
    det = [(41, .9, [.5, .5, .2, .3]),          # cup found
           (26, .6, [.2, .5, .1, .2]),          # backpack print taken for a handbag
           (41, .4, [.1, .1, .05, .05]),        # a cup box on nothing: false box
           (39, .1, [.8, .5, .1, .2])]          # bottle under the threshold: missed
    pairs, false = m.classify(gt, det, .25)
    assert pairs == [("cup", "cup"), ("backpack", "other COCO"), ("bottle", "missed")]
    assert false == ["cup"]
