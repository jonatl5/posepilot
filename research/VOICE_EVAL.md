# Voice command evaluation

`objectpilot.voice_eval` scores recorded clips with the same recognizer and decision rule as a
flight (Vosk grammar mode, `match_target`, `resolve_by_confidence`) and writes a confusion
matrix. It needs the laptop and its microphone, not the aircraft.

## Recording session (about 5 minutes per person and condition)

```
python -m objectpilot.voice_eval record --speaker eric --condition quiet --reps 10
```

The script prompts 10 clips of each target (cup, bottle, bag) and 10 non-target clips (words
such as "hello", "cap", "battle", Chinese words, silence, a cough or keyboard click), in random
order. Press Enter, say the prompt, and stop talking; the clip ends after 1 s of silence, as in
flight. `s` skips a prompt, `q` stops the session. Saying the target in English or in Chinese is
fine; any word from `python -m objectpilot.voice words` counts for that target.

Suggested matrix, if there is time:

| Condition | What it tests | How |
|---|---|---|
| `quiet` | the recognizer itself | classroom or room, nobody talking |
| `props` | the flight case | aircraft hovering or propellers spinning about 1 m from the laptop |
| `chatter` | a busy room | other people talking nearby |
| `far` | distance to the mic | speaker about 2 m from the laptop |

Each of the four team members recording `quiet` gives 160 clips; adding `props` gives 320.
Two-target utterances ("bag cup") can be added by hand in a folder named `handbag+cup`.

The clips go to `data/voice_clips/<label>/<speaker>_<condition>_<NN>.wav`, which git ignores:
voice recordings stay on the laptop.

## Scoring

```
python -m objectpilot.voice_eval run data/voice_clips --out runs/voice_eval
```

Writes to `runs/voice_eval/`:

- `voice_confusion.png`: the matrix for the report (rows: what was said; columns: what the
  system chose; "no target" means no takeoff)
- `voice_confusion.csv`, `.md`, `.json`: the same counts, per-class recall, precision and F1,
  accuracy, the false-accept rate (a non-target clip that would have chosen a target), the
  rejection rate (a target clip that would not have taken off), and accuracy by speaker and
  by condition
- `by_condition/`: one matrix per condition
- `clips.csv`: every clip with what each language model heard and the recognition time

What the numbers mean for safety: a **rejection** costs a retry (the operator is asked again,
three attempts); a **false accept or a wrong target** sends the aircraft to the wrong print, so
those are the cells to report first.

## Detector confusion matrix

`scripts/detector/confusion.py` does the same for the fine-tuned detector on the held-out
folders of `evaluate.py`: rows are the labelled print class (and false boxes), columns the
class reported at confidence 0.25, another COCO class, or missed.

```
python scripts/detector/confusion.py models/yolo11s_prints.pt 640 HELDOUT_DIR runs/detector/confusion
python scripts/detector/confusion.py yolo11s.pt 640 HELDOUT_DIR runs/detector/confusion   # stock, for comparison
```

`HELDOUT_DIR` is one of the folders behind Figure 7 of the report (the 306 real frames of the
two held-out flights is the most convincing one; the synthetic and pasted sets can be run too).
