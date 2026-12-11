# Detector fine-tuned on the A4 prints

Status, December 10, 2026: `models/yolo11s_prints.pt` is YOLO11s fine-tuned on the twelve A4 prints (four backpacks, four bottles, four cups). On frames it was not trained on it finds 94% of the backpack prints, 94% of the bottle prints and 98% of the cup prints in one pass at 640; the two stock models the flights have used together find 14%, 70% and 93%. It flew in the four demonstration flights of December 10 ([TRACKING.md](TRACKING.md), "Two targets, then tracking"); the numbers on this page are from saved frames. `models/` is not in git; the scripts are in [scripts/detector](../scripts/detector/README.md).

## Why

The flights use two stock COCO models: YOLO11s at 640 on every frame, and YOLO11m at 960 as well while the target is unseen or small.

- A print of a backpack is called `handbag` or `suitcase` by both, at low confidence, and often nothing. The tour of two targets flew with `--class-name handbag` for that reason.
- A cup print under 0.12 of the frame height is found by YOLO11s in 1 frame of 10; that is what the second model is for.
- On December 9 the yellow cup print was half out of the left edge of the one frame that showed it, and neither model boxed it.

## How to use it

```bash
python -m objectpilot.track_flight fly --free-height --class-name cup --weights models/yolo11s_prints.pt --single-pass --track-seconds 30 --out runs/track-15
```

- `--single-pass` (new, in `step_approach fly`): one look at every frame with `--weights`, no crops and no second model. Leave `--far-weights` out.
- The backpack print is now `--class-name backpack`, not `handbag`. With `--listen`, add `--vocabulary configs/voice_targets_prints.json`: the same spoken words, with the backpack words on the class `backpack`.
- The class list is still the 80 COCO names, so nothing else in the command changes.

## One model instead of two

Share of labelled targets found at confidence 0.25 (the flights' threshold), by the height of the target's box as a share of the frame height. 900 images, 1433 targets: 300 synthetic validation images, 306 real frames of two flights kept out of training (five prints on a wall from 2.5 m; a backpack and a cup print from 1 m), and 300 images with real prints cut from those two flights and pasted into frames kept out of training.

| Target, box height | Stock YOLO11s at 640 or YOLO11m at 960 | Fine-tuned, one pass at 640 | Fine-tuned, one pass at 960 |
|---|---|---|---|
| backpack, under 0.08 | 0% | 83% | 91% |
| backpack, 0.08 to 0.12 | 4% | 93% | 77% |
| backpack, 0.12 to 0.20 | 6% | 100% | 96% |
| backpack, over 0.20 | 22% | 94% | 92% |
| backpack, all (563) | 14% | 94% | 90% |
| bottle, under 0.08 | 4% | 78% | 78% |
| bottle, 0.08 to 0.12 | 46% | 97% | 97% |
| bottle, 0.12 to 0.20 | 85% | 93% | 93% |
| bottle, over 0.20 | 93% | 100% | 100% |
| bottle, all (196) | 70% | 94% | 94% |
| cup, under 0.08 | 40% | 83% | 80% |
| cup, 0.08 to 0.12 | 81% | 94% | 94% |
| cup, 0.12 to 0.20 | 98% | 100% | 100% |
| cup, over 0.20 | 97% | 100% | 100% |
| cup, all (674) | 93% | 98% | 98% |

A print 0.08 of the frame high is about 3 m away for a cup and 3.7 m for a backpack. The fine-tuned model gains nothing from the larger input, so the second pass has no use.

Boxes of the three classes that match no label, per image: 0.07 for all four runs on these 900 images. On 96 real frames that show no print: 0.20 (YOLO11s) and 0.19 (YOLO11m) against 0.06 (fine-tuned at 640) and 0.13 (fine-tuned at 960). The stock models box the real bags and the bottle in those rooms; the fine-tuned one mostly does not.

Seconds per frame on the flight laptop's processor, which is what the flights use: YOLO11s at 640 0.034 s, at 960 0.067 s, YOLO11m at 960 0.185 s. A frame looked at by both stock models costs 0.22 s, by the fine-tuned one alone 0.034 s. In the flights of December 9 an observation with both models took 3.0 s in the median and one with YOLO11s alone 1.0 s; `track-06` had 8 of the first kind and `track-14` 13. The tracking loop already used one model only and does not change.

Looked at by eye, the fine-tuned model at 640 on the first frame of every observation of six flights (59 frames): every print in the two held-out flights boxed at 0.9 or more; in the two classroom searches of December 9 that found nothing (`runs/track-10`, `runs/track-12`) one box, the cut yellow cup print of `runs/track-10` at 0.89, and none on the boards, chairs, bags or people.

## What it was trained on

| Set | Images | What |
|---|---|---|
| Synthetic | 2400 | The twelve pages pasted into real TT frames without prints: perspective up to 45°, the paper lit like the wall around it, less colour, blur, noise, video compression, tape, shadow, folds. 1 to 3 prints an image, the object 0.06 to 0.6 of the frame height. Sheets without an object in 3 images of 10, unlabelled. |
| Real, one cup print | 1322 | Six flights with a single cup print (yellow, blue). The box is the flight log's and that of a YOLO11m pass; a frame where the print was missed gets the box of its neighbours in the same hover. |
| Real prints, pasted | 1800 | 583 prints (190 backpack, 18 bottle, 375 cup) cut with their sheet from the frames of 15 flights that show several prints, and pasted into frames without prints. |
| Real, no print | 222 | Frames of the two rooms in which every view was checked by eye. No labels. |

Two rounds, from `models/yolo11s.pt`, all layers, AdamW, 640, on an RTX 4060 laptop card (the repository's environment has the CPU build of PyTorch; see the scripts' README). Round 1: the first two sets, stopped after 4 of 20 epochs: validation was at its ceiling, and in real frames it boxed a wooden wall panel as a cup at 0.5 to 0.6, which more of the same data would not have removed. Round 2: from there, 7 epochs on all four sets; the panel is not boxed any more.

The frames with several prints are not trained on as they are, because their labels are not complete: a print that no detector pass found has no label and would be learned as "no target here". Cutting the labelled ones out and pasting them keeps the real look and makes the labels complete.

## What is not known

- Every number here is from saved frames. The flights of December 10 (`runs/demo-01` to `runs/demo-04`) used the model; their detections have not been counted against labels.
- The labels of the real frames with several prints come from detector passes (stock and fine-tuned) and a test that the box sits on a white sheet. A print that no pass found is in no count. Sample sheets show such prints, so the true shares are lower than the table's. The same holds for both columns.
- Real frames exist of some of the prints only: among the backpacks the yellow, green and navy ones, among the cups the yellow, red and blue ones, and two bottles. The white cup, the clear glass bottle and the rest were only ever seen pasted from the PDF. A white object on white paper is close to invisible in this camera.
- Real bottle prints are few: 18 cut-outs, 196 targets in the table.
- The classroom of December 9 has real frames of the yellow cup print only.
- The model is now a detector of these prints. It boxes real bags and bottles less than the stock model does, and the other 77 COCO classes were not looked at; assume they are worse.
- `size_k` (box height times range, 0.246 for the cup print) is used beyond the forward ToF's range. A backpack print's object is taller on the page (0.71 to 0.75 of it against 0.47 to 0.66 for the cups), so its range reads about 20% short there. Tracking sets its own value at the arrival.
