# Fine-tuning the detector on the A4 prints

These scripts made `models/yolo11s_prints.pt` on December 10, 2026. What it was trained on, what was measured and what is not known is in [research/DETECTOR.md](../../research/DETECTOR.md). Everything they write goes under `runs/detector/`, which git ignores.

They are the scripts as they were run, with the folders of this machine replaced by arguments and by `OBJECTPILOT_RUNS` (the run folders that hold the flight logs, separated by `;` on Windows; default `runs`). After that change they were compiled but not run again from here.

| Step | Script | What it does |
|---|---|---|
| 1 | `extract_prints.py PDF_FOLDER` | Takes the picture out of each print PDF, renders the A4 page and finds the object's box on it. |
| 2 | `synth.py OUT COUNT SEED BACKGROUNDS.txt` | Pastes the pages into real TT frames without prints: perspective, the room's light, blur, video compression. The label is the object, not the sheet. Sheets without an object get no label. |
| 3 | `detector_pass.py WEIGHTS IMGSZ TAG SECONDS FLIGHT...` | Runs a detector over the saved frames of flights; one JSON per flight. |
| 4 | `real_labels.py PASSES` | Labels for flights with one print in view, from the log and the passes. A frame where the detector missed the print gets the box of its neighbours in the same hover. |
| 5 | `real_labels_multi.py PASSES` | The same for flights with several prints, grouped by overlap. A box counts only if it sits on a white sheet. These labels are not complete: a print that no pass found has none. |
| 6 | `patches.py OUT COUNT SEED BACKGROUNDS.txt SOURCES` | Cuts the labelled prints of step 5 out with their sheet and pastes them into frames without prints. Real print pixels, complete labels. |
| 7 | `negatives.py` | Real frames without prints, as images with empty labels. |
| 8 | `train.py NAME EPOCHS DATA.yaml [WEIGHTS] [FREEZE] [LR0]` | Fine-tunes with Ultralytics. The class list stays the 80 COCO names, so `--class-name cup` works as before. |
| 9 | `evaluate.py WEIGHTS IMGSZ DATA OUT.json` | Share of labelled targets found at confidence 0.25, by class and size; boxes that match no label. |
| 10 | `compare_one_pass.py WEIGHTS DATA[,DATA] OUT.json` | The fine-tuned model in one pass against the two stock models together, by target size. |
| 11 | `prediction_sheet.py WEIGHTS IMGSZ OUT.jpg COLS FLIGHT...` | A contact sheet of what a detector returns on flight frames, for looking at. |

`BACKGROUNDS.txt` is a list of frame files that show no print. It was made by hand: every view of the flights used was looked at on a contact sheet.

Training needs a PyTorch build for the graphics card. The repository's environment has the CPU build, where one epoch takes about 12 minutes. On December 10 a second environment, `runs/detector/venv-gpu`, held `torch 2.14.1+cu126` and `torchvision 0.29.1+cu126` and reused every other package of the main one through a `.pth` file.
