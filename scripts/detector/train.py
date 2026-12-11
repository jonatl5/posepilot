"""Fine-tune the flown detector on the prints. Local weights and font. Mixed precision is on without
the library's self-check of it, which would fetch another model.

    python train.py NAME EPOCHS DATA_YAML [WEIGHTS] [FREEZE] [LR0]
"""
import os
import pathlib
import sys

root = pathlib.Path(__file__).resolve().parents[2]
os.environ["YOLO_CONFIG_DIR"] = str(root/"runs"/"detector"/"cfg")


def main():
    import torch
    from ultralytics import YOLO
    from ultralytics.engine import trainer
    trainer.check_amp = lambda model: True
    name, epochs, data = sys.argv[1], int(sys.argv[2]), sys.argv[3]
    weights = sys.argv[4] if len(sys.argv) > 4 else str(root/"models"/"yolo11s.pt")
    freeze = int(sys.argv[5]) if len(sys.argv) > 5 else 0
    lr0 = float(sys.argv[6]) if len(sys.argv) > 6 else .0005
    gpu = torch.cuda.is_available()
    print("device:", torch.cuda.get_device_name(0) if gpu else "cpu", "torch", torch.__version__, flush=True)
    last = root/"runs"/"detector"/"train"/name/"weights"/"last.pt"
    if last.exists():
        YOLO(str(last)).train(resume=True)
        return
    YOLO(weights).train(
        data=data, imgsz=640, epochs=epochs, batch=16, device=0 if gpu else "cpu", workers=6 if gpu else 0,
        freeze=freeze or None, optimizer="AdamW", lr0=lr0, lrf=.05, warmup_epochs=1., weight_decay=.0005, cos_lr=True,
        mosaic=1., close_mosaic=4, scale=.4, translate=.1, degrees=3., fliplr=.5, hsv_h=.01, hsv_s=.5, hsv_v=.35,
        plots=False, amp=gpu, val=True, patience=100, cache=False,
        project=str(root/"runs"/"detector"/"train"), name=name, exist_ok=True, verbose=True)


if __name__ == "__main__":
    main()
