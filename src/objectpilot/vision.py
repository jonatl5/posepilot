"""YOLO adapter and conservative same-class association; no person/pose path."""
import math
from dataclasses import replace
from .core import Detection

def iou(a,b):
    def corners(d): return (d.cx-d.width/2,d.cy-d.height/2,d.cx+d.width/2,d.cy+d.height/2)
    ax,ay,ar,ab = corners(a); bx,by,br,bb = corners(b)
    intersection = max(0,min(ar,br)-max(ax,bx))*max(0,min(ab,bb)-max(ay,by))
    return intersection/max(1e-9,a.width*a.height+b.width*b.height-intersection)

class TargetLock:
    def __init__(self, confirm_frames=3):
        self.last = None
        self.count = 0
        self.confirm_frames = confirm_frames
        self.last_frame = None

    def select(self, candidates, frame_id):
        if frame_id == self.last_frame: return None
        self.last_frame = frame_id
        if not candidates:
            self.last = None; self.count = 0
            return None
        if self.last is None:
            chosen = max(candidates,key=lambda d:(d.confidence,-abs(d.cx-.5)))
            self.count = 1
        else:
            chosen = max(candidates,key=lambda d:iou(d,self.last))
            close = (iou(chosen,self.last)>.2 and chosen.label==self.last.label
                     and math.hypot(chosen.cx-self.last.cx,chosen.cy-self.last.cy)<.2)
            self.count = self.count+1 if close else 1
        self.last = chosen
        return chosen if self.count >= self.confirm_frames else None

class YOLODetector:
    def __init__(self, weights="yolo11n.pt", label="bottle", confidence=.45, imgsz=640):
        from ultralytics import YOLO
        self.model = YOLO(weights)
        self.label, self.confidence, self.imgsz = label, confidence, imgsz
        self.also = ()              # further labels to report (a flight to several targets)
        if label not in self.model.names.values():
            raise ValueError(f"Unknown class {label}; choose from {self.model.names}")

    def detect(self, frame, timestamp, frame_id, imgsz=None):
        result = self.model.predict(frame,imgsz=imgsz or self.imgsz,conf=self.confidence,device="cpu",verbose=False)[0]
        detections = []
        for box in result.boxes:
            label = result.names[int(box.cls.item())]
            if label == self.label or label in self.also:
                cx,cy,w,h = box.xywhn[0].cpu().tolist()
                detections.append(Detection(cx,cy,w,h,float(box.conf.item()),timestamp,frame_id,label))
        return detections


class MarkerDetector:
    """Training-free bench targets using the same normalized Detection contract.

    Markers exercise the pipeline; the demonstration target remains a wall print
    detected by YOLO. They do not introduce a second controller or policy schema.
    """
    def __init__(self, kind="aruco", marker_id=0):
        import cv2
        if kind not in ("aruco", "red") or not 0 <= marker_id < 50:
            raise ValueError("Use red/aruco and a DICT_4X4_50 marker ID")
        self.kind, self.marker_id = kind, marker_id
        if kind == "aruco":
            self.aruco = cv2.aruco.ArucoDetector(
                cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))

    def detect(self, frame, timestamp, frame_id):
        import cv2
        import numpy as np
        h, w = frame.shape[:2]
        boxes = []
        if self.kind == "aruco":
            corners, ids, _ = self.aruco.detectMarkers(frame)
            if ids is not None:
                for corner, ident in zip(corners, ids.ravel()):
                    if int(ident) == self.marker_id:
                        points = corner.reshape(-1, 2)
                        lo, hi = points.min(axis=0), points.max(axis=0)
                        boxes.append((*lo, *(hi-lo), f"aruco:{self.marker_id}"))
        else:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, (0, 100, 70), (10, 255, 255))
            mask |= cv2.inRange(hsv, (170, 100, 70), (179, 255, 255))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                if cv2.contourArea(contour) >= .001*w*h:
                    boxes.append((*cv2.boundingRect(contour), "red_marker"))
        return [Detection(float((x+bw/2)/w), float((y+bh/2)/h), float(bw/w), float(bh/h),
                          1., timestamp, frame_id, label)
                for x, y, bw, bh, label in boxes if bw > 0 and bh > 0]


def tile_boxes(width, height, frac=2/3):
    """Four overlapping crops (x0, y0, x1, y1), each `frac` of the frame on a side."""
    cw, ch = int(round(width*frac)), int(round(height*frac))
    return [(x0, y0, x0+cw, y0+ch) for y0 in (0, height-ch) for x0 in (0, width-cw)]


def detect_tiled(detector, frame, timestamp, frame_id, frac=2/3):
    """Detections on the full frame and on four overlapping crops, in full-frame coordinates.

    A print far away is about 50 px wide in the 960x720 TT stream, and YOLO11s scores it
    erratically there: on the November 15 2.5 m search frames the cup scored 0.04-0.07 at
    imgsz 960 and was detected in 0 of 6 frames, against 5 of 6 (median 0.37) on 2/3 crops at
    640. Any object under a third of the frame lies whole inside one crop.
    """
    h, w = frame.shape[:2]
    out = list(detector.detect(frame, timestamp, frame_id))
    for crop in tile_boxes(w, h, frac):
        out += detect_crop(detector, frame, crop, timestamp, frame_id)
    return out


def detect_crop(detector, frame, crop, timestamp, frame_id, imgsz=None):
    """Detections inside one crop (x0, y0, x1, y1) of the frame, in full-frame coordinates."""
    h, w = frame.shape[:2]
    x0, y0, x1, y1 = crop
    cw, ch = x1-x0, y1-y0
    found = detector.detect(frame[y0:y1, x0:x1], timestamp, frame_id, imgsz) if imgsz else \
        detector.detect(frame[y0:y1, x0:x1], timestamp, frame_id)
    return [replace(d, cx=(x0+d.cx*cw)/w, cy=(y0+d.cy*ch)/h, width=d.width*cw/w, height=d.height*ch/h) for d in found]


def focus_crop(detection, width, height, frac=2/3):
    """The crop of `frac` of the frame centered on a detection, moved inside the frame."""
    cw, ch = int(round(width*frac)), int(round(height*frac))
    x0 = int(min(max(detection.cx*width-cw/2, 0), width-cw))
    y0 = int(min(max(detection.cy*height-ch/2, 0), height-ch))
    return x0, y0, x0+cw, y0+ch


def steady(frames, label, confidence=.45, shift=.03, growth=1.15):
    """True if every frame holds the label at `confidence` or more, at one place and one size.

    frames: per frame, (label, cx, cy, w, h, confidence) tuples as the flight layer logs them.
    """
    best = [max((d for d in f if d[0] == label), key=lambda d: d[5], default=None) for f in frames]
    if not best or any(d is None or d[5] < confidence for d in best):
        return False
    first = best[0]
    return all(abs(d[1]-first[1]) <= shift and abs(d[2]-first[2]) <= shift
               and 1/growth <= d[4]/first[4] <= growth for d in best)
