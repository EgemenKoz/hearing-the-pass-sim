"""Run YOLO11 pose + ByteTrack on every video and store COCO-17 keypoints per track.

Output: results/pose/<video>.npz with arrays
  frame (N,), track (N,), box (N,4 xyxy), kp (N,17,3 x,y,conf), fps
"""
import sys
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

MODEL = "yolo11x-pose.pt"


def run(video, out, model):
    cap = cv2.VideoCapture(str(video))
    fps = cap.get(cv2.CAP_PROP_FPS)
    cap.release()
    rows_f, rows_t, rows_b, rows_k = [], [], [], []
    for i, r in enumerate(model.track(str(video), stream=True, persist=True, verbose=False,
                                      tracker="bytetrack.yaml", conf=0.25, imgsz=1280, classes=[0])):
        if r.boxes is None or r.boxes.id is None:
            continue
        ids = r.boxes.id.cpu().numpy().astype(int)
        boxes = r.boxes.xyxy.cpu().numpy()
        kps = r.keypoints.data.cpu().numpy()
        for j in range(len(ids)):
            rows_f.append(i); rows_t.append(ids[j]); rows_b.append(boxes[j]); rows_k.append(kps[j])
    np.savez_compressed(out, frame=np.array(rows_f), track=np.array(rows_t),
                        box=np.array(rows_b), kp=np.array(rows_k), fps=fps)
    print(video.stem, "frames with detections:", len(set(rows_f)), "tracks:", sorted(set(rows_t)), flush=True)


if __name__ == "__main__":
    vdir, odir = Path(sys.argv[1]), Path(sys.argv[2])
    odir.mkdir(parents=True, exist_ok=True)
    for v in sorted(vdir.glob("*.MOV")):
        out = odir / f"{v.stem}.npz"
        if out.exists():
            continue
        model = YOLO(MODEL)  # fresh tracker state per video
        run(v, out, model)
