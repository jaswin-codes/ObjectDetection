"""Live object detection from a webcam (or a video/image file) with YOLO.

Usage:
    python detect.py                 # default webcam
    python detect.py --source 1      # second camera
    python detect.py --source clip.mp4
    python detect.py --all           # show all 80 COCO classes, not just household ones
Press q to quit.
"""
import argparse

import cv2
from ultralytics import YOLO

# COCO class names the pretrained model already knows; trimmed to people + household items.
HOUSEHOLD = {
    "person", "bottle", "book", "cup", "wine glass", "bowl", "fork", "knife", "spoon",
    "chair", "couch", "bed", "dining table", "potted plant", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "clock", "vase", "scissors", "teddy bear", "toothbrush",
    "hair drier", "backpack", "umbrella", "handbag", "banana", "apple", "orange",
}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--source", default="0", help="camera index, video path or image path")
    p.add_argument("--model", default="yolo11n.pt", help="weights; downloaded on first run")
    p.add_argument("--conf", type=float, default=0.4, help="min confidence 0-1")
    p.add_argument("--all", action="store_true", help="detect all 80 COCO classes")
    args = p.parse_args()

    model = YOLO(args.model)
    classes = None if args.all else [i for i, n in model.names.items() if n in HOUSEHOLD]
    source = int(args.source) if args.source.isdigit() else args.source

    for result in model.predict(source, stream=True, conf=args.conf, classes=classes, verbose=False):
        frame = result.plot()
        counts = {}
        for c in result.boxes.cls.tolist():
            counts[model.names[int(c)]] = counts.get(model.names[int(c)], 0) + 1
        summary = "  ".join(f"{n}: {k}" for n, k in sorted(counts.items())) or "nothing detected"
        cv2.putText(frame, summary, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow("vision-lab (q to quit)", frame)
        cv2.setWindowProperty("vision-lab (q to quit)", cv2.WND_PROP_TOPMOST, 1)  # else it can open hidden behind other apps
        if cv2.waitKey(0 if result.path.lower().endswith((".jpg", ".jpeg", ".png")) else 1) & 0xFF == ord("q"):
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
