"""Live object detection from a webcam (or a video/image file) with YOLO.

Usage:
    python detect.py                 # default webcam
    python detect.py --source 1      # second camera
    python detect.py --source clip.mp4
    python detect.py --all           # show all 80 COCO classes, not just household ones
Press q to quit.
"""
import argparse
import os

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
    p.add_argument("--model", default="yolo11s.pt",
                   help="weights, downloaded on first run: yolo11n.pt (fastest), yolo11s.pt, yolo11m.pt (most accurate)")
    p.add_argument("--conf", type=float, default=0.5, help="min confidence 0-1; raise it to cut wrong labels")
    p.add_argument("--all", action="store_true", help="detect all 80 COCO classes")
    args = p.parse_args()

    model = YOLO(args.model)
    classes = None if args.all else [i for i, n in model.names.items() if n in HOUSEHOLD]
    is_image = args.source.lower().endswith((".jpg", ".jpeg", ".png"))
    window = "vision-lab (q to quit)"

    if args.source.isdigit():
        # Read the camera ourselves: Ultralytics' threaded webcam loader was slow to start and kept
        # reconnecting on Windows ("Waiting for stream 0"). DirectShow also opens faster than the default MSMF.
        results = (model(f, conf=args.conf, classes=classes, verbose=False)[0]
                   for f in camera_frames(int(args.source)))
    else:
        results = model.predict(args.source, stream=True, conf=args.conf, classes=classes, verbose=False)

    for result in results:
        frame = result.plot()
        counts = {}
        for c in result.boxes.cls.tolist():
            counts[model.names[int(c)]] = counts.get(model.names[int(c)], 0) + 1
        summary = "  ".join(f"{n}: {k}" for n, k in sorted(counts.items())) or "nothing detected"
        cv2.putText(frame, summary, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow(window, frame)
        cv2.setWindowProperty(window, cv2.WND_PROP_TOPMOST, 1)  # else it can open hidden behind other apps
        if cv2.waitKey(0 if is_image else 1) & 0xFF == ord("q"):
            break
        if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:  # closed with the X button
            break
    results.close()  # releases the camera even when we stop early
    cv2.destroyAllWindows()


def camera_frames(index):
    cap = cv2.VideoCapture(index, cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY)
    if not cap.isOpened():
        raise SystemExit(f"Could not open camera {index}; is another app using it?")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            yield frame
    finally:
        cap.release()


if __name__ == "__main__":
    main()
