"""Live object detection from a webcam (or a video/image file) with YOLO.

Usage:
    python detect.py                 # default webcam
    python detect.py --source 1      # second camera
    python detect.py --source clip.mp4
    python detect.py --all           # show all 80 COCO classes, not just household ones
    python detect.py --find "trophy,storage box,mug"   # open-vocabulary: look for anything you name
    python detect.py --log events.csv   # also append each zone event to a CSV file
Each object gets a tracking ID. Objects crossing into / out of the yellow zone are counted and
logged in the terminal; drag with the mouse to redraw the zone. Press q to quit.
"""
import argparse
import csv
import os
import time
from collections import Counter

import cv2
from ultralytics import YOLO, YOLOE

# COCO class names the pretrained model already knows; trimmed to people + household items.
HOUSEHOLD = {
    "person", "bottle", "book", "cup", "wine glass", "bowl", "fork", "knife", "spoon",
    "chair", "couch", "bed", "dining table", "potted plant", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "clock", "vase", "scissors", "teddy bear", "toothbrush",
    "hair drier", "backpack", "umbrella", "handbag", "banana", "apple", "orange",
}

# The still-image formats Ultralytics reads; any other file is played as video.
IMAGE_SUFFIXES = (".avif", ".bmp", ".dng", ".heic", ".heif", ".jp2", ".jpeg", ".jpg", ".mpo", ".png", ".tif", ".tiff", ".webp")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--source", default="0", help="camera index, video path or image path")
    p.add_argument("--model", default="yolo11s.pt",
                   help="weights, downloaded on first run: yolo11n.pt (fastest), yolo11s.pt, yolo11m.pt (most accurate)")
    p.add_argument("--conf", type=float,
                   help="min confidence 0-1 (default 0.5, or 0.25 with --find); raise it to cut wrong labels")
    p.add_argument("--all", action="store_true", help="detect all 80 COCO classes")
    p.add_argument("--find", help='open-vocabulary mode: comma-separated things to look for, e.g. "trophy,storage box,mug"')
    p.add_argument("--log", metavar="FILE.csv", help="append each zone event (timestamp, class, event) to this CSV file")
    args = p.parse_args()
    if args.conf is None:
        args.conf = 0.25 if args.find else 0.5  # YOLOE scores run lower than COCO YOLO

    if args.find:
        names = [n.strip() for n in args.find.split(",") if n.strip()]
        if not names:
            raise SystemExit("--find needs at least one object name")
        model = YOLOE("yoloe-11s-seg.pt")  # matches boxes against text prompts, so any name works
        model.set_classes(names, model.get_text_pe(names))
        classes = None
    else:
        model = YOLO(args.model)
        classes = None if args.all else [i for i, n in model.names.items() if n in HOUSEHOLD]
    is_image = args.source.lower().endswith(IMAGE_SUFFIXES)
    window = "vision-lab (q to quit)"
    opts = dict(conf=args.conf, classes=classes, verbose=False)

    if args.source.isdigit():
        # Read the camera ourselves: Ultralytics' threaded webcam loader was slow to start and kept
        # reconnecting on Windows ("Waiting for stream 0"). DirectShow also opens faster than the default MSMF.
        # track(persist=True) keeps the same ID on an object from frame to frame.
        results = (model.track(f, persist=True, **opts)[0] for f in camera_frames(int(args.source)))
    elif is_image:
        results = model.predict(args.source, stream=True, **opts)
    else:
        results = model.track(args.source, stream=True, persist=True, **opts)

    counter = ZoneCounter()
    log = EventLog(args.log) if args.log else None
    drag = {"counter": counter, "start": None}
    cv2.namedWindow(window)
    cv2.setMouseCallback(window, on_mouse, drag)

    for result in results:
        frame = result.plot()
        h, w = frame.shape[:2]
        if counter.zone is None:
            counter.set_zone((w // 4, h // 4, 3 * w // 4, 3 * h // 4))

        if result.boxes.id is not None:  # None on images and on frames with nothing tracked
            ids = result.boxes.id.int().tolist()
            for tid, c, (x1, y1, x2, y2) in zip(ids, result.boxes.cls.int().tolist(), result.boxes.xyxy.tolist()):
                name = model.names[c]
                event = counter.update(tid, name, (x1 + x2) / 2, (y1 + y2) / 2)
                if event:
                    print(f"{time.strftime('%H:%M:%S')}  {name} #{tid} {event} the zone", flush=True)
                    if log:
                        log.write(name, event)

        counts = Counter(model.names[int(c)] for c in result.boxes.cls.tolist())
        summary = "  ".join(f"{n}: {k}" for n, k in sorted(counts.items())) or "nothing detected"
        cv2.putText(frame, summary, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        if not is_image:
            x1, y1, x2, y2 = counter.zone
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 255), 2)
            cv2.putText(frame, f"in: {fmt(counter.entered)}   out: {fmt(counter.left)}", (10, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.putText(frame, "drag to redraw zone", (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        cv2.imshow(window, frame)
        cv2.setWindowProperty(window, cv2.WND_PROP_TOPMOST, 1)  # else it can open hidden behind other apps
        if cv2.waitKey(0 if is_image else 1) & 0xFF == ord("q"):
            break
        if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:  # closed with the X button
            break
    results.close()  # releases the camera even when we stop early
    if log:
        log.close()
    cv2.destroyAllWindows()


class ZoneCounter:
    """Counts tracked objects whose box centre crosses into or out of a rectangle (x1, y1, x2, y2)."""

    def __init__(self):
        self.zone = None
        self.inside = {}  # track id -> was its centre inside the zone last time we saw it
        self.entered = Counter()  # class name -> crossings
        self.left = Counter()

    def set_zone(self, zone):
        self.zone = zone
        self.inside.clear()  # else everything already in a new zone would count as "entered"

    def update(self, tid, name, cx, cy):
        x1, y1, x2, y2 = self.zone
        now = min(x1, x2) <= cx <= max(x1, x2) and min(y1, y2) <= cy <= max(y1, y2)
        was = self.inside.get(tid)
        self.inside[tid] = now
        if was is None or was == now:
            return None  # first sighting only sets the baseline; just real crossings count
        (self.entered if now else self.left)[name] += 1
        return "entered" if now else "left"


class EventLog:
    """Appends one (timestamp, class, event) row per zone event to a CSV file."""

    def __init__(self, path):
        self.file = open(path, "a", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        if self.file.tell() == 0:
            self.writer.writerow(["timestamp", "class", "event"])

    def write(self, name, event):
        self.writer.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), name, event])
        self.file.flush()  # keep the log intact if the run is killed

    def close(self):
        self.file.close()


def on_mouse(event, x, y, flags, drag):
    if event == cv2.EVENT_LBUTTONDOWN:
        drag["start"] = (x, y)
    elif drag["start"] and event in (cv2.EVENT_MOUSEMOVE, cv2.EVENT_LBUTTONUP):
        sx, sy = drag["start"]
        if abs(x - sx) > 10 and abs(y - sy) > 10:  # ignore plain clicks
            drag["counter"].set_zone((sx, sy, x, y))
        if event == cv2.EVENT_LBUTTONUP:
            drag["start"] = None


def fmt(counter):
    return ", ".join(f"{n} {k}" for n, k in sorted(counter.items())) or "-"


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
