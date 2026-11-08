"""Point a pan-tilt camera at an object and keep it centred.

Test without hardware:  python follow.py --dry-run
With the Arduino:       python follow.py --port COM5 --source http://PHONE_IP:4747/video
Press q in the window to quit.
"""
import argparse
import os
import threading
import time

import cv2
from ultralytics import YOLO

PAN_LIMITS = (20, 160)  # keep in sync with firmware/pan_tilt/pan_tilt.ino
TILT_LIMITS = (50, 130)
FOV = (60, 45)  # shortcut: typical phone/webcam field of view, measure yours if tracking overshoots


class LatestFrame:
    """Keeps only the newest frame; a queued old frame would make the servos chase the past."""

    def __init__(self, source):
        if source.isdigit():
            self.cap = cv2.VideoCapture(int(source), cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY)
        else:
            self.cap = cv2.VideoCapture(source)
        if not self.cap.isOpened():
            raise SystemExit(f"Could not open camera {source}")
        self.frame = None
        self.running = True
        self.thread = threading.Thread(target=self._grab, daemon=True)
        self.thread.start()

    def _grab(self):
        while self.running:
            ok, frame = self.cap.read()
            if not ok:
                self.running = False
            else:
                self.frame = frame

    def read(self):
        """Blocks for a frame newer than the last one returned; None once the stream ends."""
        while self.running and self.frame is None:
            time.sleep(0.005)
        frame, self.frame = self.frame, None
        return frame

    def close(self):
        self.running = False
        self.thread.join(timeout=2)
        self.cap.release()


def step(angle, error, fov, limits, gain, deadband):
    """One proportional update. error is the target's offset from centre as a fraction of the frame (-0.5 to 0.5)."""
    if abs(error) < deadband:  # stops the servos jittering around a target that's already centred
        return angle
    return max(limits[0], min(limits[1], angle + error * fov * gain))


def pick(candidates, locked):
    """Stay on the locked track ID if it's still visible, else take the biggest. Candidates: (id, area, cx, cy)."""
    for c in candidates:
        if c[0] == locked:
            return c
    return max(candidates, key=lambda c: c[1], default=None)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--source", default="0", help="camera index or phone stream URL")
    p.add_argument("--port", help="Arduino serial port, e.g. COM5")
    p.add_argument("--dry-run", action="store_true", help="no Arduino; just show the angles it would send")
    p.add_argument("--target", default="person", help="COCO class to follow")
    p.add_argument("--model", default="yolo11n.pt", help="fastest model by default; lag destabilises the loop")
    p.add_argument("--conf", type=float, default=0.5)
    p.add_argument("--gain", type=float, default=0.3, help="fraction of the error corrected per frame; lower if it oscillates")
    p.add_argument("--deadband", type=float, default=0.05, help="ignore errors smaller than this fraction of the frame")
    p.add_argument("--flip-pan", action="store_true", help="use if the camera turns away from the target")
    p.add_argument("--flip-tilt", action="store_true", help="use if the camera tilts away from the target")
    args = p.parse_args()
    if not args.dry_run and not args.port:
        p.error("give --port COMx, or --dry-run to test without the Arduino")

    model = YOLO(args.model)
    ids = [i for i, n in model.names.items() if n == args.target]
    if not ids:
        raise SystemExit(f"Unknown target '{args.target}'. Options: {', '.join(model.names.values())}")

    ser = None
    if not args.dry_run:
        import serial  # only needed with real hardware

        try:
            ser = serial.Serial(args.port, 115200, timeout=1)
        except serial.SerialException as e:
            raise SystemExit(f"Could not open {args.port}: {e}")
        time.sleep(2)  # opening the port resets the Arduino

    pan, tilt = 90.0, 90.0
    sent = None
    locked = None
    window = "follow (q to quit)"
    camera = LatestFrame(args.source)
    try:
        while (raw := camera.read()) is not None:
            result = model.track(raw, persist=True, conf=args.conf, classes=ids, verbose=False)[0]
            frame = result.plot()
            h, w = frame.shape[:2]

            candidates = []
            if result.boxes.id is not None:
                for tid, (cx, cy, bw, bh) in zip(result.boxes.id.int().tolist(), result.boxes.xywh.tolist()):
                    candidates.append((tid, bw * bh, cx, cy))
            target = pick(candidates, locked)

            if target:  # no target: hold position rather than sweep around
                locked = target[0]
                error_x = target[2] / w - 0.5
                error_y = target[3] / h - 0.5
                pan = step(pan, -error_x if args.flip_pan else error_x, FOV[0], PAN_LIMITS, args.gain, args.deadband)
                tilt = step(tilt, -error_y if args.flip_tilt else error_y, FOV[1], TILT_LIMITS, args.gain, args.deadband)
                cv2.line(frame, (w // 2, h // 2), (int(target[2]), int(target[3])), (0, 255, 255), 2)

            command = (round(pan), round(tilt))
            if ser and command != sent:
                ser.write(f"{command[0]},{command[1]}\n".encode())
                sent = command
            status = f"pan {command[0]}  tilt {command[1]}  " + (f"following #{locked}" if target else "no target")
            cv2.putText(frame, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.imshow(window, frame)
            if cv2.waitKey(1) & 0xFF == ord("q") or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        camera.close()
        cv2.destroyAllWindows()
        if ser:
            ser.close()


if __name__ == "__main__":
    main()
