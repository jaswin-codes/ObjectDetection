"""Camera reader shared by follow.py and the ROS 2 camera node."""
import os
import threading
import time

import cv2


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
