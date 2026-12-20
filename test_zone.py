"""Self-check for the zone counter. Run: python test_zone.py (needs no webcam or model)"""
import sys
import types

for name in ("cv2", "ultralytics"):  # detect.py imports these at top level; the counter needs neither
    sys.modules.setdefault(name, types.SimpleNamespace(YOLO=None, YOLOE=None))
from detect import ZoneCounter

z = ZoneCounter()
z.set_zone((100, 100, 200, 200))

assert z.update(1, "cup", 150, 150) is None  # first sighting inside: baseline, not a crossing
assert z.update(1, "cup", 150, 160) is None  # still inside
assert z.update(1, "cup", 300, 150) == "left"
assert z.update(1, "cup", 150, 150) == "entered"
assert z.update(2, "person", 50, 50) is None  # first sighting outside
assert z.update(2, "person", 120, 120) == "entered"
assert z.entered == {"cup": 1, "person": 1} and z.left == {"cup": 1}

z.set_zone((200, 200, 100, 100))  # dragged right-to-left: corners reversed
assert z.update(1, "cup", 150, 150) is None  # redrawing resets the baseline
assert z.update(1, "cup", 10, 10) == "left"
print("zone counter OK")
