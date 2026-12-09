"""Self-check for the --log CSV writer. Run: python test_eventlog.py (needs no webcam or model)"""
import csv
import os
import sys
import tempfile
import types

for name in ("cv2", "ultralytics"):  # detect.py imports these at top level; the log needs neither
    sys.modules.setdefault(name, types.SimpleNamespace(YOLO=None, YOLOE=None))
from detect import EventLog

path = os.path.join(tempfile.mkdtemp(), "events.csv")
log = EventLog(path)
log.write("cup", "left")
log.write("person", "entered")
log.close()
log = EventLog(path)  # reopening appends without a second header
log.write("cup, red", "entered")  # comma in a class name must be quoted
log.close()

with open(path, newline="", encoding="utf-8") as f:
    rows = list(csv.reader(f))
assert rows[0] == ["timestamp", "class", "event"]
assert [r[1:] for r in rows[1:]] == [["cup", "left"], ["person", "entered"], ["cup, red", "entered"]]
assert len(rows) == 4 and all(len(r[0]) == 19 for r in rows[1:])
print("event log OK")
