"""Self-check that every still-image format waits for a key. Run: python test_image_source.py (needs no webcam or model)"""
import sys
import types
from unittest.mock import MagicMock

cv2 = MagicMock()
cv2.waitKey.return_value = ord("q")
model = MagicMock(names={0: "person"})
result = MagicMock()
result.plot.return_value.shape = (480, 640, 3)
result.boxes.id = None
result.boxes.cls.tolist.return_value = []
# real generators, because main() closes the results when it stops
model.predict.side_effect = model.track.side_effect = lambda *a, **k: (r for r in [result])
sys.modules["cv2"] = cv2
sys.modules["ultralytics"] = types.SimpleNamespace(YOLO=lambda path: model, YOLOE=None)
from detect import main


def wait_for(source):
    sys.argv = ["detect.py", "--source", source]
    main()
    return cv2.waitKey.call_args.args[0]


for name in ("a.jpg", "a.JPEG", "a.png", "a.bmp", "a.webp", "a.tif", "a.tiff"):
    assert wait_for(name) == 0, f"{name} would flash up and close"  # 0 waits for a key
assert wait_for("clip.mp4") == 1  # video keeps playing
print("image source OK")
