# vision-lab

Real-time object detection from a webcam using a pretrained YOLO11 model (COCO dataset).
Recognises people and everyday household items: bottle, book, cup, chair, laptop, phone, remote, etc.

## Setup

```bash
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

## Run

```bash
python detect.py                 # default webcam, household classes only
python detect.py --all           # all 80 COCO classes
python detect.py --source 1      # another camera
python detect.py --source clip.mp4 --conf 0.6
python detect.py --model yolo11n.pt  # faster, less accurate
```

Press `q` (or close the window) to quit. Model weights download automatically on first run.

| Model | CPU fps (laptop) | Notes |
|---|---|---|
| `yolo11n.pt` | ~18 | most false labels |
| `yolo11s.pt` (default) | ~9 | good balance |
| `yolo11m.pt` | ~3.5 | most accurate |

The model only knows the 80 COCO classes, so an unknown object (e.g. a trophy) gets the
closest known label (bottle). Raising `--conf` hides weak guesses; teaching it new objects needs custom training.

## Ideas for next steps

- Object tracking with IDs (`model.track`) and line/zone counting, like traffic-monitor demos
- Train a custom model on your own objects (Roboflow dataset + `yolo train`)
- Run on a Raspberry Pi / Jetson with a USB camera
