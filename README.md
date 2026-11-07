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
python detect.py --source clip.mp4 --conf 0.5
```

Press `q` to quit. Model weights (`yolo11n.pt`, ~6 MB) download automatically on first run.

## Ideas for next steps

- Object tracking with IDs (`model.track`) and line/zone counting, like traffic-monitor demos
- Train a custom model on your own objects (Roboflow dataset + `yolo train`)
- Run on a Raspberry Pi / Jetson with a USB camera
