# ObjectDetection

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
closest known label (bottle). Raising `--conf` hides weak guesses.

## Open-vocabulary mode

Name any objects and it looks for just those, no training needed (YOLOE, ~6 fps on CPU):

```bash
python detect.py --find "person,trophy,storage box,mug"
```

Short, concrete names work best. Default confidence is 0.25 here because YOLOE scores lower;
lower it further if objects are missed.

## Tracking and zone counting

Every object gets an ID (`id:3 bottle`) that stays with it between frames (ByteTrack).
The yellow rectangle is a counting zone: when an object's centre crosses into or out of it,
the on-screen `in:` / `out:` tallies update and the terminal logs the event:

```
14:02:11  cup #4 left the zone
14:02:19  person #1 entered the zone
```

Drag with the mouse in the window to redraw the zone (e.g. around your desk or a doorway).
An object first seen already inside the zone isn't counted until it actually crosses the edge.
Tracking costs a little speed (~7 fps with `yolo11s.pt`).

Run the counting self-check with `python test_zone.py`.

## Pan-tilt follower

`follow.py` sends servo angles to an Arduino so the camera keeps an object centred.

| From | To |
|---|---|
| Pan servo signal | Arduino D9 |
| Tilt servo signal | Arduino D10 |
| Servo red (both) | External 5 V supply, 2 A or more |
| Servo brown/black (both) | Supply GND **and** Arduino GND |

Don't power the servos from the Arduino's 5V pin: they can draw enough to reset the board.

Upload `firmware/pan_tilt/pan_tilt.ino`, then:

```bash
python follow.py --dry-run                                  # no hardware, shows angles
python follow.py --port COM5 --source http://PHONE_IP:4747/video
```

In `--dry-run` nothing physically moves, so the angles run to their limits. That's expected.
If the camera turns away from the target, add `--flip-pan` or `--flip-tilt`. If it oscillates, lower `--gain`.
Angle limits are in the firmware and in `follow.py`; set them to suit your mount.
Run the control self-check with `python test_follow.py`.

## ROS 2 simulation

A Gazebo model of the pan-tilt camera watching a person walk back and forth (ROS 2 Jazzy, WSL Ubuntu 24.04).
From PowerShell:

```bash
wsl -d Ubuntu-24.04 -- bash /mnt/c/Users/jaswi/Downloads/Projects/vision-lab/ros2/run_sim.sh
```

| Topic | Type | Use |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | Camera on the tilt link, 640x480 |
| `/joint_states` | `sensor_msgs/JointState` | Current pan and tilt, radians |
| `/pan_cmd`, `/tilt_cmd` | `std_msgs/Float64` | Target angle in radians, 0 is centre |

Joint limits match the real mount: pan +-70 degrees, tilt +-40 degrees.

## Ideas for next steps

- Train a custom model on your own objects (Roboflow dataset + `yolo train`)
- Run on a Raspberry Pi / Jetson with a USB camera
