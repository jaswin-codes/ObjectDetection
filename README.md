# Vision-guided arm

[![tests](https://github.com/jaswin-codes/vision-guided-arm/actions/workflows/tests.yml/badge.svg)](https://github.com/jaswin-codes/vision-guided-arm/actions/workflows/tests.yml)

From a webcam that names what it sees to a robot arm that picks up what it sees.
It started as a YOLO object detector, then learned to steer a pan-tilt camera, and now guides a simulated Panda arm that finds a block with a camera, grasps it and sets it down.

Python · YOLO11 and YOLOE · OpenCV · ROS 2 Jazzy · MoveIt 2 · Gazebo · Arduino firmware · built with Claude Code

**Demo video (1 min 15 s): [youtu.be/D7uKQjTUbdo](https://youtu.be/D7uKQjTUbdo)**

The video runs the real code, but its moving scenes are simulated and no webcam was used.

| See: detect, track, count | Follow: keep a person centred | Pick: camera-guided arm |
|---|---|---|
| ![Person tracked through a counting zone](docs/showcase/1-detect.png) | ![Pan-tilt camera following a walker](docs/showcase/2-follow.png) | ![Panda arm carrying a red block](docs/showcase/3-pick.png) |

| Part | Measured result |
|---|---|
| Arm, 60 picks from random positions and angles | 60 of 60 in simulation, 59 within 3 mm of the target, one 8.7 mm off |
| Block position from the camera | 0.6 mm mean error, 1.2 mm worst, over 20 spots |
| Follower | 30-32 px mean error in a 640 px frame, against 177 px with the camera held still |

The arm and the follower have only run in simulation. The Arduino and real-mount code is written but not yet tested on hardware.

## How it was built

Jaswin Chinthala built it with Claude Code, starting in November 2026.
On a real webcam the first version called trophies "bottles", because YOLO only knows 80 classes, so it gained an open-vocabulary mode where you type what to look for.
The follower and arm were then built in Gazebo before buying hardware.
The hardest bug was the arm dropping about 1 block in 10 well off target: tracing the block's tilt showed it pivoting between the finger pads, and the fix was to grip at its centre and close across the direction of travel.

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

Add `--log events.csv` to also append each event as a row (`timestamp,class,event`, with a
header on a new file) using Python's `csv` module, e.g. `2026-12-08 14:02:11,cup,left`.

Drag with the mouse in the window to redraw the zone (e.g. around your desk or a doorway).
An object first seen already inside the zone isn't counted until it actually crosses the edge.
Tracking costs a little speed (~7 fps with `yolo11s.pt`).

Run the counting self-check with `python test_zone.py` and the CSV log check with `python test_eventlog.py`.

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
wsl -d Ubuntu-24.04 -- bash /mnt/c/path/to/vision-guided-arm/ros2/run_sim.sh
```

| Topic | Type | Use |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | Camera on the tilt link, 640x480 |
| `/joint_states` | `sensor_msgs/JointState` | Current pan and tilt, radians |
| `/pan_cmd`, `/tilt_cmd` | `std_msgs/Float64` | Target angle in radians, 0 is centre |

Joint limits match the real mount: pan +-70 degrees, tilt +-40 degrees.

### Following the person

Two nodes make the simulated camera follow the walker. The detector publishes the target's offset from centre on
`/target_offset`; the controller turns that into `/pan_cmd` and `/tilt_cmd`. Neither knows about Gazebo.

The detector needs `ultralytics` in a WSL virtual environment at `~/pan_tilt_venv`, created with
`--system-site-packages` so `rclpy` stays importable. Keep `numpy<2` and `opencv-python<4.12`, because the ROS
message libraries are built against NumPy 1.x.

```bash
wsl -d Ubuntu-24.04 -- bash /mnt/c/path/to/vision-guided-arm/ros2/run_sim.sh follow:=true delay:=0.3
```

`delay` adds control lag in seconds (default 0), `gain` sets how much of the error is corrected per frame (default 0.8),
and `headless:=true` runs without a window. With the sim running, print the tracking error from a second terminal:

```bash
wsl -d Ubuntu-24.04 -- bash -c "source /opt/ros/jazzy/setup.bash; source ~/pan_tilt_ws/install/setup.bash; ros2 run pan_tilt_sim measure_follow.py"
```

Measured headless over three 11 s walk loops, 640 px wide frame:

| Case | Runs | Mean horizontal error | Max | Frames lost |
|---|---|---|---|---|
| Camera held still (`gain:=0`) | 1 | 177 px | 292 px | 1.7% |
| Following, no added lag | 2 | 30-32 px | 59-91 px | 0% |
| Following, 300 ms added lag | 3 | 59-61 px | 119-282 px | 0-1.7% |

The pass bar was under 64 px (10% of the frame) with under 5% of frames lost. Lag is handled by subtracting what was
already commanded since the image was taken; without that, the loop oscillated at 300 ms. That relies on image stamps
being accurate: here the lag is added after stamping, whereas phone or Wi-Fi lag happens before it, so real hardware
will need a capture-time stamp or a known latency offset. The sim has no servo slop or wobble either, so expect to lower
`gain` on real hardware.

## ROS 2 on the real mount

The detector and controller are the same nodes as the simulation. `camera_node.py` replaces Gazebo's camera and
`serial_node.py` replaces its joints. WSL can't open COM ports directly, so the serial node pipes commands to
`ros2/serial_bridge.py`, which it starts on Windows using this repo's `.venv`.

Flash `firmware/pan_tilt` to the Arduino, wire it as in the pan-tilt section, start the phone camera stream, then run:

```bash
wsl -d Ubuntu-24.04 -- bash /mnt/c/path/to/vision-guided-arm/ros2/run_real.sh port:=COM5 source:=http://PHONE_IP:4747/video
```

Close the Arduino Serial Monitor first, because only one program can hold the port. On first run, keep the mount clear
of anything it could hit. The servo jumps to its new angle at full speed.

| Argument | Default | Use |
|---|---|---|
| `flip_pan`, `flip_tilt` | `false` | Set to `true` if the camera turns away from the target |
| `gain` | `0.3` | Lower it if the camera oscillates |
| `latency` | `0.0` | Stream delay in seconds, so the controller allows for it. Measure with a stopwatch on screen |
| `fov_x`, `fov_y` | `1.047`, `0.785` | Camera field of view in radians. Measure yours if tracking overshoots |
| `target` | `person` | COCO class to follow |

## Simulated arm

A Panda arm planned by MoveIt 2 in Gazebo, with a table, a red block and a fixed overhead camera. Needs `ros-jazzy-moveit`, `ros-jazzy-moveit-resources-panda-moveit-config`, `ros-jazzy-ros2-controllers` and `ros-jazzy-gz-ros2-control`.

```powershell
wsl -d Ubuntu-24.04 -- env LAUNCH_PACKAGE=arm_sim LAUNCH_FILE=arm.launch.py bash /mnt/c/path/to/vision-guided-arm/ros2/run_sim.sh headless:=true
```

About a minute after launch, in a second terminal, plan and move the arm, then find the block in the camera image:

```powershell
wsl -d Ubuntu-24.04 -- bash -c 'source ~/pan_tilt_ws/install/setup.bash; ros2 run arm_sim move_check.py; ros2 run arm_sim scene_check.py'
```

Measured headless in WSL: both MoveIt goals executed with a worst joint error under 0.01 rad, the block centre was 1.2 px from the pinhole prediction, and memory peaked at 1.6 GB. The link masses are rough placeholders.

### Pick and place

With the simulation running, move to a typed coordinate, calibrate the camera, then pick from random positions:

```powershell
wsl -d Ubuntu-24.04 -- bash -c 'source ~/pan_tilt_ws/install/setup.bash; ros2 run arm_sim move_to.py 0.4 0.1 0.2; ros2 run arm_sim calibrate.py; ros2 run arm_sim pick_place.py 10'
```

`calibrate.py` places the block at nine known spots to fit the pixel-to-table homography and saves it to `~/.ros/arm_sim_homography.json`. The picks use real contact and friction, with no attaching the block to the gripper.
The block finder has its own check that needs no simulator: `python test_block_vision.py`.

| Check | Measured |
|---|---|
| Move to five typed coordinates | Worst error under 0.1 mm, from Gazebo's joint angles |
| Block position from the camera, 20 random spots | Mean 0.6 mm, worst 1.2 mm |
| Pick and place, 10 random positions, block square to the gripper | 9 of 10, placed within 9 mm of the target |
| Pick and place, 2 × 10 random positions and random block angles | 20 of 20 (seeds 42 and 7), all within 3 mm of the target, worst 2.0 mm |
| Pick and place, 30 fixed random positions (seed 101) | 30 of 30, none over 5 mm, worst 2.7 mm, largest tilt 11° |
| Pick and place, 30 fixed random positions (seed 202) | 30 of 30, one at 8.7 mm after a 90° tip (10 replays of that pose were clean), the rest within 2.8 mm, largest other tilt 7° |
| Recheck on 31 December 2026, seed 42 (one run of 10, one stopped after 7) | 17 of 17 placed: 16 within 2.2 mm, one 10.0 mm off, so the occasional larger miss still happens |
| Block angle from the camera, 20 trials | Worst error 0.7° |

The camera gives the block's angle from its outline, and the gripper turns to match; a square repeats every 90°, so angles run from -45° to 45°. The gripper opens to 35 mm per finger, not the 40 mm joint limit: a finger parked on its limit sometimes ignored the next close command in Gazebo, and at negative block angles the other finger shoved the block 10 mm off-centre. The fingers also aim only 3 mm inside the block's width: aimed 10 mm inside, both pushed at full force and the block wandered up to 10 mm off-centre during the lift. With both fixes, most picks land 1.9 mm from the target: the grasp settles with the block about 1.9 mm toward one finger. About 1 pick in 10 used to land 7 to 37 mm off, seemingly when the fingers opened. Tracing the block's tilt showed the real cause: gripped 5 mm above its centre, the block sometimes pivoted between the pads during a lift or lower (up to 83°) and fell over on release. Opening the fingers slowly or carrying the block more slowly did not help. Gripping at the block's centre, so the 20 mm pads straddle it, removed the big jumps: none over 5 mm in the 30 traced picks of seed 101 or of seed 202, and the worst of the standard 2 × 10 was 10.6 mm. The block can still tip in the grip, rarely: 2 picks of 60 tilted 9° and 11°, and one tipped 90° and landed 8.7 mm off (seed 202 pick 17); replaying that pose 10 times gave no tip. The cause of the tip: when the carry runs along the closing axis, the block pivots about the line between the pads. A square repeats every 90°, so the picker now grasps at whichever of the two equivalent angles closes across the carry; before this, a replay of one start tilted the block in 3 of 8 runs. A block near the base (x about 0.33 m) at a large angle (about 40°) was refused by the straight-line descent. This is not a joint limit: the folded wrist (joint 4 near -2.93 rad, limit -3.07) is near-singular there, joints 1, 3, 5 and 7 swing and reverse during the descent, and the planner refuses a fast line it accepts at about a quarter of the speed. A refused line is therefore retried at half and quarter speed, and if the approach or descent still fails the other grasp angle is tried; in 60 traced picks the angle fallback was never needed. Samples are small (6 to 10 replays per condition), so the tip rate is a few percent at most, not zero. The simulation slows to between 0.15 and 0.9× real time during a run.

## Ideas for next steps

- Train a custom model on your own objects (Roboflow dataset + `yolo train`)
- Run on a Raspberry Pi / Jetson with a USB camera

## License

AGPL-3.0, see [LICENSE](LICENSE). The detector is built on Ultralytics YOLO, which is AGPL-3.0.
