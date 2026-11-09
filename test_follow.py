"""Self-check for the follower's control logic. Run: python test_follow.py"""
from follow_control import pick, step, to_servo

limits = (20, 160)
assert step(90, 0.02, 60, limits, 0.3, 0.05) == 90  # inside the deadband: don't move
assert abs(step(90, 0.5, 60, limits, 0.3, 0.05) - 99) < 1e-9  # corrects a fraction of the error
assert abs(step(90, -0.5, 60, limits, 0.3, 0.05) - 81) < 1e-9
assert step(159, 0.5, 60, limits, 0.3, 0.05) == 160  # clamped at the end stop
assert step(21, -0.5, 60, limits, 0.3, 0.05) == 20

# The loop converges instead of overshooting: simulate a still target seen by a moving camera.
angle, target = 90, 110
for _ in range(30):
    angle = step(angle, (target - angle) / 60, 60, limits, 0.3, 0.05)
assert abs(target - angle) <= 0.05 * 60

small, big = (1, 10, 0, 0), (2, 99, 0, 0)
assert pick([small, big], None) == big  # no lock: biggest
assert pick([small, big], 1) == small  # stays on the locked target
assert pick([small, big], 7) == big  # lock lost: biggest
assert pick([], 1) is None
assert to_servo(0, -1) == 90  # centre
assert to_servo(1.2217, -1) == 20  # +70 degrees left is the firmware's pan minimum
assert to_servo(0.6981, 1) == 130  # 40 degrees down is its tilt maximum
print("follow control OK")
