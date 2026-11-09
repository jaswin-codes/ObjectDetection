"""Follower control logic. No third-party imports, so the ROS 2 nodes and follow.py can share it."""
import math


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


def to_servo(radians, sign):
    """Radians from centre to the firmware's whole degrees, where 90 is centre."""
    return round(90 + sign * math.degrees(radians))
