"""Find the red block in an overhead image and map pixels to table coordinates."""
import json
import os

import cv2
import numpy as np

HOMOGRAPHY_PATH = os.path.expanduser("~/.ros/arm_sim_homography.json")
MAX_FIT_ERROR = 0.01  # metres, the same bar calibrate.py sets for its test spots


def _red_mask(rgb):
    r, g, b = (rgb[..., i].astype(int) for i in range(3))
    return ((r > 120) & (g < 70) & (b < 70)).astype(np.uint8)


def block_yaw(rgb, H):
    """The block's rotation about the vertical in world, in [-pi/4, pi/4): a square looks the same every 90 degrees."""
    contours, _ = cv2.findContours(_red_mask(rgb), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    corners = [pixel_to_table(H, p) for p in cv2.boxPoints(cv2.minAreaRect(max(contours, key=cv2.contourArea)))]
    angle = np.arctan2(corners[1][1] - corners[0][1], corners[1][0] - corners[0][0])
    return (angle + np.pi / 4) % (np.pi / 2) - np.pi / 4


def find_block(rgb):
    """Pixel centre (u, v) of the largest red blob, or None."""
    mask = _red_mask(rgb)
    count, _, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if count < 2:
        return None
    largest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return tuple(centroids[largest]) if stats[largest, cv2.CC_STAT_AREA] >= 50 else None


def fit_homography(pixels, table_points):
    H, _ = cv2.findHomography(np.array(pixels, float), np.array(table_points, float))
    if H is None:
        raise ValueError("calibration points are degenerate")
    # findHomography still returns a matrix for most collinear or bunched points, but it can't map them back
    worst = max(np.hypot(*np.subtract(pixel_to_table(H, p), t)) for p, t in zip(pixels, table_points))
    if not worst <= MAX_FIT_ERROR:  # also catches NaN
        raise ValueError(f"calibration misses its own points by up to {worst * 1000:.0f} mm")
    return H


def pixel_to_table(H, pixel):
    x, y, w = H @ np.array([pixel[0], pixel[1], 1.0])
    return x / w, y / w


def save_homography(H):
    with open(HOMOGRAPHY_PATH, "w") as f:
        json.dump({"H": H.tolist()}, f)


def load_homography():
    if not os.path.exists(HOMOGRAPHY_PATH):
        raise SystemExit(f"{HOMOGRAPHY_PATH} missing: run calibrate.py first")
    with open(HOMOGRAPHY_PATH) as f:
        return np.array(json.load(f)["H"])
