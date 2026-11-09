"""Find the red block in an overhead image and map pixels to table coordinates."""
import json
import os

import cv2
import numpy as np

HOMOGRAPHY_PATH = os.path.expanduser("~/.ros/arm_sim_homography.json")


def find_block(rgb):
    """Pixel centre (u, v) of the largest red blob, or None."""
    r, g, b = (rgb[..., i].astype(int) for i in range(3))
    mask = ((r > 120) & (g < 70) & (b < 70)).astype(np.uint8)
    count, _, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if count < 2:
        return None
    largest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return tuple(centroids[largest]) if stats[largest, cv2.CC_STAT_AREA] >= 50 else None


def fit_homography(pixels, table_points):
    H, _ = cv2.findHomography(np.array(pixels, float), np.array(table_points, float))
    if H is None:
        raise ValueError("calibration points are degenerate")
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
