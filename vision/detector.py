#!/usr/bin/env python3
"""Colour cube detector + pixel->world conversion for the FIXED overhead camera (offline test).

Assumptions (from models/fixed_camera/model.sdf, NOT yet read back from camera_info):
camera at world (0.25, 0, 0.50) looking straight down, fx=fy=462.76, cx=320.5, cy=240.5,
image up = +x world, image right = -y world.
Usage: python3 detector.py [image.png]
"""
import os
import sys

import cv2
import numpy as np

CX, CY, F = 320.5, 240.5, 462.76
CAM_X, CAM_Y, CAM_Z = 0.25, 0.0, 0.50
CUBE_TOP_Z = 0.021

HSV_RANGES = {
    "red": [((0, 120, 60), (6, 255, 255)), ((174, 120, 60), (179, 255, 255))],
    "green": [((40, 120, 60), (65, 255, 255))],
    "blue": [((103, 120, 60), (118, 255, 255))],
}
AREA_RANGE = (250, 700)
ASPECT_RANGE = (0.6, 1.6)
MIN_FILL = 0.35

# Cube positions read earlier from /gazebo/model_states (x, y) in metres. Used only for this offline test.
GROUND_TRUTH = {"red": (0.267, -0.062), "green": (0.212, -0.037), "blue": (0.250, 0.036)}


def pixel_to_world(u, v, z=CUBE_TOP_Z):
    d = CAM_Z - z
    return CAM_X - (v - CY) * d / F, CAM_Y - (u - CX) * d / F


def color_mask(hsv, color):
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lo, hi in HSV_RANGES[color]:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    return mask


def detect_cubes(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    found, rejected = [], []
    for color in HSV_RANGES:
        n, _, stats, cent = cv2.connectedComponentsWithStats(color_mask(hsv, color), connectivity=8)
        for i in range(1, n):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area < 15:
                continue
            w, h = int(stats[i, cv2.CC_STAT_WIDTH]), int(stats[i, cv2.CC_STAT_HEIGHT])
            u, v = float(cent[i][0]), float(cent[i][1])
            aspect, fill = w / float(h), area / float(w * h)
            reason = None
            if not AREA_RANGE[0] <= area <= AREA_RANGE[1]:
                reason = "area %d outside %s" % (area, AREA_RANGE)
            elif not ASPECT_RANGE[0] <= aspect <= ASPECT_RANGE[1]:
                reason = "aspect %.2f outside %s" % (aspect, ASPECT_RANGE)
            elif fill < MIN_FILL:
                reason = "fill %.2f < %.2f" % (fill, MIN_FILL)
            if reason:
                rejected.append((color, area, u, v, reason))
                continue
            x, y = pixel_to_world(u, v)
            found.append({"color": color, "area": area, "u": u, "v": v, "x": x, "y": y})
    return found, rejected


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser("~/niryo_vision_project/data/frames/fixed_01.png")
    bgr = cv2.imread(path)
    if bgr is None:
        print("ERROR: cannot read %s" % path)
        return 1
    found, rejected = detect_cubes(bgr)
    print("image: %s" % path)
    print("accepted cubes: %d" % len(found))
    for c in found:
        line = "  %-5s area=%4d pixel=(%.1f, %.1f) world=(%.4f, %.4f) m" % (c["color"], c["area"], c["u"], c["v"], c["x"], c["y"])
        gt = GROUND_TRUTH.get(c["color"])
        if gt:
            ex, ey = (c["x"] - gt[0]) * 1000, (c["y"] - gt[1]) * 1000
            line += "  error vs ground truth: dx=%+.1f mm dy=%+.1f mm (%.1f mm)" % (ex, ey, (ex * ex + ey * ey) ** 0.5)
        print(line)
    print("rejected blobs: %d" % len(rejected))
    for color, area, u, v, reason in rejected:
        print("  %-5s area=%4d at (%.0f, %.0f): %s" % (color, area, u, v, reason))
    return 0


if __name__ == "__main__":
    sys.exit(main())
