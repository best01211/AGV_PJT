#!/usr/bin/env python3
"""Calibrates the camera from checkerboard photos and writes ORB-SLAM3 settings.

  python tools/calibrate_camera.py --images "calib/*.jpg" --cols 9 --rows 6 \
      --square 0.025 --out tools/slam/jetank_mono.yaml

--cols and --rows count inner corners. Needs OpenCV; run it on the PC.
"""
import argparse
import glob
import sys

_TEMPLATE = """%YAML:1.0
File.version: "1.0"

Camera.type: "PinHole"
Camera1.fx: {fx:.6f}
Camera1.fy: {fy:.6f}
Camera1.cx: {cx:.6f}
Camera1.cy: {cy:.6f}
Camera1.k1: {k1:.8f}
Camera1.k2: {k2:.8f}
Camera1.p1: {p1:.8f}
Camera1.p2: {p2:.8f}
Camera.width: {width}
Camera.height: {height}
Camera.fps: 30
Camera.RGB: 0

ORBextractor.nFeatures: 1000
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7

Viewer.KeyFrameSize: 0.05
Viewer.KeyFrameLineWidth: 1.0
Viewer.GraphLineWidth: 0.9
Viewer.PointSize: 2.0
Viewer.CameraSize: 0.08
Viewer.CameraLineWidth: 3.0
Viewer.ViewpointX: 0.0
Viewer.ViewpointY: -0.7
Viewer.ViewpointZ: -1.8
Viewer.ViewpointF: 500.0

# Written by "mono_udp map", read by "mono_udp localize". Uncomment as needed.
# System.SaveAtlasToFile: "room_atlas"
# System.LoadAtlasFromFile: "room_atlas"
"""


def calibrate(images, cols, rows, square_m):
    """Return (settings dict, rms reprojection error in pixels, images used)."""
    import cv2
    import numpy as np

    board = np.zeros((rows * cols, 3), np.float32)
    board[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_m
    object_points, image_points, size = [], [], None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    for image in images:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        size = gray.shape[::-1]
        found, corners = cv2.findChessboardCorners(gray, (cols, rows))
        if found:
            refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            object_points.append(board)
            image_points.append(refined)
    if len(image_points) < 5:
        raise ValueError("found the board in only {} images; need at least 5".format(len(image_points)))
    # k3 is fixed: ORB-SLAM3's PinHole settings have only k1, k2, p1, p2.
    rms, matrix, distortion, _, _ = cv2.calibrateCamera(
        object_points, image_points, size, None, None, flags=cv2.CALIB_FIX_K3)
    k1, k2, p1, p2 = distortion.ravel()[:4]
    settings = {"fx": matrix[0, 0], "fy": matrix[1, 1], "cx": matrix[0, 2], "cy": matrix[1, 2],
                "k1": k1, "k2": k2, "p1": p1, "p2": p2, "width": size[0], "height": size[1]}
    return settings, rms, len(image_points)


def main():
    import cv2

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--images", required=True)
    parser.add_argument("--cols", type=int, required=True)
    parser.add_argument("--rows", type=int, required=True)
    parser.add_argument("--square", type=float, required=True, help="square size in metres")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    images = [cv2.imread(path) for path in sorted(glob.glob(args.images))]
    settings, rms, used = calibrate([i for i in images if i is not None],
                                    args.cols, args.rows, args.square)
    with open(args.out, "w", encoding="utf-8") as handle:
        handle.write(_TEMPLATE.format(**settings))
    print("used {} images, reprojection error {:.3f} px (aim for under 1.0)".format(used, rms))
    print("wrote", args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
