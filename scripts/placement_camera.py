import argparse
import csv
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from panda_deployment.lab_site import validate_camera
from panda_deployment.perception.transforms import invert

CYAN, GOLD = (245, 220, 40), (55, 188, 255)


def read_plan(plan):
    with plan.open() as stream:
        return {int(r["trial"]): (int(r["base_x_mm"]), int(r["base_y_mm"])) for r in csv.DictReader(stream)}


def project(K, camera_base, points, height_mm):
    xyz = np.column_stack((points, np.full(len(points), height_mm))) / 1000
    uvz = (xyz @ camera_base[:3, :3].T + camera_base[:3, 3]) @ K.T
    if not np.isfinite(uvz).all() or np.any(uvz[:, 2] <= 0):
        raise ValueError("Check calibration and table height")
    return (uvz[:, :2] / uvz[:, 2:]).astype(np.float32)


def panel(image, zoom, title, instruction, detail, table_z_mm):
    cv2.drawMarker(zoom, (170, 170), GOLD, cv2.MARKER_CROSS, 24, 2)
    h, w = image.shape[:2]
    width = round(520*w/h)
    canvas = np.full((610, width+380, 3), (33, 25, 19), np.uint8)
    canvas[70:590, 12:12+width] = cv2.resize(image, (width, 520))
    canvas[70:410, width+26:width+366] = zoom
    cv2.putText(canvas, title, (18, 44), 0, .8, CYAN, 2, cv2.LINE_AA)
    for i, line in enumerate((instruction, detail,
                              f"Table Z {table_z_mm:g} mm", "P prev     N next     Q quit")):
        cv2.putText(canvas, line, (width+28, 450+i*40), 0, .62, (245,245,245), 1, cv2.LINE_AA)
    return canvas


def run(plan, window, render, description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--trial", type=int, choices=plan, required=True)
    parser.add_argument("--table-z-mm", type=float, default=0.)
    args = parser.parse_args()
    trial = args.trial
    local = ROOT / "configs/local"
    cal = yaml.safe_load((local / "calibration.yaml").read_text())
    opts = yaml.safe_load((local / "camera.yaml").read_text())["live"]["camera"]
    camera_base = invert(np.asarray(cal["T_base_camera"], float))
    if (cal.get("status") != "calibrated" or not str(cal.get("reference") or "").strip()
            or np.allclose(camera_base, np.eye(4)) or not cal.get("camera_frame")
            or cal["camera_frame"] != opts.get("frame_id")):
        raise ValueError("Verified calibration for this camera frame required")
    if opts.get("startup_hardware_reset") is True:
        opts.setdefault("reset_before_stream", True)
    camera = validate_camera(opts)
    try:
        camera.start()
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        while True:
            frame = camera.read(.5)
            if frame is None:
                raise RuntimeError("No current camera frame. Check L515 stream.")
            cv2.imshow(window, render(frame, camera_base, trial, plan[trial], args.table_z_mm))
            key = cv2.waitKey(1) & 255
            if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in b'nNpP':
                trial = min(max(plan), max(min(plan), trial + (1 if key in b'nN' else -1)))
    finally:
        camera.stop()
        cv2.destroyAllWindows()
