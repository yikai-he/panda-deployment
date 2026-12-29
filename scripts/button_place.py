"""Camera-only visual guide for the released R8 button. No ROS or robot commands."""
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

PLAN = ROOT / "configs/defaults/button_plan_20.csv"
WINDOW = "Button R8 | placement only"
CYAN, GOLD = (245, 220, 40), (55, 188, 255)


def targets():
    with PLAN.open() as stream:
        return {int(r["trial"]): (int(r["base_x_mm"]), int(r["base_y_mm"])) for r in csv.DictReader(stream)}


def cap_outline(K, camera_base, xy, table_z_mm):
    # The upper face is 230 mm above the table, not the 220 mm cap center.
    corners = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * 32.5 + xy
    xyz = np.column_stack((corners, np.full(4, table_z_mm + 230))) / 1000
    uvz = (xyz @ camera_base[:3, :3].T + camera_base[:3, 3]) @ K.T
    if not np.isfinite(uvz).all() or np.any(uvz[:, 2] <= 0):
        raise ValueError("Check calibration and table height")
    return (uvz[:, :2] / uvz[:, 2:]).astype(np.float32)


def render(frame, camera_base, trial, xy, table_z_mm):
    image = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
    cap = cap_outline(frame.K, camera_base, xy, table_z_mm)
    if np.any(cap < 0) or np.any(cap >= image.shape[1::-1]):
        raise ValueError("Button top outside image. Check camera and calibration.")
    # Rectify the top plane with Base +X up, +Y left. 3 px/mm.
    box = np.float32([[72, 72], [267, 72], [267, 267], [72, 267]])
    zoom = cv2.warpPerspective(image, cv2.getPerspectiveTransform(cap, box), (340, 340))
    cv2.polylines(image, [np.rint(cap).astype(np.int32)], True, CYAN, 2, cv2.LINE_AA)
    cv2.rectangle(zoom, (72, 72), (267, 267), CYAN, 2)
    cv2.drawMarker(zoom, (170, 170), GOLD, cv2.MARKER_CROSS, 24, 2)
    h, w = image.shape[:2]
    width = round(520*w/h)
    canvas = np.full((610, width+380, 3), (33, 25, 19), np.uint8)
    canvas[70:590, 12:12+width] = cv2.resize(image, (width, 520))
    canvas[70:410, width+26:width+366] = zoom
    title = f"BUTTON R8    /    Trial {trial:02d}    /    Base XY {xy[0]}, {xy[1]} mm"
    cv2.putText(canvas, title, (18, 44), 0, .8, CYAN, 2, cv2.LINE_AA)
    for i, line in enumerate(("Align released cap top", "65 x 65 mm    +X up, +Y left",
                              f"Table Z {table_z_mm:g} mm", "P prev     N next     Q quit")):
        cv2.putText(canvas, line, (width+28, 450+i*40), 0, .62, (245,245,245), 1, cv2.LINE_AA)
    return canvas


def main():
    plan = targets()
    parser = argparse.ArgumentParser(description=__doc__)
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
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        while True:
            frame = camera.read(.5)
            if frame is None:
                raise RuntimeError("No current camera frame. Check L515 stream.")
            cv2.imshow(WINDOW, render(frame, camera_base, trial, plan[trial], args.table_z_mm))
            key = cv2.waitKey(1) & 255
            if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in b'nNpP':
                trial = min(max(plan), max(min(plan), trial + (1 if key in b'nN' else -1)))
    finally:
        camera.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
