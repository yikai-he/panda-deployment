"""Camera-only visual guide for the released R8 button. No ROS or robot commands."""
import cv2
import numpy as np

if __package__:
    from .placement_camera import ROOT, CYAN, panel, project, read_plan, run
else:
    from placement_camera import ROOT, CYAN, panel, project, read_plan, run

PLAN = ROOT / "configs/defaults/button_plan_20.csv"
WINDOW = "Button R8 | placement only"


def targets():
    return read_plan(PLAN)


def cap_outline(K, camera_base, xy, table_z_mm):
    # The upper face is 230 mm above the table, not the 220 mm cap center.
    corners = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * 32.5 + xy
    return project(K, camera_base, corners, table_z_mm + 230)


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
    title = f"BUTTON R8    /    Trial {trial:02d}    /    Base XY {xy[0]}, {xy[1]} mm"
    return panel(image, zoom, title, "Align released cap top", "65 x 65 mm    +X up, +Y left", table_z_mm)


if __name__ == "__main__":
    run(targets(), WINDOW, render, __doc__)
