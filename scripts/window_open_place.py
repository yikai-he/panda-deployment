"""Camera-only placement of the fully closed window. No ROS or robot commands."""
import cv2
import numpy as np

if __package__:
    from .placement_camera import ROOT, CYAN, GOLD, panel, project, read_plan, run
else:
    from placement_camera import ROOT, CYAN, GOLD, panel, project, read_plan, run

PLAN = ROOT / "configs/defaults/window_open_plan_20.csv"


def guide(K, camera_base, xy, table_z_mm):
    # CAD marker center Z 220 mm, top face 20.2 x 18.2 mm, height 50 mm.
    points = np.array([[10.1, 9.1], [10.1, -9.1], [-10.1, -9.1], [-10.1, 9.1],
                       [0, 0], [130, 0]]) + xy
    return project(K, camera_base, points, table_z_mm + 245)


def render(frame, camera_base, trial, xy, table_z_mm):
    image = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
    pts = guide(frame.K, camera_base, xy, table_z_mm)
    if np.any(pts < 0) or np.any(pts >= image.shape[1::-1]):
        raise ValueError("Window guide outside image. Check camera and calibration.")
    box = np.float32([[79, 69], [261, 69], [261, 271], [79, 271]])
    zoom = cv2.warpPerspective(image, cv2.getPerspectiveTransform(pts[:4], box), (340, 340))
    pixels = np.rint(pts).astype(np.int32)
    cv2.arrowedLine(image, tuple(pixels[4]), tuple(pixels[5]), GOLD, 2, cv2.LINE_AA)
    cv2.polylines(image, [pixels[:4]], True, CYAN, 1, cv2.LINE_AA)
    cv2.rectangle(zoom, (79, 69), (261, 271), CYAN, 2)
    title = f"WINDOW OPEN    /    Trial {trial:02d}    /    Closed XY {xy[0]}, {xy[1]} mm"
    return panel(image, zoom, title, "Align red marker TOP", "Arrow  +X  130 mm", table_z_mm)


if __name__ == "__main__":
    run(read_plan(PLAN), "Window Open | placement only", render, __doc__)
