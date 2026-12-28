"""Export metric Lab-v3 visual primitives in observation frames, without PhysX."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[1]


def vertices(part):
    if len(part.size) == 3:
        corners = np.indices((2, 2, 2)).reshape(3, -1).T
        return (corners - 0.5) * part.size
    length, diameter = part.size
    angles = np.arange(64) * (2 * np.pi / 64)
    return np.array([(x, np.cos(a) * diameter / 2, np.sin(a) * diameter / 2)
                     for x in (-length / 2, length / 2) for a in angles])


def write_obj(path, parts, origin, rotation, front_color=None):
    lines = (["# Lab hammer, metres, red grip center at policy grasp origin"]
             if path.stem == "hammer_body" else ["# Lab-v3 simulation geometry, metres, task reference origin"])
    start = 1
    for part in parts:
        points = vertices(part) @ rotation(part.yaw).T + np.asarray(part.pos) - origin
        lines.append(f"# {part.name}")
        for point in points:
            color = front_color if front_color is not None and point[0] > 0 else part.color
            lines.append("v %.10f %.10f %.10f " % tuple(point) + " ".join(map(str, color)))
        hull = ConvexHull(points)
        for (i, j, k), plane in zip(hull.simplices, hull.equations):
            normal = np.cross(points[j] - points[i], points[k] - points[i])
            if normal @ plane[:3] < 0:
                j, k = k, j
            lines.append(f"f {start+i} {start+j} {start+k}")
        start += len(points)
    path.write_text("\n".join(lines) + "\n")


def export(training, output):
    sys.path.insert(0, str(training / "src"))
    from maniskill_parallel_rl.real_layout import Layout, rotation

    raw = (training / "configs/tasks.json").read_bytes()
    cfg = json.loads(raw)
    button = Layout("button", cfg)
    # Real marker is 50 mm tall. Leave the training contract unchanged.
    cfg["unconfirmed"]["window"]["mark"] = .050
    window = Layout("window_open", cfg)
    # The expert grasps at the body origin. Put the measured red band there
    # directly, so the CAD-to-policy transform stays identity in every pose.
    h = cfg["unconfirmed"]["hammer"]
    if not np.isclose(h["grip_y"] + h["grasp_shift"], 0.):
        raise ValueError("Review Hammer policy grasp origin before exporting")
    h["grip_y"] = 0.
    h["head_y"] = .075
    h["end_y"] = h["head_y"] + h["head_block"][1] / 2 - .190 + h["end_length"] / 2
    cfg["estimated"]["red_length"] = .048
    hammer = Layout("hammer", cfg)
    objects = {
        "cube": (Layout("reach", cfg).free, np.zeros(3)),
        "cuboid": (Layout("push_cuboid", cfg).free, np.zeros(3)),
        "button_cap": ([s for s in button.moving if s.name == "cap"], button.marker),
        "window_handle_marker": ([s for s in window.moving if s.name == "mark"], window.marker),
        "hammer_body": (hammer.free, np.zeros(3)),
        "nail_disk": ([s for s in hammer.moving if s.name == "disk"], hammer.marker),
    }
    output.mkdir(exist_ok=True, parents=True)
    metadata = {"tasks_sha256": hashlib.sha256(raw).hexdigest(), "units": "m", "objects": {}}
    for name, (parts, origin) in objects.items():
        if not parts:
            raise ValueError(f"Missing visual geometry for {name}")
        path = output / f"{name}.obj"
        # The simulator overlays a 0.1 mm green decal. Keep one closed solid.
        front = next(s.color for s in hammer.moving if s.name == "green") if name == "nail_disk" else None
        write_obj(path, parts, origin, rotation, front)
        metadata["objects"][name] = dict(parts=[p.name for p in parts],
                                         sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    (output / "manifest.json").write_text(json.dumps(metadata, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--training", type=Path, default=ROOT.parent / "maniskill-parallel-rl")
    parser.add_argument("--output", type=Path, default=ROOT / "configs/lab_cad")
    args = parser.parse_args()
    export(args.training, args.output)
