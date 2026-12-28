"""Per-frame Hammer setup measurements and bounded representative images."""
from collections import Counter
import json
from pathlib import Path

import numpy as np


def _draw(frame, mask, cloud, row, path):
    import cv2

    rgb = frame.rgb
    if mask is None or not mask.any():
        crop = rgb[:, :, ::-1]
    else:
        y, x = np.nonzero(mask)
        pad = max(12, int(max(np.ptp(x), np.ptp(y)) * .2))
        top, left = max(0, y.min()-pad), max(0, x.min()-pad)
        region = np.s_[top:y.max()+pad+1, left:x.max()+pad+1]
        crop = rgb[region][:, :, ::-1].copy()
        contours, _ = cv2.findContours(mask[region].astype('uint8'), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(crop, contours, -1, (0, 220, 255), 1)
    canvas = np.full((440, 960, 3), (36, 27, 21), np.uint8)

    def label(text, x, y, size=.52):
        cv2.putText(canvas, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, (240, 240, 240), 1, cv2.LINE_AA)

    def image(a, x):
        h, w = a.shape[:2]
        scale = min(300/h, 300/w)
        b = cv2.resize(a, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
        h, w = b.shape[:2]
        y = 206-h//2
        canvas[y:y+h, x-w//2:x-w//2+w] = b

    label(f"Nail disk   /   frame {frame.frame_number}   /   {row['result']}", 16, 29, .67)
    image(crop, 160)
    label("Segmentation outline", 65, 376)
    if cloud is not None:
        v, u, points, normal = cloud
        residual = (points-points.mean(axis=0)) @ normal * 1000
        # Signed orthogonal residuals, not raw camera-axis depth.
        colors = np.clip(residual / 2, -1, 1)
        heat = np.zeros_like(crop)
        heat[v-top, u-left] = 255 * np.column_stack((
            1-np.maximum(colors, 0), 1-np.abs(colors), 1+np.minimum(colors, 0)))
        image(heat, 480)
        label("Residual -2 / 0 / +2 mm", 380, 376)
        # Project onto the fitted tilt direction: plane becomes a line in this view.
        tangent = normal[1:]
        length = np.linalg.norm(tangent)
        direction = tangent/length if length > 1e-8 else np.array([1., 0.])
        centered = (points-points.mean(axis=0))*1000
        x = np.rint(800 + 3.5*(centered[:, 1:] @ direction)).astype(int)
        y = np.rint(206 - 16*centered[:, 0]).astype(int)
        cv2.line(canvas, (660,206), (940,206), (115,115,115))
        canvas[np.clip(y,60,352), np.clip(x,660,940)] = (245, 196, 82)
        dy = round(16*40*length/max(normal[0], .001))
        cv2.line(canvas, (660,206-dy), (940,206+dy), (0,210,255), 2)
        label("Base X (mm) vs tilt direction", 680, 376)
        label(f"Angle {row['angle_deg']:.2f} deg   |   Minor spread {row['minor_mm']:.2f} mm"
              f"   |   RMS {row['residual_rms_mm']:.2f} mm   |   Inliers {row['inliers']}", 16, 417, .59)
    else:
        label("No usable plane", 390, 196)
        label(str(row["error"])[:100], 16, 417)
    if not cv2.imwrite(str(path), canvas):
        raise OSError(f"Cannot save {path}")


class NailDiagnostics:
    def __init__(self, output):
        self.directory = Path(output) / "nail_diagnostics"
        self.saved = set()
        self.count = 0

    def record(self, frame, detection, fit, cloud, error):
        self.directory.mkdir(exist_ok=True)
        reasons = [key for key in ("insufficient_spread", "angle_exceeded") if fit.get(key)]
        result = "+".join(reasons) or ("accepted" if not error else
                                        "no_mask" if detection is None else "other_rejection")
        row = dict(frame=frame.frame_number, epoch=frame.stream_epoch, timestamp_ns=frame.timestamp_ns,
                   result=result, error=error, confidence=None if detection is None else float(detection.confidence),
                   **fit)
        with (self.directory / "fit.jsonl").open("a") as log:
            print(json.dumps(row, allow_nan=False), file=log)
        self.count += 1
        if result not in self.saved or self.count % 30 == 0:
            print("NAIL FIT", json.dumps(row), flush=True)
        if result not in self.saved:
            self.saved.add(result)
            mask = None if detection is None else detection.mask
            try:
                _draw(frame, mask, cloud, row, self.directory / f"{result}.png")
            except Exception as exc:
                # Visualization is optional and cannot change the measured pose.
                print(f"Nail visualization failed: {exc}", flush=True)


def summarize(directory):
    rows = [json.loads(line) for line in (directory / "fit.jsonl").read_text().splitlines()]
    fits = [r for r in rows if "angle_deg" in r]
    usable = [r for r in fits if not r["insufficient_spread"]]
    report = dict(frames=len(rows), outcomes=dict(Counter(r["result"] for r in rows)),
                  fitted=len(fits), adequate_spread=len(usable),
                  angle_exceeded_with_adequate_spread=sum(r["angle_exceeded"] for r in usable))
    # Descriptive counts only. Earlier filtering can already exclude tilted surfaces.
    if usable:
        report["angle_only_counts_deg"] = {
            str(limit): sum(r["angle_deg"] <= limit for r in usable) for limit in (3, 5, 6, 8, 10)
        }
    for key, group in (("angle_deg", usable), ("minor_mm", fits), ("residual_rms_mm", usable)):
        if group:
            report[key] = dict(zip(("p05", "median", "p95"),
                                   np.percentile([r[key] for r in group], [5, 50, 95]).round(4).tolist()))
    return report
