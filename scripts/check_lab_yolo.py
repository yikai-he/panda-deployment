"""Validate the seven task bindings and run local CPU segmentation on existing images."""
import argparse
import csv
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from panda_deployment.lab_tasks import ROOT, TASKS
from panda_deployment.perception.lab_pipeline import InstanceMask, resources
from panda_deployment.perception.segmenter import MaskValidationConfig
from panda_deployment.perception.sources import RecordedSequenceSource


def evaluate(key, name, model, cfg, workspace):
    data = workspace / "thesis-data-pipeline/data"
    conf = cfg["confidence"]
    iou = cfg["objects"][key].get("nms_iou", 0.70)
    adapter = InstanceMask(model, name, "cpu", conf, MaskValidationConfig(
        min_pixels=30, max_pixels=1_000_000, max_aspect_ratio=12, min_fill_ratio=0.08,
        min_valid_depth_fraction=0.35), nms_iou=iou)
    scores, counts = [], []
    if key == "cube":
        for frame in RecordedSequenceSource(data / "FoundationPose_test/task1_episode000"):
            counts.append(int(adapter.detect(frame) is not None))
    else:
        folder = data / name / (name + "_v1")
        for image in sorted((folder / "images/val").glob("*.png")):
            result = model.predict(str(image), device="cpu", conf=conf, iou=iou, imgsz=640,
                                   retina_masks=True, verbose=False)[0]
            counts.append(len(result.masks.data) if result.masks is not None else 0)
            if not counts[-1]:
                scores.append(0.)
                continue
            h, w = result.orig_shape
            label = folder / "labels/val" / (image.stem + ".txt")
            fields = label.read_text().split()
            if fields[0] != "0":
                raise ValueError(label)
            xy = np.array(fields[1:], float).reshape(-1, 2)
            polygon = np.rint(xy * [w, h]).astype(np.int32)
            gt = cv2.fillPoly(np.zeros((h, w), np.uint8), [polygon], 1).astype(bool)
            mask = result.masks.data[int(result.boxes.conf.argmax())].cpu().numpy() > 0.5
            scores.append(float((gt & mask).sum() / (gt | mask).sum()))
    if not counts:
        raise ValueError(f"No images for {name}")
    return dict(model=name, conf=conf, nms_iou=iou, frames=len(counts), missing=counts.count(0),
                single=counts.count(1), multiple=sum(n > 1 for n in counts),
                mean_top1_iou=round(float(np.mean(scores)), 5) if scores else None,
                mode="RGB-D mask checks" if key == "cube" else "RGB validation")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "configs/lab_perception.yaml")
    parser.add_argument("--workspace", type=Path, default=ROOT.parent)
    parser.add_argument("--csv", type=Path, help="New CSV for image results. Omit for file checks only.")
    args = parser.parse_args()
    bindings = {}
    for task in TASKS:
        cfg, targets = resources(task, args.config)
        if "registry" not in cfg:
            raise ValueError("A pinned registry is required")
        for key, (_, checkpoint, name) in targets.items():
            if not checkpoint.is_file():
                raise FileNotFoundError(checkpoint)
            bindings[key] = checkpoint, name
        print(task, *targets, "OK")
    if set(bindings) != set(cfg["objects"]):
        raise ValueError("Unbound YOLO model")
    if args.csv:
        from ultralytics import YOLO
        import torch
        torch.set_num_threads(min(4, torch.get_num_threads()))
        rows = []
        for key, (path, name) in bindings.items():
            row = evaluate(key, name, YOLO(str(path)), cfg, args.workspace)
            print(row, flush=True)
            rows.append(row)
        with args.csv.open("x", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()
