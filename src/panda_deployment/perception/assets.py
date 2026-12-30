"""Static Lab asset checks. No camera, vision backend or model imports."""
from functools import lru_cache
import hashlib
import json
from pathlib import Path

import yaml

from ..lab_tasks import ROOT, resolve_task


def task_resources(tasks, config_path, *, task_config=None):
    """Check every binding, reading shared CAD and model files once per invocation."""
    @lru_cache(maxsize=None)
    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()

    cfg = yaml.safe_load(Path(config_path).read_text())
    folder = ROOT / "configs/lab_cad"
    manifest = json.loads((folder / "manifest.json").read_text())
    registry = json.loads((ROOT / cfg["registry"]).read_text())["objects"] if "registry" in cfg else None
    bindings = {}
    for task in tasks:
        targets = {}
        for key in resolve_task(task, task_config)["observation_targets"]:
            spec = cfg["objects"][key]
            mesh = folder / f"{key}.obj"
            if digest(mesh) != manifest["objects"][key]["sha256"]:
                raise ValueError(f"Unexpected simulation geometry for {key}")
            if key == "hammer_body" and spec["class"] != "hammer_body":
                raise ValueError("Whole-hammer CAD requires a whole-hammer mask")
            checkpoint = ROOT / spec["checkpoint"]
            if registry is not None:
                record = registry[key]
                if (task not in record["tasks"] or record["class_id"] != 0
                        or record["class_name"] != spec["class"]
                        or record["cad_sha256"] != manifest["objects"][key]["sha256"]
                        or ROOT / record["cad"] != mesh):
                    raise ValueError(f"Registry mismatch for {task}/{key}")
                # Keep offline geometry checks usable on hosts without private weights.
                if checkpoint.is_file() and digest(checkpoint) != record["sha256"]:
                    raise ValueError(f"YOLO checksum mismatch for {key}")
            targets[key] = (mesh, checkpoint, spec["class"])
        bindings[task] = targets
    return cfg, bindings


def resources(task, config_path, *, task_config=None):
    cfg, bindings = task_resources((task,), config_path, task_config=task_config)
    return cfg, bindings[task]
