"""Run each host's offline entry points in a fresh interpreter."""
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("entry,excluded", [
    ("""sys.path.insert(0, "src")
from panda_deployment.franky_motion import Limits
from panda_deployment.lab_tasks import CLOSED_OFFSET
for task in ("reach", "button"):
    assert Limits.lab_task(task).tcp_offset_ee_m == CLOSED_OFFSET""",
     ("numpy", "panda_deployment.policy")),
    ("""sys.path.insert(0, "src")
from panda_deployment.tasks import REGISTRY, registration_resolver
from panda_deployment.tasks.window import placement, first_prediction
assert REGISTRY["hammer"].rules.SCORED_XYZ == slice(11, 14)
assert registration_resolver("cube.obj") is None""",
     ("numpy", "panda_deployment.tasks.hammer.pose", "panda_deployment.tasks.hammer.nail",
      "panda_deployment.tasks.hammer.diagnostics")),
    ("""from scripts import lab_setup, panda_hardware_controller, panda_gripper_init
from scripts import controller_state_test, panda_cartesian_home, lab_session
assert set(lab_setup.inspect(role="controller").values()) == {"OK"}""",
     ("panda_deployment.perception.tracker", "panda_deployment.perception.segmenter",
      "panda_deployment.perception.foundationpose")),
    ("""from scripts import check_lab_yolo as check
check.task_resources(check.TASKS, check.ROOT / "configs/lab_perception.yaml")""",
     ("numpy", "panda_deployment.perception.lab_pipeline")),
    ("""from scripts import lab_task
assert lab_task.main("policy", ["--list"]) == 0""", ("numpy",)),
])
def test_offline_imports(entry, excluded):
    blocked = (*excluded, "maintenance", "legacy", "offline_experiments",
               "cv2", "torch", "trimesh", "ultralytics", "pyrealsense2", "franky", "rospy")
    code = f"""import sys
sys.path.insert(0, ".")
{entry}
unexpected = set({blocked!r}).intersection(sys.modules)
assert not unexpected, unexpected
"""
    subprocess.run([sys.executable, "-I", "-B", "-c", code], cwd=ROOT, check=True)


def test_perception_exports():
    from panda_deployment import perception
    from panda_deployment.perception import interfaces, tracker

    for name in perception.__all__:
        module = tracker if name in ("TrackerState", "PerceptionPipeline") else interfaces
        assert getattr(perception, name) is getattr(module, name)
    with pytest.raises(AttributeError):
        getattr(perception, "missing")


@pytest.mark.parametrize("name", [
    "panda_cartesian_move.py", "panda_first_move.py", "panda_motion_test.py",
    "panda_workspace_suite.py", "panda_workspace_test.py", "preview_cartesian_home.py",
    "start_live_policy.sh",
])
def test_compatibility_entry_points(name, tmp_path):
    folder = "legacy" if name.endswith(".sh") else "maintenance"
    command = ["bash"] if folder == "legacy" else [sys.executable, "-I", "-B"]
    canonical = ROOT / folder / name
    alias = ROOT / "scripts" / name
    assert alias.resolve(strict=True) == canonical

    def help_text(path):
        return subprocess.check_output([*command, str(path), "--help"], cwd=tmp_path, text=True)

    assert help_text(alias) == help_text(canonical)
