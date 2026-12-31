"""Run each host's offline entry points in a fresh interpreter."""
import re
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("entry,excluded", [
    ("""sys.path.insert(0, "src")
from panda_deployment.robot_state import grant_message, poll_xyz_access
from panda_deployment.control_protocol import TaskProgress, episode_outcome
from panda_deployment.tasks.hammer import DescentScreen""",
     ("numpy", "panda_deployment.controller", "panda_deployment.franky_sdk", "panda_deployment.diagnostics")),
    ("""sys.path.insert(0, "src")
from panda_deployment.franky_motion import Limits
from panda_deployment.lab_tasks import CLOSED_OFFSET
for task in ("reach", "button"):
    assert Limits.lab_task(task).tcp_offset_ee_m == CLOSED_OFFSET""",
     ("numpy", "panda_deployment.action_adapter", "panda_deployment.lab_policy")),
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
    ("""from maintenance import check_lab_yolo as check
check.task_resources(check.TASKS, check.ROOT / "configs/lab_perception.yaml")""",
     ("numpy", "panda_deployment.perception.lab_pipeline")),
    ("""from scripts import lab_task
assert lab_task.main("policy", ["--list"]) == 0""", ("numpy",)),
])
def test_offline_imports(entry, excluded):
    blocked = (*excluded, "maintenance", "legacy", "offline_experiments",
               "cv2", "torch", "trimesh", "ultralytics", "pyrealsense2", "franky", "rospy")
    if entry.startswith("from maintenance "):
        blocked = tuple(name for name in blocked if name != "maintenance")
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
def test_canonical_entry_points(name, tmp_path):
    folder = "legacy" if name.endswith(".sh") else "maintenance"
    command = ["bash"] if folder == "legacy" else [sys.executable, "-I", "-B"]
    canonical = ROOT / folder / name
    assert name not in {p.name for p in (ROOT / "scripts").iterdir()}
    subprocess.run([*command, canonical, "--help"], cwd=tmp_path, check=True)


@pytest.mark.skipif(not (ROOT / ".git").exists(), reason="requires a Git checkout")
@pytest.mark.parametrize("daily", [False, True])
def test_lab_export(tmp_path, daily):
    options = ["--daily"] if daily else []
    archive = subprocess.check_output(["tools/package_lab.sh", *options, tmp_path], cwd=ROOT, text=True).strip()
    subprocess.run(["tar", "-xzf", ROOT / archive, "-C", tmp_path], check=True)
    package, = (path for path in tmp_path.iterdir() if path.is_dir())
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    assert (package / "LAB_COMMIT").read_text().strip() == commit
    for excluded in ("tests", "tools", "legacy", "offline_experiments", "configs/local", "configs/legacy"):
        assert not (package / excluded).exists()
    assert all(path.exists() for path in package.rglob("*") if path.is_symlink())
    assert len(list(package.glob("experts/*/best.pt"))) == 6
    assert package.name == f"panda-lab-{commit[:12]}" + ("-daily" if daily else "")
    maintenance = package / "maintenance"
    for path in ("episode_reset.py", "lab_calibrate.py", "button_place.py", "window_open_place.py",
                 "placement_camera.py", "placement/push_cuboid_placement.pdf", "placement/push_cuboid_placement.png"):
        assert (maintenance / path).is_file()
    for path in ("docs", "panda_motion_test.py", "preview_cartesian_home.py", "placement/hammer_placement.png"):
        assert (maintenance / path).exists() == (not daily)

    repo = "https://github.com/yikai-he/panda-deployment"
    readme = (package / "README.md").read_text()
    assert f"]({repo}/tree/{commit}/tools)" in readme
    assert f"]({repo}/blob/{commit}/tests/README.md)" in readme
    assert "](docs/GITHUB_SYNC.md#轻量部署包)" in readme
    for doc in package.rglob("*.md"):
        for link in re.findall(r"\]\(([^)#?\s]+)", doc.read_text()):
            if "://" not in link:
                assert (doc.parent / link).exists(), (doc, link)

    for command in (["lab"], ["panda_controller"], ["panda_reset", "--dry-run"]):
        subprocess.run(["./scripts/" + command[0], *command[1:], "--help"], cwd=package, check=True)
    subprocess.run([sys.executable, "-I", "-B", "maintenance/check_lab_yolo.py", "--help"],
                   cwd=package, check=True)
    code = """
import sys
sys.path.insert(0, "src")
from pathlib import Path
from panda_deployment.perception.lab_pipeline import resources
for expert in Path("experts").glob("*/best.pt"):
    _, targets = resources(expert.parent.name, Path("configs/lab_perception.yaml"))
    assert targets
assert "legacy" not in sys.modules
"""
    subprocess.run([sys.executable, "-I", "-B", "-c", code], cwd=package, check=True)
