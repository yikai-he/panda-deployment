import sys

import pytest

pytest.register_assert_rewrite("helpers.hardware", "helpers.replay")
pytest_plugins = ("helpers.cartesian",)


@pytest.fixture
def reset_validator(tmp_path):
    """Run the actual subprocess protocol with synthetic validation responses."""
    path = tmp_path / "reset-validator"
    mode_file = tmp_path / "validator-mode"
    path.write_text(f"""#!{sys.executable}
import hashlib
import json
import sys
import time
from pathlib import Path

mode_path = Path(__file__).with_name("validator-mode")
mode = mode_path.read_text() if mode_path.exists() else "valid"
payload = sys.stdin.buffer.read()
request = json.loads(payload)
assert request["version"] == 1 and request["frame"] == "robot_base"
assert len(request["start"]["measured_joint_positions_rad"]) == 7
if mode == "slow":
    time.sleep(20)
if mode == "unavailable":
    sys.exit(1)
leg_count = len(request["segments"])
window = {{"ee_base_m": {{"min": [0, 0, 0], "max": [1, 1, 1]}},
          "joint_rad": {{"min": [-1] * 7, "max": [1] * 7}}}}
clearance = request["clearance_region_base_m"]
traverse = dict(window, ee_base_m={{"min": clearance["low"], "max": clearance["high"]}})
motion = [
    traverse if segment["from_commanded_base_m"][:2] != segment["target_ee_position_base_m"][:2]
    and mode != "outside-clearance" else window
    for segment in request["segments"]
]
print(json.dumps({{"valid": True, "joint_feasible": mode != "joint",
                  "tool_clear": mode != "tool", "collision_free": mode != "collision",
                  "request_sha256": hashlib.sha256(payload + (b"x" if mode == "stale" else b"")).hexdigest(),
                  "state_windows": [window] * (leg_count + (mode != "partial")),
                  "motion_windows": motion}}))
""")
    path.chmod(0o700)
    return path, mode_file
