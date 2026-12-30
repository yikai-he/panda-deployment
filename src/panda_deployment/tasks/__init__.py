"""Task rules shared by both hosts. Keep imports independent of ROS, NumPy and SDKs."""
from dataclasses import dataclass
from types import ModuleType

from . import button, hammer, push, reach, window


@dataclass(frozen=True)
class TaskSpec:
    rules: ModuleType
    policy: str
    site_limits: bool
    hardware: bool = False
    dynamic_grip: bool = False
    restrict_fixed_tcp: bool = False


# Explicit wire IDs and hardware opt-in. A YAML override cannot enable execution.
REGISTRY = {
    "reach": TaskSpec(reach, "panda-reach-lab", site_limits=False, hardware=True),
    "push_cube": TaskSpec(push, "panda-push-cube-lab", site_limits=True),
    "push_cuboid": TaskSpec(push, "panda-push-cuboid-lab-sim",
                            site_limits=True, hardware=True, dynamic_grip=True),
    "button": TaskSpec(button, "panda-button-lab-r8-closed-x",
                       site_limits=True, hardware=True, restrict_fixed_tcp=True),
    "window_open": TaskSpec(window, "panda-window-open-lab-sim-push-v3-jaw90",
                            site_limits=True, hardware=True, dynamic_grip=True),
    "window_close": TaskSpec(window, "panda-window-close-lab-sim-push-v3-jaw90",
                             site_limits=True, hardware=True, dynamic_grip=True),
    "hammer": TaskSpec(hammer, "panda-hammer-lab-real-v2-fix2-open-x",
                       site_limits=True, hardware=True, dynamic_grip=True),
}


def registration_resolver(mesh_name):
    """Select a visual orientation check without importing vision on Opti."""
    if mesh_name == "hammer_body.obj":
        from .hammer.pose import resolve_registration
        return resolve_registration
    return None
