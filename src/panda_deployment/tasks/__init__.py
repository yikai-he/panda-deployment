"""Task rules shared by both hosts. Keep imports independent of ROS, NumPy and SDKs."""
from . import button, hammer, push, reach, window

# One entry per wire ID. Tasks sharing the same geometry use the same module.
REGISTRY = {
    "reach": (reach, "panda-reach-lab"),
    "push_cube": (push, "panda-push-cube-lab"),
    "push_cuboid": (push, "panda-push-cuboid-lab-sim"),
    "button": (button, "panda-button-lab-r8-closed-x"),
    "window_open": (window, "panda-window-open-lab-sim-push-v3-jaw90"),
    "window_close": (window, "panda-window-close-lab-sim-push-v3-jaw90"),
    "hammer": (hammer, "panda-hammer-lab-real-v2-fix2-open-x"),
}


def registration_resolver(mesh_name):
    """Select a visual orientation check without importing vision on Opti."""
    if mesh_name == "hammer_body.obj":
        from .hammer.pose import resolve_registration
        return resolve_registration
    return None
