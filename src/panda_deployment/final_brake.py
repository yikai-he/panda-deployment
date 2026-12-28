"""Load the project brake only after the pinned Franky module has registered its types."""
import hashlib
import importlib.util

from .project_franky import RUNTIME

EXTENSION = RUNTIME.parent / "_final_brake.so"
SHA256 = "5b14d28cf91e87055fbb797c4c1067e7e94e1418b0e845577571cbc365604c7f"


def install(sdk, limits):
    if (EXTENSION.resolve() != EXTENSION or not EXTENSION.is_file()
            or hashlib.sha256(EXTENSION.read_bytes()).hexdigest() != SHA256):
        raise RuntimeError("Missing or mismatched .runtime/_final_brake.so")
    spec = importlib.util.spec_from_file_location("_final_brake", EXTENSION)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    sdk.FinalBrake = module.FinalBrake
    if not isinstance(make_brake(sdk, limits), sdk.CartesianPoseMotion):
        raise RuntimeError("Franky brake type mismatch")


def make_brake(sdk, limits):
    ee = (limits.workspace_min, limits.workspace_max)
    pads = [row[1:] for row in limits.pad_offsets_by_width_m or ()]
    if not pads and limits.tcp_offset_ee_m is not None:
        pads.append(limits.tcp_offset_ee_m)
    return sdk.FinalBrake(limits.dynamics.factors, ee, limits.tcp_workspace or ee, pads, limits.max_speed)
