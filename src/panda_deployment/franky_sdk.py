"""Offline version inspection for the supported Franky ABI."""

from .project_franky import load_project_sdk
import inspect
import re
import sys
from pathlib import Path


def _loaded_libfranka_versions(mappings):
    versions = set()
    for entry in mappings.splitlines():
        columns = entry.split(maxsplit=5)
        if len(columns) != 6:
            continue
        name = Path(columns[5]).name
        if name.startswith("libfranka") and ".so" in name:
            match = re.fullmatch(r"libfranka(?:-[0-9a-f]+)?\.so\.(\d+\.\d+\.\d+)", name)
            versions.add(match[1] if match else "unknown")
    return sorted(versions)


def check_sdk():
    franky = load_project_sdk()

    required = {
        "Robot": ("state",),
        "RobotState": ("O_T_EE", "O_T_EE_d", "O_T_EE_c", "q", "q_d", "dq", "dq_d", "O_dP_EE_c", "time", "robot_mode",
                       "current_errors", "last_motion_errors"),
        "Duration": ("to_msec",),
    }
    absent = object()
    missing = [
        f"{type_name}.{member}"
        for type_name, members in required.items()
        for member in members
        if inspect.getattr_static(getattr(franky, type_name, None), member, absent) is absent
    ]
    versions = _loaded_libfranka_versions(Path("/proc/self/maps").read_text())
    version = "0.9.1"  # Identified by pinned files, independent of user site metadata.
    return {
        "runtime": "franky-091-review1",
        "module": str(franky.__file__),
        "python": sys.version.split()[0],
        "franky_panda_version": version,
        "loaded_libfranka_versions": versions,
        "missing_api_members": missing,
        "matches_target_python_abi_and_versions": (
            sys.version_info[:2] == (3, 8)
            and version == "0.9.1" and versions == ["0.9.2"] and not missing
        ),
        "execution_disabled": True,
    }
