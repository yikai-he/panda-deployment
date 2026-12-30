"""Pinned Franky runtime, ABI checks and lazy brake binding. No robot connection."""
import hashlib
import importlib.util
import inspect
import os
import re
from pathlib import Path
import sys
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[2]
RUNTIME = ROOT / ".runtime" / "franky-091-review1"
BRAKE_EXTENSION = RUNTIME.parent / "_final_brake.so"
BRAKE_SHA256 = "5b14d28cf91e87055fbb797c4c1067e7e94e1418b0e845577571cbc365604c7f"
FILES = {
    "franky/__init__.py": "6295a37519088e4b9d8e914b27d24bb6229c39486260fab21ceb4bae43e28761",
    "franky/_franky.cpython-38-x86_64-linux-gnu.so": "6fcbf8ec48da554c85ad81a4a049f7a6dc285bfb7f3407572358b7fecac0a75d",
    "franky/motion.py": "5e1022a1c91b3b32375dc90b8c792c189c6507979d95956a8c58db9c0b7b2af8",
    "franky/reaction.py": "69523f07694ee251f63000c43f4481b558c28dd8f6567fb6509a5ca39052e34e",
    "franky/robot.py": "1825903a785022fdc384ea3916c1c782c15e348657f08420789d3d555f380cb1",
    "franky/robot_web_session.py": "cce4c0a831783db64ba8916bdd172e0707d645210c8b0d046a0d6cb64dc658a1",
    "libs/libPocoFoundation-c26869a6.so.31": "f8a47d04ce09a7bc10a19c685be757a811585290fff62e222576786ffa4b8bf9",
    "libs/libPocoNet-ac8eb170.so.31": "d7d24e4c036e64a0143e2d9ef4e26ad5b176aa0ad33963c2ad1703e6a1b06f75",
    "libs/libfranka-1b28511d.so.0.9.2": "86423fb3c07c9689ee4f29f043d0bd353b3d2a2058a42aab3fd3ec1d397a9227",
    "libs/libpcre-9513aab5.so.1.2.0": "02eda850e04931656d8af81f5171bff74d8bec1553d3d85c3d32d7fc5efe8864",
}


def verify_bytes(name, data):
    if hashlib.sha256(data).hexdigest() != FILES[name]:
        raise ValueError(f"Franky fingerprint mismatch: {name}")


def verify_tree(root):
    if root.resolve() != root or not root.is_dir():
        raise ValueError(f"Missing or redirected runtime: {root}")
    expected = set(FILES) | {"libs", "franky"}
    found = {str(p.relative_to(root)) for p in root.rglob("*")}
    if found != expected:
        raise ValueError(f"Unexpected runtime contents: {sorted(found ^ expected)}")
    for name in FILES:
        path = root / name
        if path.resolve() != path or not path.is_file():
            raise ValueError(f"Invalid runtime path: {path}")
        verify_bytes(name, path.read_bytes())


def prepare(archive, libraries):
    """Copy known files only. No package manager, overwrites, or environment changes."""
    parent = RUNTIME.parent
    if parent.resolve() != parent or RUNTIME.is_symlink() or RUNTIME.exists():
        raise ValueError("Refusing redirected or existing runtime")
    parent.mkdir(exist_ok=True, mode=0o700)
    with tempfile.TemporaryDirectory(dir=parent) as tmp, zipfile.ZipFile(archive) as z:
        stage = Path(tmp) / "stage"
        for name in FILES:
            if name.startswith("libs/"):
                data = (libraries / Path(name).name).read_bytes()
            else:
                data = z.read(name)
            verify_bytes(name, data)
            dst = stage / name
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.write_bytes(data)
        verify_tree(stage)
        stage.rename(RUNTIME)


def native_paths():
    paths = set()
    for line in Path("/proc/self/maps").read_text().splitlines():
        parts = line.split(maxsplit=5)
        if len(parts) != 6:
            continue
        path = Path(parts[5])
        if path.name.startswith(("_franky.", "libfranka", "libfranky", "libruckig", "libPoco")):
            paths.add(path)
        elif path.name.startswith("libpcre-9513aab5"):
            paths.add(path)
    return paths


def load_project_sdk():
    if sys.version_info[:2] != (3, 8) or sys.implementation.name != "cpython":
        raise ValueError("Project SDK requires CPython 3.8")
    if not sys.dont_write_bytecode or sys.pycache_prefix is not None:
        raise ValueError("Use python3 -B without a custom bytecode cache")
    if any(os.getenv(k) for k in ("LD_PRELOAD", "LD_AUDIT")):
        raise ValueError("Unexpected loader overrides")
    if any(n == "franky" or n.startswith("franky.") for n in sys.modules) or native_paths():
        raise ValueError("Franky or a conflicting native library already loaded")
    verify_tree(RUNTIME)
    entry = RUNTIME / "franky/__init__.py"
    spec = importlib.util.spec_from_file_location("franky", entry)
    module = importlib.util.module_from_spec(spec)
    sys.modules["franky"] = module
    try:
        spec.loader.exec_module(module)
        expected = {RUNTIME / name for name in FILES if ".so" in name}
        if native_paths() != expected:
            raise ValueError(f"Unexpected native SDK paths: {native_paths() ^ expected}")
        for name, imported in tuple(sys.modules.items()):
            if name == "franky" or name.startswith("franky."):
                if Path(imported.__file__).resolve() not in {RUNTIME / f for f in FILES}:
                    raise ValueError(f"Unexpected module origin: {name}")
        verify_tree(RUNTIME)
    except BaseException:
        for name in tuple(sys.modules):
            if name == "franky" or name.startswith("franky."):
                del sys.modules[name]
        raise
    return module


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


def install_brake(sdk, limits):
    """Load only after the verified SDK has registered its native types."""
    if (BRAKE_EXTENSION.resolve() != BRAKE_EXTENSION or not BRAKE_EXTENSION.is_file()
            or hashlib.sha256(BRAKE_EXTENSION.read_bytes()).hexdigest() != BRAKE_SHA256):
        raise RuntimeError("Missing or mismatched .runtime/_final_brake.so")
    spec = importlib.util.spec_from_file_location("_final_brake", BRAKE_EXTENSION)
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
