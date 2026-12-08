"""Select one pyrealsense2 installation for the lifetime of the process."""

from __future__ import annotations

import sys
import threading
from importlib.machinery import EXTENSION_SUFFIXES, PathFinder
from importlib.metadata import distributions
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path


_PACKAGE = "pyrealsense2"
_import_lock = threading.Lock()
_attempted_origin: Path | None = None


def _origin(module) -> Path | None:
    filename = getattr(module, "__file__", None)
    return Path(filename).resolve() if filename else None


def _wheel_version(origin: Path) -> str | None:
    directory = origin.parent.parent if origin.name == "__init__.py" else origin.parent
    versions = [dist.version for dist in distributions(path=[str(directory)])
                if dist.metadata.get("Name", "").lower() == _PACKAGE]
    if len(versions) > 1:
        raise RuntimeError(f"multiple pyrealsense2 distributions at {directory}")
    return versions[0] if versions else None


def load_realsense_sdk(package_dir: Path | None, expected_version: str | None):
    """Import the package directly, without exposing a foreign site-packages directory."""
    global _attempted_origin
    with _import_lock:
        if _PACKAGE in sys.modules and sys.modules[_PACKAGE] is None:
            raise RuntimeError("the optional pyrealsense2 SDK is unavailable in the active Python environment")
        if package_dir is None:
            spec = PathFinder.find_spec(_PACKAGE)
        else:
            package_dir = package_dir.resolve()
            init_file = package_dir / "__init__.py"
            if not init_file.is_file():
                raise RuntimeError(f"pyrealsense2 package directory not found: {package_dir}")
            if not any((package_dir / f"{_PACKAGE}{suffix}").is_file() for suffix in EXTENSION_SUFFIXES):
                raise RuntimeError(f"no native pyrealsense2 extension for this Python ABI in {package_dir}")
            spec = spec_from_file_location(_PACKAGE, init_file, submodule_search_locations=[str(package_dir)])

        loaded = sys.modules.get(_PACKAGE)
        origin = Path(spec.origin).resolve() if spec is not None and spec.origin else None
        if loaded is not None and _origin(loaded) != origin:
            raise RuntimeError(f"pyrealsense2 is already loaded from {_origin(loaded)}; expected {origin}. "
                               "Start a fresh Python process to select another SDK.")
        if origin is None and (loaded is None or expected_version is not None):
            raise RuntimeError("the optional pyrealsense2 SDK is unavailable in the active Python environment")
        if _attempted_origin is not None and origin != _attempted_origin:
            raise RuntimeError("another pyrealsense2 SDK was selected in this process; start a fresh process")

        native_name = f"{_PACKAGE}.{_PACKAGE}"
        native = sys.modules.get(native_name)
        if native is not None and (loaded is None or origin is None or _origin(native) is None
                                   or _origin(native).parent != origin.parent):
            raise RuntimeError("a different pyrealsense2 native extension is already loaded; start a fresh process")
        version = _wheel_version(origin) if origin is not None else None
        if expected_version is not None and version != expected_version:
            raise RuntimeError(f"pyrealsense2 version {version or 'unknown'} at {origin}; expected {expected_version}")

        if loaded is None:
            if _attempted_origin is not None:
                raise RuntimeError("pyrealsense2 import was already attempted; start a fresh process")
            _attempted_origin = origin
            try:
                module = module_from_spec(spec)
                sys.modules[_PACKAGE] = module
                spec.loader.exec_module(module)
            except BaseException as exc:
                sys.modules.pop(_PACKAGE, None)
                if isinstance(exc, Exception):
                    raise RuntimeError(f"could not import pyrealsense2 at {origin} with this Python ABI: {exc}") from exc
                raise
            loaded = module

        native = sys.modules.get(native_name)
        native_origin = _origin(native)
        if native is not None and (native_origin is None or native_origin.parent != origin.parent):
            raise RuntimeError("loaded pyrealsense2 native extension is outside the selected package")
        if package_dir is not None and native_origin is None:
            raise RuntimeError(f"pyrealsense2 did not load a native extension from {package_dir}")
        api_version = getattr(native, "__version__", None) or getattr(loaded, "__version__", None)
        if version and api_version and api_version not in (version, ".".join(version.split(".")[:3])):
            raise RuntimeError(f"pyrealsense2 native version {api_version} does not match distribution {version}")
        _attempted_origin = origin
        return loaded, {"version": version or api_version, "module_path": str(origin) if origin else None,
                        "native_path": str(native_origin) if native_origin else None,
                        "python_abi": sys.implementation.cache_tag}
