import sys
from importlib.machinery import EXTENSION_SUFFIXES

import pytest

from panda_deployment.perception import realsense_sdk


PACKAGE = "pyrealsense2"
NATIVE = f"{PACKAGE}.{PACKAGE}"


@pytest.fixture
def sdk_packages(tmp_path, monkeypatch):
    previous = {name: sys.modules.pop(name) for name in (PACKAGE, NATIVE) if name in sys.modules}
    monkeypatch.setattr(realsense_sdk, "_attempted_origin", None)

    def install(name, version, api_version=None):
        root = tmp_path / name
        package = root / PACKAGE
        package.mkdir(parents=True)
        native = package / f"{PACKAGE}{EXTENSION_SUFFIXES[0]}"
        native.touch()
        (package / "__init__.py").write_text(
            "import sys\n"
            "from types import ModuleType\n"
            f"native = ModuleType({NATIVE!r})\n"
            f"native.__file__ = {str(native)!r}\n"
            f"native.__version__ = {api_version or '.'.join(version.split('.')[:3])!r}\n"
            f"sys.modules[{NATIVE!r}] = native\n"
        )
        metadata = root / f"{PACKAGE}-{version}.dist-info"
        metadata.mkdir()
        (metadata / "METADATA").write_text(f"Name: {PACKAGE}\nVersion: {version}\n")
        return package

    try:
        yield install
    finally:
        for name in (PACKAGE, NATIVE):
            sys.modules.pop(name, None)
        sys.modules.update(previous)


def test_select_l515_before_import_without_exposing_venv(sdk_packages, monkeypatch):
    d455 = sdk_packages("conda", "2.56.5.9235")
    l515 = sdk_packages("l515-venv", "2.54.2.5684")
    monkeypatch.syspath_prepend(str(d455.parent))
    before = sys.path.copy()

    module, info = realsense_sdk.load_realsense_sdk(l515, "2.54.2.5684")
    assert module.__file__ == str(l515 / "__init__.py")
    assert info == {"module_path": module.__file__, "version": "2.54.2.5684",
                    "native_path": sys.modules[NATIVE].__file__, "python_abi": sys.implementation.cache_tag}
    assert sys.path == before
    assert realsense_sdk.load_realsense_sdk(l515, "2.54.2.5684")[0] is module
    with pytest.raises(RuntimeError, match="already loaded"):
        realsense_sdk.load_realsense_sdk(None, "2.56.5.9235")


def test_default_load_and_wrong_preloaded_sdk(sdk_packages, monkeypatch):
    d455 = sdk_packages("conda", "2.56.5.9235")
    l515 = sdk_packages("l515-venv", "2.54.2.5684")
    monkeypatch.syspath_prepend(str(d455.parent))
    imported = __import__(PACKAGE)

    with pytest.raises(RuntimeError, match="already loaded"):
        realsense_sdk.load_realsense_sdk(l515, "2.54.2.5684")
    module, info = realsense_sdk.load_realsense_sdk(None, None)
    assert imported is module
    assert info["version"] == "2.56.5.9235"
    assert info["module_path"] == str(d455 / "__init__.py")


@pytest.mark.parametrize("error", ["missing", "abi", "metadata", "native"])
def test_selected_sdk_validates_installation(sdk_packages, tmp_path, error):
    expected = "2.54.2.5684"
    if error == "missing":
        package = tmp_path / "missing"
        message = "package directory not found"
    elif error == "abi":
        package = sdk_packages("l515-venv", expected)
        (package / f"{PACKAGE}{EXTENSION_SUFFIXES[0]}").unlink()
        (package / f"{PACKAGE}.unmatched-abi.so").touch()
        message = "no native pyrealsense2 extension for this Python ABI"
    elif error == "metadata":
        package = sdk_packages("l515-venv", "2.56.5.9235")
        message = r"version 2\.56\.5\.9235 .* expected 2\.54\.2\.5684"
    else:
        package = sdk_packages("l515-venv", expected, api_version="2.56.5")
        message = "native version"
    with pytest.raises(RuntimeError, match=message):
        realsense_sdk.load_realsense_sdk(package, expected)
    assert (PACKAGE in sys.modules) == (error == "native")
