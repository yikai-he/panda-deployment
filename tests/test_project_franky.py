import hashlib
import sys
import zipfile

import pytest

from panda_deployment import project_franky as sdk


@pytest.fixture
def package(tmp_path, monkeypatch):
    libs = tmp_path / "site"
    libs.mkdir()
    (libs / "lib.so").write_bytes(b"native")
    bundle = tmp_path / "bundle.zip"
    with zipfile.ZipFile(bundle, "x") as z:
        z.writestr("franky/__init__.py", b"review")
    files = {"libs/lib.so": b"native", "franky/__init__.py": b"review"}
    monkeypatch.setattr(sdk, "RUNTIME", tmp_path / ".runtime/review")
    monkeypatch.setattr(sdk, "FILES", {k: hashlib.sha256(v).hexdigest() for k,v in files.items()})
    return bundle, libs


def test_private_copy_no_overwrite(package):
    sdk.prepare(*package)
    sdk.verify_tree(sdk.RUNTIME)
    with pytest.raises(ValueError, match="existing"):
        sdk.prepare(*package)
    (package[1] / "lib.so").write_bytes(b"changed")
    sdk.verify_tree(sdk.RUNTIME)


def test_wrong_site_library_does_not_publish(package):
    (package[1] / "lib.so").write_bytes(b"wrong")
    with pytest.raises(ValueError, match="fingerprint"):
        sdk.prepare(*package)
    assert not sdk.RUNTIME.exists()


@pytest.mark.parametrize("fault", ["missing", "extra", "modified", "redirected"])
def test_verify_tree_rejects_changes(package, fault):
    sdk.prepare(*package)
    dest = sdk.RUNTIME / "libs/lib.so"
    if fault == "extra":
        (sdk.RUNTIME / "franky/__pycache__").mkdir()
    elif fault == "modified":
        dest.write_bytes(b"modified")
    else:
        dest.unlink()
        if fault == "redirected":
            dest.symlink_to(package[1] / "lib.so")
    with pytest.raises(ValueError):
        sdk.verify_tree(sdk.RUNTIME)


def test_preloaded_franky_rejected(monkeypatch):
    monkeypatch.setattr(sys, "version_info", (3, 8))
    monkeypatch.setattr(sys, "dont_write_bytecode", True)
    monkeypatch.setitem(sys.modules, "franky", object())
    with pytest.raises(ValueError, match="already loaded"):
        sdk.load_project_sdk()


def test_final_brake_rejects_missing_or_replaced_extension(tmp_path, monkeypatch):
    from panda_deployment import final_brake

    path = tmp_path / "_final_brake.so"
    monkeypatch.setattr(final_brake, "EXTENSION", path)
    for payload in (None, b"wrong version"):
        if payload is not None:
            path.write_bytes(payload)
        with pytest.raises(RuntimeError, match="mismatched"):
            final_brake.install(None, None)


def test_opti_brake_package_matches_controller():
    from panda_deployment.final_brake import SHA256

    with zipfile.ZipFile(sdk.ROOT / "native/final_brake/opti.zip") as package:
        assert hashlib.sha256(package.read("_final_brake.so")).hexdigest() == SHA256
