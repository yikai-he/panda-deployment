#!/usr/bin/env python3
"""Preview or deploy the two owned SAC Mock entry points to an existing Catkin workspace."""

import argparse
import ast
import difflib
import os
import stat
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
NAME = "panda_sac_controller_yikai"
MARKER = ("Managed by panda-deployment: " + NAME).encode()
OWNER_MARKERS = {b"# " + MARKER, b"<!-- " + MARKER + b" -->"}


def check_noetic(workspace):
    if sys.version_info[:2] != (3, 8):
        raise ValueError("use the Noetic system Python 3.8")
    devel = workspace / "devel_cb"
    prefixes = [Path(path).resolve() for path in os.environ.get("CMAKE_PREFIX_PATH", "").split(os.pathsep) if path]
    if (os.environ.get("ROS_DISTRO") != "noetic" or not (devel / "setup.bash").is_file()
            or devel.resolve() not in prefixes):
        raise ValueError("source the target workspace's devel_cb/setup.bash in Noetic")
    import roslaunch
    import rospy
    from std_msgs.msg import String

    if not callable(rospy.init_node) or not callable(roslaunch.RLException) or String._type != "std_msgs/String":
        raise ValueError("unexpected Noetic Python modules")


def existing_owned(path):
    try:
        info = path.lstat()
    except FileNotFoundError:
        return None
    if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid():
        raise ValueError("refusing to overwrite an unowned or non-regular file: {}".format(path))
    flags = os.O_RDONLY | os.O_NOFOLLOW
    with os.fdopen(os.open(path, flags), "rb") as stream:
        content = stream.read(16_385)
    if len(content) > 16_384 or not OWNER_MARKERS.intersection(content.splitlines()[:2]):
        raise ValueError("refusing to overwrite a file without the project marker: {}".format(path))
    return content


def plan(workspace):
    package = workspace / "src" / "teng_arduino"
    for path in (workspace / "src", package, package / "scripts", package / "launch"):
        if path.is_symlink() or not path.is_dir():
            raise ValueError("expected an existing real directory: {}".format(path))
    if not (package / "package.xml").is_file():
        raise ValueError("target Catkin package is missing package.xml")
    results = []
    for folder, suffix, mode in (("scripts", ".py", 0o755), ("launch", ".launch", 0o644)):
        file_name = NAME + suffix
        path = package / folder / file_name
        content = (PROJECT / folder / file_name).read_bytes()
        if suffix == ".py":
            ast.parse(content, filename=file_name, feature_version=(3, 8))
        else:
            ET.fromstring(content)
        results.append((path, content, mode, existing_owned(path)))
    return results


def install(path, content, mode, previous):
    if existing_owned(path) != previous:
        raise ValueError("destination changed after preview: {}".format(path))
    if previous is not None:
        backup_fd, backup = tempfile.mkstemp(prefix="." + path.name + ".backup-", dir=path.parent)
        with os.fdopen(backup_fd, "wb") as stream:
            stream.write(previous)
        print("Backup {}".format(backup))
    fd, temp = tempfile.mkstemp(prefix="." + path.name + ".new-", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(content)
            os.fchmod(stream.fileno(), mode)
        if previous is None:
            os.link(temp, path)
        elif existing_owned(path) == previous:
            os.replace(temp, path)
        else:
            raise ValueError("destination changed during deployment: {}".format(path))
    finally:
        if os.path.exists(temp):
            os.unlink(temp)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, required=True, help="existing Catkin workspace root")
    parser.add_argument("--apply", action="store_true", help="apply the previewed changes and back up owned files")
    args = parser.parse_args(argv)
    try:
        workspace = args.workspace.expanduser().resolve(strict=True)
        check_noetic(workspace)
        updates = []
        for path, content, mode, previous in plan(workspace):
            changed = previous != content or stat.S_IMODE(path.stat().st_mode) != mode
            print("{} {}".format("Deploy" if args.apply and changed else "Preview" if changed else "Current", path))
            if previous is not None and previous != content:
                print("".join(difflib.unified_diff(previous.decode().splitlines(True), content.decode().splitlines(True),
                                                  fromfile=path.name, tofile=path.name + " (repository)")), end="")
            if changed:
                updates.append((path, content, mode, previous))
        if args.apply:
            for path, *_ in updates:
                if not os.access(path.parent, os.W_OK | os.X_OK):
                    raise ValueError("destination directory is not writable: {}".format(path.parent))
            for entry in updates:
                install(*entry)
    except (ImportError, OSError, SyntaxError, ValueError, ET.ParseError) as exc:
        print("SAC Mock deployment: {}".format(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
