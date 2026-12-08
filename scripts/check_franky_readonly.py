#!/usr/bin/env python3
"""Check installed Franky or decode libfranka echo_robot_state output."""

import argparse
import importlib.metadata
import inspect
import json
import re
import sys
from dataclasses import asdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))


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
    import franky

    required = {
        "Robot": ("state",),
        "RobotState": ("O_T_EE", "q", "dq", "O_dP_EE_c", "time", "robot_mode",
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
    version = importlib.metadata.version("franky-panda")
    return {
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


def decode_echo(lines, output, *, require_complete=False):
    """Decode existing data; a complete upstream run emits 101 samples and Done."""
    from panda_deployment.franky_readonly import FrankyReadOnlyBackend, FrankyStateReadError

    raw = None
    backend = FrankyReadOnlyBackend(lambda: raw, source="libfranka_echo")
    count = 0
    done = False
    for line_no, line in enumerate(lines, start=1):
        line = line.strip()
        if not line:
            continue
        if done:
            raise ValueError(f"unexpected output after Done at line {line_no}")
        if line == "Done.":
            done = True
            continue
        try:
            raw = json.loads(line)
            sample = backend.read_state()
        except (ValueError, FrankyStateReadError) as exc:
            detail = exc.__cause__ or exc
            raise ValueError(f"invalid state at line {line_no}: {detail}") from exc
        print(json.dumps(asdict(sample), allow_nan=False), file=output)
        count += 1
    if not count:
        raise ValueError("no state samples received")
    if require_complete and (not done or count != 101):
        raise ValueError(f"incomplete echo run: {count}/101 samples, Done={done}")
    return count


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check-sdk", action="store_true", help="inspect the local install without connecting")
    mode.add_argument("--from-echo", metavar="FILE", help="decode a recording or '-' for stdin")
    parser.add_argument("--require-complete", action="store_true", help="require the stock echo sample count and Done")
    args = parser.parse_args(argv)
    if args.require_complete and args.from_echo is None:
        parser.error("--require-complete requires --from-echo")
    try:
        if args.check_sdk:
            report = check_sdk()
            print(json.dumps(report, indent=2))
            return 0 if report["matches_target_python_abi_and_versions"] else 1
        if args.from_echo == "-":
            decode_echo(sys.stdin, sys.stdout, require_complete=args.require_complete)
        else:
            with open(args.from_echo, encoding="utf-8") as capture:
                decode_echo(capture, sys.stdout, require_complete=args.require_complete)
        return 0
    except (ImportError, OSError, ValueError) as exc:
        print(f"check_franky_readonly: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
