#!/usr/bin/env python3
"""Stage and inspect the project SDK without creating a robot or gripper."""
from pathlib import Path
import argparse
import json
import sys
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from panda_deployment.project_franky import prepare
from panda_deployment.franky_sdk import check_sdk


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prepare", type=Path, help="Local review ZIP. Never overwrites an existing runtime.")
    args = parser.parse_args()
    try:
        if args.prepare:
            prepare(args.prepare, Path.home() / ".local/lib/python3.8/site-packages/franky_panda.libs")
        report = check_sdk()
        print(json.dumps(report, indent=2))
        return 0 if report["matches_target_python_abi_and_versions"] else 1
    except (OSError, ValueError, ImportError, KeyError, zipfile.BadZipFile) as exc:
        print(f"Project SDK refused: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
