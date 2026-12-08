#!/usr/bin/env python3
"""Check installed Franky or decode libfranka echo_robot_state output."""

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))


from panda_deployment.franky_sdk import check_sdk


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
