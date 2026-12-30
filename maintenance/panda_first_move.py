#!/usr/bin/env python3
"""Run the guarded first-motion diagnostic, limited to 2 mm along one base axis."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from maintenance.panda_cartesian_move import main as cartesian_main


def main(argv=None):
    return cartesian_main(argv, first_move=True)


if __name__ == "__main__":
    sys.exit(main())
