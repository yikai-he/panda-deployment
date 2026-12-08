#!/usr/bin/env python3
# Managed by panda-deployment: panda_sac_controller_yikai
"""Load the repository's Mock-only ROS1 controller from a Catkin entry point."""

import os
import sys
from pathlib import Path


def main():
    project = Path(os.environ.get("PANDA_SAC_PROJECT") or Path(__file__).resolve().parents[1])
    source = project / "src"
    if not project.is_absolute() or not (source / "panda_deployment" / "sac_mock_ros.py").is_file():
        sys.exit("Set PANDA_SAC_PROJECT to the absolute panda-deployment checkout path.")
    sys.path.insert(0, str(source))
    from panda_deployment.sac_mock_ros import controller_main
    controller_main()


if __name__ == "__main__":
    main()
