#!/usr/bin/env python3
"""Run the system Noetic bridge between private IPC and SAC Mock topics."""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.sac_mock_bridge import run_bridge
from panda_deployment.sac_mock_ros import DEFAULT_NAMESPACE


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--state-dir", type=Path, required=True, help="private directory used by the Mock State Reader")
    parser.add_argument("--mock-namespace", default=DEFAULT_NAMESPACE)
    args = parser.parse_args(argv)
    try:
        import rospy
        from std_msgs.msg import String

        rospy.init_node("panda_sac_command_bridge", anonymous=True, disable_rosout=True, disable_rostime=True)
        run_bridge(rospy, String, args.state_dir, args.mock_namespace)
    except KeyboardInterrupt:
        return 0
    except (ImportError, OSError, RuntimeError, ValueError) as exc:
        print(f"SAC Mock command bridge: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
