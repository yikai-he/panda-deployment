#!/usr/bin/env python3
"""Serve on a local ROS1 master or submit one supervised absolute Panda target."""

import argparse
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.franky_backend import FrankyRobotBackend
from panda_deployment.franky_motion import Limits
from panda_deployment.panda_hardware_ros import (
    ARM, check_names, require_loopback, run_controller, send_target,
)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    serve = modes.add_parser("serve")
    serve.add_argument("--limits", required=True, type=Path)
    serve.add_argument("--confirm-fci-and-collision-settings", action="store_true", required=True)
    send = modes.add_parser("send")
    send.add_argument("--target-base-m", type=float, nargs=3, required=True, metavar="M")
    send.add_argument("--arm", action="store_true", help="explicitly request one arm after ROS is ready")
    args = parser.parse_args(argv)
    try:
        require_loopback()
        import rospy
        from std_msgs.msg import String

        rospy.init_node("panda_hardware_controller" if args.mode == "serve" else "panda_manual_target",
                        argv=[sys.argv[0]], anonymous=args.mode == "send",
                        disable_rosout=True, disable_rostime=True)
        if args.mode == "serve":
            from std_srvs.srv import Trigger, TriggerResponse

            check_names(rospy)
            limits = Limits.load(args.limits)
            backend = FrankyRobotBackend.connect(limits, os.environ.get("PANDA_ROBOT_ADDRESS"),
                                                 confirmed=args.confirm_fci_and_collision_settings)
            run_controller(rospy, String, Trigger, TriggerResponse, backend)
        else:
            request_arm = None
            if args.arm:
                from std_srvs.srv import Trigger

                rospy.wait_for_service(ARM, timeout=3)
                request_arm = rospy.ServiceProxy(ARM, Trigger)
            command = send_target(rospy, String, args.target_base_m, request_arm=request_arm)
            print(f"Submitted {command.session_id}/{command.sequence}; see /panda_hardware/receipt and /panda_hardware/result")
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"panda_hardware_controller: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
