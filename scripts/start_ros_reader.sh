#!/usr/bin/env bash
set -e -o pipefail

if [[ $# == 1 && $1 == --help ]]; then
    printf '%s\n' 'Usage: bash scripts/start_ros_reader.sh' \
        'Start the foreground read-only ROS1 Reader using configs/local/lab.env. Stop with Ctrl+C.'
    exit 0
fi

PROJECT=$(cd -P -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=scripts/lab_startup_common.sh
source "$PROJECT/scripts/lab_startup_common.sh"
[[ $# == 0 ]] || lab_error 'Unexpected arguments. Use --help.'
load_lab_config
require_absolute ROS_SETUP "${ROS_SETUP:-}"
[[ -r $ROS_SETUP && -f $ROS_SETUP ]] || lab_error "ROS Noetic setup file not found: $ROS_SETUP"
[[ -n ${ROS_MASTER_URI:-} && -n ${ROS_IP:-} ]] ||
    lab_error 'Set ROS_MASTER_URI and ROS_IP in configs/local/lab.env.'
[[ -x /usr/bin/python3 ]] || lab_error 'System Python is missing: /usr/bin/python3'

# Only pass the system environment and this launch's settings into ROS.
exec /usr/bin/env -i HOME="$HOME" USER="${USER:-}" LOGNAME="${LOGNAME:-}" \
    LANG="${LANG:-C.UTF-8}" PATH=/usr/bin:/bin PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 \
    /bin/bash -e -s -- "$PROJECT" "$ROS_SETUP" "$ROS_MASTER_URI" "$ROS_IP" \
    "${ROS_STATE_DIR:-}" "${ROS_STATE_TOPIC:-/robot_cur_pose}" <<'ROS_LAUNCH'
LAB_LAUNCHER=start_ros_reader.sh
PROJECT=$1
lab_ros_setup=$2
lab_master_uri=$3
lab_ros_ip=$4
ROS_STATE_DIR=$5
state_topic=$6
set --
# shellcheck source=scripts/lab_startup_common.sh
source "$PROJECT/scripts/lab_startup_common.sh"
cd -- "$PROJECT"
# shellcheck source=/dev/null
source "$lab_ros_setup" || lab_error "Could not initialize ROS Noetic: $lab_ros_setup"
export ROS_MASTER_URI="$lab_master_uri" ROS_IP="$lab_ros_ip"
unset ROS_HOSTNAME

if /usr/bin/timeout --foreground 8s /usr/bin/python3 - "$PROJECT/src" "$state_topic" <<'PY'
import os
import sys

try:
    import rospy
    import rosgraph
    from std_msgs import msg
except ImportError as exc:
    sys.exit(f"ROS Noetic imports failed in /usr/bin/python3: {exc}")

sys.path.insert(0, sys.argv[1])
from panda_deployment.robot_state import TOPIC_TYPES

topic = sys.argv[2]
expected = TOPIC_TYPES.get(topic)
if expected is None:
    sys.exit(f"Unsupported ROS_STATE_TOPIC: {topic}")
if not hasattr(msg, expected.rsplit("/", 1)[1]):
    sys.exit(f"ROS Noetic message type unavailable: {expected}")

try:
    published = dict(rosgraph.Master("/panda_deployment_preflight").getPublishedTopics(""))
except Exception as exc:
    sys.exit(f"Cannot reach ROS Master at {os.environ['ROS_MASTER_URI']}: {exc}")

actual = published.get(topic)
if actual != expected:
    sys.exit(f"Expected a publisher on {topic} with type {expected}; "
             f"found {actual or 'no publisher'}.")
PY
then
    prepare_state_directory create
    export ROS_LOG_DIR="$ROS_STATE_DIR/ros-log"
    exec /usr/bin/python3 -u scripts/ros_state_reader.py --state-dir "$ROS_STATE_DIR" --topic "$state_topic"
else
    status=$?
    if [[ $status == 124 ]]; then
        lab_error "ROS preflight timed out checking $ROS_MASTER_URI."
    fi
    exit "$status"
fi
ROS_LAUNCH
