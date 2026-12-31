"""Synthetic RGB-D frames, poses, state snapshots and policy inputs."""
import json
from pathlib import Path

import numpy as np

from panda_deployment.lab_tasks import DYNAMIC_TASKS, load_task
from panda_deployment.lab_policy import LabPolicy
from panda_deployment.perception.interfaces import ObjectPoseEstimate, RGBDFrame, TrackingStatus
from scripts import lab_perception as cli

TEMPLATE = Path(__file__).resolve().parents[2] / "legacy" / "configs" / "policy_push_cube_smoke.yaml"


def T(x=0):
    t = np.eye(4)
    t[:3, 3] = [x, 0, 1]
    return t


CAL = dict(status="calibrated", reference="synthetic", camera_frame="camera", T_base_camera=T(0.1).tolist())
GOAL = [0.2, 0.4, 0.6]


def frame(n=0):
    return RGBDFrame(np.zeros((10, 10, 3), np.uint8), np.ones((10, 10), np.float32),
                     np.eye(3), n, n * 125000000, "camera")


def poses(task, n=0):
    return {key: ObjectPoseEstimate(key, frame(n).timestamp_ns, "camera", T(i + n), True,
                                    TrackingStatus.TRACKED, n)
            for i, key in enumerate(load_task(task)["observation_targets"])}


def state(stamp, x=.4, width=0., session="first"):
    return dict(reader_session_id=session, controller_session_id="controller",
                robot_state_receive_monotonic_ns=stamp, failure_code=None,
                gripper_opening_ratio=width / .085, gripper_width_m=width,
                ee_position_base_m=[x,0,.2], tcp_position_base_m=[x,0,.1],
                ee_quaternion_base_xyzw=[0,0,0,1])


def session(tmp_path, task="reach"):
    (tmp_path / "site").write_text(json.dumps(CAL))
    (tmp_path / "ep").write_text(json.dumps(dict(task=task, goal_world_m=GOAL, ipc_directory="ipc",
        tcp_offset_ee_m=None if task in DYNAMIC_TASKS else [0,0,-.07],
        pad_offsets_by_width_m=[[0,0,0,-.07], [.08,0,0,-.05]])))
    return cli.Decisions(task, tmp_path / "ep", tmp_path / "site", None, preview=LabPolicy(task, mock=True))


def pair(number=1, *, x=0.1, status=TrackingStatus.TRACKED, epoch=0):
    frame = RGBDFrame(np.zeros((10, 10, 3), np.uint8), np.ones((10, 10), np.float32),
                      np.eye(3), number, number * 100, "camera_color_optical_frame", stream_epoch=epoch)
    T = np.eye(4)
    T[:3, 3] = [x, 0.2, 1.0]
    valid = status not in {TrackingStatus.DETECTION_FAILED, TrackingStatus.TRACKING_FAILED}
    pose = ObjectPoseEstimate("red_cube", frame.timestamp_ns, frame.frame_id,
                              T if valid else None, valid, status, number)
    return frame, pose
