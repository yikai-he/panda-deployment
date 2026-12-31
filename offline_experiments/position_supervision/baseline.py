"""Task-mode position slice. No driver, clock, publisher or command endpoint."""
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import yaml

from panda_deployment.action_adapter import ActionAdapter
from panda_deployment.control_protocol import RobotMeasurement
from offline_experiments.motion import check_motion_envelope, push_increment_m
from panda_deployment.franky_motion import check_motion_safety, check_translation

ROOT = Path(__file__).resolve().parents[2]
Q = (0., 0., 0., 1.)
RAW = NS(joint_contact=(0,)*7, joint_collision=(0,)*7,
         cartesian_contact=(0,)*6, cartesian_collision=(0,)*6)


def adapter(task):
    path = ROOT / 'legacy/configs' / f'policy_{task.lower()}_cube_ros_smoke.yaml'
    data = yaml.safe_load(path.read_text())
    offset = np.eye(4)
    offset[:3, 3] = data['robot_state']['tcp_offset_ee_m']
    return ActionAdapter(data['calibration']['T_policy_world_base'], ee_from_tcp=offset, policy_task=data['task'])


def candidate(ad, m, action_base, limits, hz):
    measurement = RobotMeasurement(1, m.tolist(), Q, (0.,)*7, (0.,)*7, None, None)
    world = ad.world_from_base[:3, :3] @ action_base
    push = ad.control.reference != 'measured'
    return ad.preview([*world, 0.], measurement=measurement, commanded_orientation=Q,
                      require_seed_in_bounds=push, allow_stationary=True,
                      max_increment_m=push_increment_m(limits, round(1e9/hz)) if push else None)


def supervision(task, m, c, origin, previous, velocity, limits):
    sample = NS(current_errors=(), robot_mode='Move' if previous is not None else 'Idle',
                ee_position_base_m=m, ee_quaternion_base_xyzw=Q,
                estimated_cartesian_velocity_base=NS(linear_m_s=velocity))
    try:
        check_motion_safety(sample, RAW, limits, active=previous is not None)
        if previous is None:
            if math.dist(m, origin) > limits.initial_displacement_limit_m:
                return 'tracking_error_limit'
        else:
            if task == 'Reach' and math.dist(m, c) > limits.tracking_error_limit_m:
                return 'tracking_error_limit'
            check_motion_envelope(sample, sample, previous, limits, stream=True)
    except (ValueError, RuntimeError) as exc:
        return str(exc).split(' (')[0]
    return ''


def admission(task, m, c, t, initial, limits):
    """Controller.submit order and public reason remapping, constant orientation."""
    try:
        if initial is not None and task == 'Push' and math.dist(initial, t) > limits.initial_displacement_limit_m:
            raise ValueError('target_step_limit')
        check_translation(tuple(m), tuple(c), tuple(t), limits, allow_zero=True,
                          authorized_start=tuple(initial) if task == 'Reach' and initial is not None else None)
    except ValueError as exc:
        reason = str(exc)
        if not limits.contains(t):
            reason = 'target_outside_workspace'
        elif math.dist(m, t) > limits.target_error_limit_m:
            reason = 'target_step_limit'
        return reason, str(exc)
    return '', ''


def advance(task, candidate, ad, c, last_move, final):
    if final and last_move is not None:
        return True
    if task == 'Reach':
        return math.dist(candidate.candidate_ee_target_base_m, c if last_move is None else last_move) > 1e-12
    return any(candidate.raw_action[:3]) and ad.target_world_m != candidate.accumulated_target_world_m
