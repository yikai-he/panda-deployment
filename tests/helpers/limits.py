"""Synthetic controller configurations."""
import json

from panda_deployment import franky_motion as fm
from panda_deployment.franky_motion import POSITION_FIELDS


def equal_positions(value):
    """Equal role values reproduce the frozen pre-migration test scenarios."""
    return dict.fromkeys(POSITION_FIELDS, value)


BASE = dict(workspace_min_base_m=[0]*3, workspace_max_base_m=[1]*3, position_limits=equal_positions(.02),
            existing_uniform_torque_threshold_nm=2, existing_uniform_force_threshold_n=3)
APPROVED = dict(max_speed_m_s=.010, max_acceleration_m_s2=.025, max_jerk_m_s3=.25)


def load(tmp_path, config, **options):
    path = tmp_path / "limits.json"
    path.write_text(json.dumps(config))
    return fm.Limits.load(path, **options)
