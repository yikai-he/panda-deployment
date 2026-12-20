"""Equal role values reproduce the frozen pre-migration test scenarios."""
from panda_deployment.franky_motion import POSITION_FIELDS


def equal_positions(value):
    return dict.fromkeys(POSITION_FIELDS, value)
