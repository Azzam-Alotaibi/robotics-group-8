"""Opt-in faster autonomous test settings within existing controller limits."""
from copy import deepcopy


def fast_test_settings(settings, *, factory=False):
    """Change travel speed only; preserve all sensing and acceptance settings."""
    selected = deepcopy(settings)
    linear, angular = (.35, .7) if factory else (.24, .6)
    for phase in ('exploration', 'inspection'):
        selected.setdefault(phase, {}).update(linear_speed_m_s=linear, angular_speed_rad_s=angular)
    return selected
