"""Pause inspection on missing correction evidence or a broad pose belief."""
import math
from integration.localisation_recovery import StoppedRecovery


class LocalisationGuard:
    def __init__(self, max_position_std_m=.5, max_heading_std_rad=.5, recovery_timeout_s=20.0):
        for value in (max_position_std_m, max_heading_std_rad, recovery_timeout_s):
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or value <= 0):
                raise ValueError("Localisation uncertainty limits must be finite and positive")
        self.position_limit = max_position_std_m
        self.heading_limit = max_heading_std_rad
        self.recovery_timeout = recovery_timeout_s

    def reasons(self, report):
        if not report or report.get('mode') != 'localising':
            return ['localisation_unavailable']
        health = report.get('localisation_health', {})
        reasons = []
        if health.get('state') != 'tracking':
            reasons.extend(health.get('reasons') or ['awaiting_correction'])
        uncertainty = report.get('localisation_uncertainty') or {}
        for key, limit, reason in (
                ('position_std_m', self.position_limit, 'position_uncertain'),
                ('heading_circular_std_rad', self.heading_limit, 'heading_uncertain')):
            value = uncertainty.get(key)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or value < 0 or value >= limit):
                reasons.append(reason)
        return reasons

    def step(self, mission, report, *args, recovery_time_s, **kwargs):
        """Check before mission.update so unreliable poses cannot add samples.

        Paused missions stay paused even if later observations improve. This
        version requires cancellation or an explicit new N/B mission.
        """
        if mission.state == 'paused_localisation':
            recovery = getattr(mission, '_localisation_recovery', None)
            if recovery is None:
                recovery = mission._localisation_recovery = StoppedRecovery(
                    recovery_time_s, report, self.recovery_timeout)
            mission.localisation_recovery = recovery.update(recovery_time_s, report, self.reasons(report))
            if mission.localisation_recovery['state'] == 'failed':
                mission.reason = 'localisation_recovery_timeout'
            return 0.0, 0.0
        if mission.state not in ('inspecting', 'returning'):
            return 0.0, 0.0
        reasons = self.reasons(report)
        if reasons:
            mission._localisation_recovery = StoppedRecovery(recovery_time_s, report, self.recovery_timeout)
            mission.localisation_recovery = mission._localisation_recovery.describe()
            mission.state = 'paused_localisation'
            mission.reason = 'localisation_unreliable: ' + ', '.join(reasons)
            mission.readings.clear()
            mission.reading_positions.clear()
            mission.arrived_since = None
            mission.reset_passage(retry=False)
            return 0.0, 0.0
        return mission.update(*args, **kwargs)
