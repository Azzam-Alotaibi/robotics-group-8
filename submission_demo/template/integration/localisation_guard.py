"""Pause inspection on missing correction evidence or a broad pose belief."""
import math
from integration.localisation_recovery import StoppedRecovery

# In the last two the pipeline still reports the corrected filter pose; only
# the padded body overlaps cells the map does not know are free. Navigation's
# refuge handling deals with that, and a stopped robot can never clear it, so
# pausing there waits until the recovery timeout.
USABLE_CORRECTIONS = ('accepted', 'no_known_free_continuation', 'hold_exhausted_or_unknown')


class LocalisationGuard:
    def __init__(self, max_position_std_m=.5, max_heading_std_rad=.5, recovery_timeout_s=20.0,
                 resume_corrections=3, resume_stable_s=1.0,
                 resume_position_tolerance_m=.25, resume_heading_tolerance_rad=.2):
        for value in (max_position_std_m, max_heading_std_rad, recovery_timeout_s):
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or value <= 0):
                raise ValueError("Localisation uncertainty limits must be finite and positive")
        self.position_limit = max_position_std_m
        self.heading_limit = max_heading_std_rad
        self.recovery_timeout = recovery_timeout_s
        self.recovery_options = dict(resume_corrections=resume_corrections,
                                     resume_stable_s=resume_stable_s,
                                     resume_position_tolerance_m=resume_position_tolerance_m,
                                     resume_heading_tolerance_rad=resume_heading_tolerance_rad)
        # Validate the complete recovery configuration before any mission starts.
        StoppedRecovery(0, {}, self.recovery_timeout, **self.recovery_options)

    def reasons(self, report):
        if not report or report.get('mode') != 'localising':
            return ['localisation_unavailable']
        health = report.get('localisation_health', {})
        reasons = []
        correction = report.get('correction_guard')
        if correction is not None and correction.get('status') not in USABLE_CORRECTIONS:
            reasons.append('pose_correction_unavailable')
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

        Resume only after distinct corrections meet the stability checks.
        The transition step still requests zero motion and adds no samples.
        """
        if mission.state == 'paused_localisation':
            recovery = getattr(mission, '_localisation_recovery', None)
            if recovery is None:
                recovery = mission._localisation_recovery = StoppedRecovery(
                    recovery_time_s, report, self.recovery_timeout, **self.recovery_options)
            mission.localisation_recovery = recovery.update(recovery_time_s, report, self.reasons(report))
            if mission.localisation_recovery['state'] == 'ready_to_resume':
                pose = report['pose']
                mission.resume_after_localisation(recovery_time_s,
                    (pose['x_m'], pose['y_m'], pose['theta_rad']))
            if mission.localisation_recovery['state'] == 'failed':
                mission.reason = 'localisation_recovery_timeout'
            return 0.0, 0.0
        if mission.state not in ('inspecting', 'returning'):
            return 0.0, 0.0
        reasons = self.reasons(report)
        if reasons:
            mission._localisation_recovery = StoppedRecovery(recovery_time_s, report, self.recovery_timeout, **self.recovery_options)
            mission.localisation_recovery = mission._localisation_recovery.describe()
            mission._localisation_resume_state = mission.state
            mission.state = 'paused_localisation'
            mission.reason = 'localisation_unreliable: ' + ', '.join(reasons)
            mission.readings.clear()
            mission.reading_positions.clear()
            mission.arrived_since = None
            mission.reset_passage(retry=False)
            return 0.0, 0.0
        return mission.update(*args, **kwargs)
