"""Wait for fresh, stable observations before resuming a stopped mission."""
import math


def correction_count(report):
    value = (report or {}).get('localisation_health', {}).get('accepted_corrections', 0)
    return value if isinstance(value, int) and not isinstance(value, bool) and value >= 0 else 0


class StoppedRecovery:
    def __init__(self, now, report, timeout_s=20.0, resume_corrections=3,
                 resume_stable_s=1.0, resume_position_tolerance_m=.25,
                 resume_heading_tolerance_rad=.2):
        if not math.isfinite(now):
            raise ValueError('Recovery time must be finite')
        for v in (timeout_s, resume_stable_s, resume_position_tolerance_m, resume_heading_tolerance_rad):
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
                raise ValueError('Recovery limits must be finite and positive')
        if isinstance(resume_corrections, bool) or not isinstance(resume_corrections, int) or resume_corrections < 2:
            raise ValueError('At least two distinct corrections are required')
        self.started = self.now = float(now)
        self.timeout = float(timeout_s)
        self.required = resume_corrections
        self.stable_seconds = resume_stable_s
        self.position_tolerance = resume_position_tolerance_m
        self.heading_tolerance = resume_heading_tolerance_rad
        self.initial_corrections = self.last_count = correction_count(report)
        self.last_stamp = self.started
        self.first_stable = None
        self.anchor = None
        self.streak = 0
        self.state = 'waiting_for_observations'
        self.reason = 'fresh_correction_required'

    def _reset_streak(self):
        self.first_stable = self.anchor = None
        self.streak = 0

    def update(self, now, report, reasons):
        if not math.isfinite(now) or now < self.now:
            raise ValueError('Recovery time must be finite and nondecreasing')
        self.now = float(now)
        if self.state in ('failed', 'ready_to_resume'):
            return self.describe()
        if now - self.started >= self.timeout:
            self.state, self.reason = 'failed', 'recovery_timeout'
            return self.describe()
        health = (report or {}).get('localisation_health', {})
        stamp = health.get('last_correction_time_s')
        count = correction_count(report)
        fresh = (isinstance(stamp, (int, float)) and not isinstance(stamp, bool)
                 and math.isfinite(stamp) and self.last_stamp < stamp <= now
                 and count > self.last_count)
        valid_scan = health.get('last_scan_status') == 'corrected'
        pose = (report or {}).get('pose') or {}
        position = [pose.get(k) for k in ('x_m', 'y_m', 'theta_rad')]
        valid_pose = all(isinstance(v, (int, float)) and not isinstance(v, bool)
                         and math.isfinite(v) for v in position)
        if reasons or not valid_scan or not valid_pose:
            self._reset_streak()
            self.state = 'waiting_for_observations'
            self.reason = ', '.join(reasons) if reasons else 'consistent_pose_and_scan_required'
            if fresh:
                self.last_count, self.last_stamp = count, stamp
            return self.describe()
        if not fresh:
            return self.describe()
        # A skipped batch of corrections cannot establish that every scan was good.
        if count != self.last_count + 1:
            self._reset_streak()
        self.last_count, self.last_stamp = count, stamp
        if self.anchor is not None:
            yaw = math.atan2(math.sin(position[2]-self.anchor[2]), math.cos(position[2]-self.anchor[2]))
            if (math.dist(position[:2], self.anchor[:2]) > self.position_tolerance
                    or abs(yaw) > self.heading_tolerance):
                self._reset_streak()
        if self.anchor is None:
            self.anchor, self.first_stable = position, stamp
        self.streak += 1
        self.state, self.reason = 'observations_restored', 'waiting_for_stable_corrections'
        if self.streak >= self.required and stamp - self.first_stable >= self.stable_seconds:
            self.state, self.reason = 'ready_to_resume', 'stable_corrections'
        return self.describe()

    def describe(self):
        return {'state': self.state, 'reason': self.reason,
                'started_time_s': self.started, 'elapsed_s': self.now - self.started,
                'timeout_s': self.timeout, 'initial_accepted_corrections': self.initial_corrections,
                'stable_corrections': self.streak,
                'stable_span_s': 0.0 if self.first_stable is None else self.last_stamp-self.first_stable,
                'required_corrections': self.required, 'required_stable_s': self.stable_seconds,
                'position_tolerance_m': self.position_tolerance,
                'heading_tolerance_rad': self.heading_tolerance}
