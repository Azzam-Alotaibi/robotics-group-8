"""Bounded observation recovery while inspection remains stopped."""
import math


def correction_count(report):
    value = (report or {}).get('localisation_health', {}).get('accepted_corrections', 0)
    return value if isinstance(value, int) and not isinstance(value, bool) and value >= 0 else 0


class StoppedRecovery:
    def __init__(self, now, report, timeout_s=20.0):
        if not math.isfinite(now) or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError('Recovery time and positive timeout must be finite')
        self.started = self.now = float(now)
        self.timeout = float(timeout_s)
        self.initial_corrections = correction_count(report)
        self.state = 'waiting_for_observations'
        self.reason = 'fresh_correction_required'

    def update(self, now, report, reasons):
        if not math.isfinite(now) or now < self.now:
            raise ValueError('Recovery time must be finite and nondecreasing')
        self.now = float(now)
        if self.state == 'failed':
            return self.describe()
        health = (report or {}).get('localisation_health', {})
        stamp = health.get('last_correction_time_s')
        fresh = (isinstance(stamp, (int, float)) and not isinstance(stamp, bool)
                 and math.isfinite(stamp) and self.started < stamp <= now
                 and correction_count(report) > self.initial_corrections)
        # The first recovery must occur before the deadline. Once observations
        # return, the pause stays latched; renewed failure cannot reset the timer.
        expired = now - self.started >= self.timeout
        if expired and self.state != 'observations_restored':
            self.state, self.reason = 'failed', 'recovery_timeout'
        elif not reasons and fresh:
            self.state, self.reason = 'observations_restored', 'fresh_correction_accepted'
        elif expired:
            self.state, self.reason = 'failed', 'recovery_timeout'
        else:
            self.state = 'waiting_for_observations'
            self.reason = ', '.join(reasons) if reasons else 'fresh_correction_required'
        return self.describe()

    def describe(self):
        return {'state': self.state, 'reason': self.reason,
                'started_time_s': self.started, 'elapsed_s': self.now - self.started,
                'timeout_s': self.timeout, 'initial_accepted_corrections': self.initial_corrections}
