"""Diagnostic counters only; never authorise motion or claim pose accuracy."""
import math


class LocalisationHealth:
    def __init__(self, max_correction_age_s=3.0, max_uncorrected_distance_m=0.75,
                 max_uncorrected_scans=6):
        limits = (max_correction_age_s, max_uncorrected_distance_m)
        if any(isinstance(v, bool) or not isinstance(v, (int, float))
               or not math.isfinite(v) or v <= 0 for v in limits):
            raise ValueError("Health age and distance limits must be finite and positive")
        if (isinstance(max_uncorrected_scans, bool)
                or not isinstance(max_uncorrected_scans, int) or max_uncorrected_scans < 1):
            raise ValueError("Health scan limit must be a positive integer")
        self.max_age = float(max_correction_age_s)
        self.max_distance = float(max_uncorrected_distance_m)
        self.max_scans = max_uncorrected_scans
        self.started = None
        self.now = None
        self.last_correction = None
        self.last_attempt = None
        self.attempts = 0
        self.corrections = 0
        self.consecutive_uncorrected = 0
        self.distance = 0.0
        self.previous_odometry = None
        self.last_status = "awaiting_scan"
        self.used_beams = 0
        self.skipped_beams = 0

    def advance(self, odometry, now):
        """Count actual encoder path increments, including between grid updates."""
        if not math.isfinite(now) or (self.now is not None and now < self.now):
            raise ValueError("Health timestamps must be finite and nondecreasing")
        if len(odometry) != 3 or not all(math.isfinite(v) for v in odometry):
            raise ValueError("Health odometry must be a finite pose")
        if self.started is None:
            self.started = float(now)
        if self.previous_odometry is not None:
            self.distance += math.hypot(odometry[0] - self.previous_odometry[0],
                                        odometry[1] - self.previous_odometry[1])
        self.previous_odometry = tuple(odometry)
        self.now = float(now)

    def observe(self, update):
        """Call exactly once per correction attempt, not once per log sample."""
        if self.now is None:
            raise RuntimeError("Advance health time before recording a correction")
        self.attempts += 1
        self.last_attempt = self.now
        self.last_status = update["status"]
        self.used_beams = int(update.get("used_beams", 0))
        self.skipped_beams = int(update.get("skipped_beams", 0))
        if self.last_status == "corrected" and self.used_beams > 0:
            self.corrections += 1
            self.last_correction = self.now
            self.consecutive_uncorrected = 0
            self.distance = 0.0
        else:
            self.consecutive_uncorrected += 1

    def describe(self):
        # These thresholds detect missing correction evidence, not pose error.
        reference = self.last_correction if self.last_correction is not None else self.started
        age = None if reference is None else self.now - reference
        reasons = []
        if age is not None and age >= self.max_age:
            reasons.append("correction_timeout")
        if self.distance >= self.max_distance:
            reasons.append("uncorrected_travel")
        if self.consecutive_uncorrected >= self.max_scans:
            reasons.append("uncorrected_scan_streak")
        state = ("degraded" if reasons else
                 "awaiting_correction" if self.last_correction is None else "tracking")
        return {
            "state": state,
            "reasons": reasons,
            "uncorrected_duration_s": age,
            "uncorrected_travel_m": self.distance,
            "limits": {"max_correction_age_s": self.max_age,
                       "max_uncorrected_distance_m": self.max_distance,
                       "max_uncorrected_scans": self.max_scans},
            "last_scan_status": self.last_status,
            "correction_attempts": self.attempts,
            "accepted_corrections": self.corrections,
            "consecutive_uncorrected_scans": self.consecutive_uncorrected,
            "last_attempt_time_s": self.last_attempt,
            "last_correction_time_s": self.last_correction,
            "correction_age_s": (None if self.last_correction is None else
                                 self.now - self.last_correction),
            "distance_since_correction_m": (None if self.last_correction is None else self.distance),
            "used_beams": self.used_beams,
            "skipped_beams": self.skipped_beams,
        }
