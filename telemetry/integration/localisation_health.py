"""Diagnostic counters only; never authorise motion or claim pose accuracy."""
import math


class LocalisationHealth:
    def __init__(self):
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
        if self.previous_odometry is not None and self.last_correction is not None:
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
        return {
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
