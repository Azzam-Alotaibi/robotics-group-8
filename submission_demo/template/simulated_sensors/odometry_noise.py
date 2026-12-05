# Noise std = k * sqrt(distance), so the total error does not depend on the time step.

import json
import math
import random
import warnings
from pathlib import Path

NOISE_LEVELS = {
    "none": 0.0,
    "low": 0.01,
    "medium": 0.03,
    "high": 0.05,
}

class OdometryNoise:
    def __init__(self, level="none", seed=0):
        if level not in NOISE_LEVELS:
            raise ValueError(f"Unknown noise level: {level}. Use one of {list(NOISE_LEVELS)}")
        self.level = level
        self.seed = seed
        self.k = NOISE_LEVELS[level]
        self.rng = random.Random(seed)  

    @classmethod
    def from_config(cls, path):
        """Read the level and seed from a JSON file such as config/noise.json."""
        config = json.loads(Path(path).read_text(encoding="utf-8"))
        if 'level' in config and 'odometry_level' not in config:
            warnings.warn('Legacy noise key level; use odometry_level instead.', FutureWarning)
        return cls(config.get("odometry_level", config.get("level", "none")), config.get("seed", 0))

    def apply(self, d_left, d_right):
        """Return noisy wheel distances (m) for one time step."""
        if self.k == 0.0:
            return d_left, d_right
        noisy_left = d_left + self.rng.gauss(0.0, self.k * math.sqrt(abs(d_left)))
        noisy_right = d_right + self.rng.gauss(0.0, self.k * math.sqrt(abs(d_right)))
        return noisy_left, noisy_right
