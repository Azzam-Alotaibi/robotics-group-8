import json
import math
import random
from pathlib import Path

LIDAR_NOISE_LEVELS = {
    "none": 0.0,
    "low": 0.005,
    "medium": 0.01,
    "high": 0.02,
}

class LidarNoise:
    def __init__(self, level="none", seed=0):
        if level not in LIDAR_NOISE_LEVELS:
            raise ValueError(f"Unknown LiDAR noise level: {level}. Use one of {list(LIDAR_NOISE_LEVELS)}")
        self.level = level
        self.seed = seed
        self.k = LIDAR_NOISE_LEVELS[level]
        self.rng = random.Random(seed)  # fixed seed so runs can be repeated

    @classmethod
    def from_config(cls, path):
        config = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls(config.get("lidar_level", "none"), config.get("seed", 0) + 1)

    def apply(self, ranges):
        # add noise to each valid range.
        if self.k == 0.0:
            return ranges
        noisy = []
        for r in ranges:
            if r is None or not math.isfinite(r):
                noisy.append(r)
            else:
                noisy.append(max(0.0, r + self.rng.gauss(0.0, self.k * r)))
        return noisy