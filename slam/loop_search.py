"""Find a loop closure after the estimate has drifted past the usual 0.8 m window."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from .geometry import transform
from .matching import Match, icp


@dataclass
class LoopSearch:
    # The window grows with the distance driven since the last loop closure,
    # because drift does too. It never shrinks below the old 0.8 m.
    radius_m: float = 0.8
    growth: float = 0.01
    max_radius_m: float = 2.5
    max_candidates: int = 6
    # Coarse start points for ICP, which only converges from about 0.5 m away.
    seed_step_m: float = 0.4
    seeds: int = 3
    min_seed_score: float = 0.5
    # Two good matches that disagree mean a repeated layout, so take neither.
    agreement_m: float = 0.3

    def __post_init__(self):
        values = (self.radius_m, self.growth, self.max_radius_m, self.seed_step_m,
                  self.min_seed_score, self.agreement_m)
        if (not np.isfinite(values).all() or self.radius_m <= 0 or self.growth < 0
                or self.max_radius_m < self.radius_m or self.seed_step_m <= 0
                or not 0 < self.min_seed_score <= 1 or self.agreement_m <= 0
                or self.max_candidates < 1 or self.seeds < 1):
            raise ValueError('Invalid loop search settings')

    def radius(self, travel_since_loop):
        return min(self.max_radius_m, self.radius_m + self.growth * max(0.0, travel_since_loop))

    def seed_offsets(self, radius):
        steps = np.arange(-radius, radius + 1e-9, self.seed_step_m)
        grid = np.array([(x, y) for x in steps for y in steps if np.hypot(x, y) <= radius])
        return grid if len(grid) else np.zeros((1, 2))

    def match(self, source, target, initial, radius, **icp_settings):
        """Best ICP match from the most promising start points, or a rejected one."""
        initial = np.asarray(initial, dtype=float)
        tree = cKDTree(target)
        scored = []
        for offset in self.seed_offsets(radius):
            seed = initial.copy()
            seed[:2] += offset
            distances, _ = tree.query(transform(source, seed))
            scored.append((float(np.mean(distances < 0.15)), seed))
        scored.sort(key=lambda item: -item[0])
        starts = [seed for score, seed in scored[:self.seeds] if score >= self.min_seed_score]
        if not starts:
            return Match(initial, False, float('inf'), 0.0, 'no_seed')
        matches = [icp(source, target, seed, **icp_settings) for seed in starts]
        accepted = [m for m in matches if m.accepted]
        if not accepted:
            return min(matches, key=lambda m: m.rmse)
        best = min(accepted, key=lambda m: m.rmse)
        if any(np.linalg.norm(m.pose[:2] - best.pose[:2]) > self.agreement_m for m in accepted):
            return Match(best.pose, False, best.rmse, best.overlap, 'ambiguous')
        return best
