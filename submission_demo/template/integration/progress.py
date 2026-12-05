"""Motion-based progress independent of map corrections and route metrics."""
import math


class MotionProgress:
    def __init__(self):
        self.anchor=None
        self.turn_extent=0.
        self.min_turn = self.max_turn = 0.

    def observe(self,pose):
        pose=tuple(map(float,pose))
        if self.anchor is None:
            self.anchor=pose
            return False
        if math.dist(pose[:2],self.anchor[:2])>.04:
            self.anchor=pose
            self.turn_extent=0.
            self.min_turn = self.max_turn = 0.
            return True
        turn = math.remainder(pose[2] - self.anchor[2], 2 * math.pi)
        self.min_turn = min(self.min_turn, turn)
        self.max_turn = max(self.max_turn, turn)
        # Opposite headings span at most pi. Repeated turns inside the
        # observed arc cannot keep extending the progress deadline.
        extent = min(math.pi, self.max_turn - self.min_turn)
        if extent>self.turn_extent+.12:
            self.turn_extent=extent
            return True
        return False
