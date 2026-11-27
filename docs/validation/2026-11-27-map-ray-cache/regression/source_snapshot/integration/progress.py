"""Motion-based progress independent of map corrections and route metrics."""
import math


class MotionProgress:
    def __init__(self):
        self.anchor=None
        self.turn_extent=0.

    def observe(self,pose):
        pose=tuple(map(float,pose))
        if self.anchor is None:
            self.anchor=pose
            return False
        if math.dist(pose[:2],self.anchor[:2])>.04:
            self.anchor=pose
            self.turn_extent=0.
            return True
        extent=abs(math.atan2(math.sin(pose[2]-self.anchor[2]),
                              math.cos(pose[2]-self.anchor[2])))
        if extent>self.turn_extent+.12:
            self.turn_extent=extent
            return True
        return False
