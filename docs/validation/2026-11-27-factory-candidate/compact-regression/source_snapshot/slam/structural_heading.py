"""Optional rectilinear-wall heading reference learned from measured scans.

No floor plan, world heading, marker coordinates or simulator pose is read.
This explicitly assumes long walls share one pair of orthogonal directions.
It is a local heading aid for structured interiors, not global relocalisation.
"""
import math
import numpy as np


def wall_axis(points):
    """Return a direction modulo pi/2 only with long, mutually coherent lines."""
    points = np.asarray(points, dtype=float)
    if len(points) < 12 or not np.isfinite(points).all(): return None
    breaks = np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > .3) + 1
    pending = list(np.split(points, breaks))
    lines = []
    while pending:
        segment = pending.pop()
        if len(segment) < 8: continue
        delta = segment[-1] - segment[0]
        length = float(np.linalg.norm(delta))
        if length < .15: continue
        normal = np.array([-delta[1], delta[0]]) / length
        residuals = np.abs((segment-segment[0]) @ normal)
        split = int(np.argmax(residuals))
        if residuals[split] > .025 and 0 < split < len(segment)-1:
            pending.extend((segment[:split+1], segment[split:]))
        elif length >= 1.:
            lines.append((math.atan2(delta[1],delta[0]), length))
    if not lines or sum(length for _,length in lines) < 2.: return None
    angles, weights = np.array(lines).T
    value = np.sum(weights*np.exp(4j*angles)) / weights.sum()
    if abs(value) < .98: return None
    return float(np.angle(value)/4)


class StructuralHeading:
    def __init__(self):
        self.axis = None
        self.observations = 0

    def observe(self, points, predicted_heading):
        measured = wall_axis(points)
        if measured is None: return None
        if self.axis is None:
            self.axis = measured + predicted_heading
        heading = self.axis-measured
        heading += round((predicted_heading-heading)/(math.pi/2))*(math.pi/2)
        error = math.atan2(math.sin(heading-predicted_heading),math.cos(heading-predicted_heading))
        if abs(error) > .25: return None
        self.observations += 1
        return predicted_heading+error
