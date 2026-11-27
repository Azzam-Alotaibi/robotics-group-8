"""Conservative Pioneer3dx footprint from the Webots R2025a collision model.

Source: projects/robots/adept/pioneer3/protos/Pioneer3dx.proto (Cyberbotics).
The two main body discs gain 30 mm. Their union also encloses the rings,
projected body-box corners and wheel collision rectangles; see regression tests.
"""
import math
import numpy as np

PIONEER_DISCS=((-0.021,0.,.23),(-0.087,0.,.21))


def pioneer_clearance(x,y):
    return min(math.hypot(x-cx,y-cy)-radius for cx,cy,radius in PIONEER_DISCS)


def pioneer_distances(x,y):
    return np.minimum.reduce([np.hypot(x-cx,y-cy)-radius for cx,cy,radius in PIONEER_DISCS])
