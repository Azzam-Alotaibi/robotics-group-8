"""Fresh rear sonar permission for a bounded, map-checked escape.

Pioneer3DistanceSensor R2025a maps 0 m to 1024 and 5 m to 0.
All eight rear sensors must provide finite readings. Side-facing sensors
check lateral clearance; the central four require 0.4 m behind the body.
The existing planner still limits reverse travel to 0.16 m at 0.08 m/s.
"""
import math


def rear_clear(values):
    limits=(.10,.30,.40,.40,.40,.40,.30,.10)
    return (len(values)==8 and all(v is not None and math.isfinite(v) and 0<=v<=1024
            and 5.*(1.-v/1024.)>=limit for v,limit in zip(values,limits)))
