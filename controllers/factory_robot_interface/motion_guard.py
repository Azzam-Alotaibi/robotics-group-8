"""Directional manual-drive protection for the factory robot, in metres.

This checks visible lidar returns, not unseen obstacles in the rear blind sector.
"""
import math

HALF_LENGTH = 0.52
HALF_WIDTH = 0.39
MARGIN = 0.06
REVERSE_LIMIT = 0.20
REACTION_TIME = 0.12
LINEAR_DECELERATION = 1.0
ANGULAR_DECELERATION = 2.0


def clearance(px, py):
    """Signed clearance from the padded rectangular robot footprint."""
    dx = abs(px) - HALF_LENGTH - MARGIN
    dy = abs(py) - HALF_WIDTH - MARGIN
    return math.hypot(max(dx, 0.0), max(dy, 0.0)) + min(max(dx, dy), 0.0)


def guard_motion(points, v, omega, scan_ready=True, measured_v=0.0, measured_omega=0.0):
    """Return allowed commands and a readable reason for the decision.

    Points use the robot frame: x forward, y left. Predict a braking sweep
    for both requested and measured motion. Existing close returns may be
    escaped only if the complete sweep does not reduce their clearance.
    """
    if v == 0.0 and omega == 0.0:
        return 0.0, 0.0, "IDLE"
    if not scan_ready:
        return 0.0, 0.0, "SCAN NOT READY"
    v = max(-REVERSE_LIMIT, v)
    points = [(x, y) for x, y in points if math.isfinite(x) and math.isfinite(y)]
    nearby = [(x, y, clearance(x, y)) for x, y in points
              if math.hypot(x, y) < 2.5]
    for linear, angular in ((v, omega), (measured_v, measured_omega)):
        horizon = REACTION_TIME + max(abs(linear) / LINEAR_DECELERATION,
                                      abs(angular) / ANGULAR_DECELERATION)
        steps = max(1, math.ceil(horizon / 0.025))
        dt = horizon / steps
        cx, cy, heading = 0.0, 0.0, 0.0
        for index in range(steps):
            t = (index + 0.5) * dt
            braking_time = max(0.0, t - REACTION_TIME)
            speed = math.copysign(max(0.0, abs(linear) - LINEAR_DECELERATION * braking_time), linear)
            rate = math.copysign(max(0.0, abs(angular) - ANGULAR_DECELERATION * braking_time), angular)
            cx += speed * math.cos(heading + rate * dt / 2.0) * dt
            cy += speed * math.sin(heading + rate * dt / 2.0) * dt
            heading += rate * dt
            c, s = math.cos(heading), math.sin(heading)
            for px, py, initial in nearby:
                dx, dy = px - cx, py - cy
                predicted = clearance(c * dx + s * dy, -s * dx + c * dy)
                if (initial > 0.0 and predicted <= 0.0) or (initial <= 0.0 and predicted < initial - 0.002):
                    return 0.0, 0.0, "PATH BLOCKED"
    return v, omega, "REVERSE SLOW" if v < 0.0 else "READY"
