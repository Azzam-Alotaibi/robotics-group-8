"""Visible-obstacle braking sweep for the Pioneer3dx manual controller.

This is a driving guard, not a path planner. The rear lidar sector is blind.
"""
import math


# Slowest turn the turn-only fallback will hand back. The path follower's
# turn rate fades as it lines up with its waypoint, so with the straight ahead
# blocked the fallback returned almost no motion and still called it a turn:
# the robot stood still until the mission timed out. Below this rate the
# command is reported blocked, so the planners look for another way.
MIN_TURN_ONLY_RAD_S = .05


def clearance(x, y):
    dx, dy = abs(x) - .30, abs(y) - .25
    return math.hypot(max(0, dx), max(0, dy)) + min(max(dx, dy), 0)


def guard_motion(ranges, angles, linear, angular, scan_ready=True,
                 measured_linear=0.0, measured_angular=0.0, _turn_fallback=True,
                 clearance_fn=clearance):
    if linear == angular == 0:
        return 0.0, 0.0, 'idle'
    if not scan_ready:
        return 0.0, 0.0, 'scan_not_ready'
    linear = max(-.12, linear)
    points = [(r * math.cos(a), r * math.sin(a)) for r, a in zip(ranges, angles)
              if r is not None and math.isfinite(r) and 0 < r < 2.5]
    nearby = [(x, y, clearance_fn(x, y)) for x, y in points]
    for v, w in ((linear, angular), (measured_linear, measured_angular)):
        horizon = .12 + max(abs(v) / .5, abs(w) / 2)
        count = max(1, math.ceil(horizon / .025))
        dt = horizon / count
        x = y = yaw = 0.0
        for i in range(count):
            t = max(0, (i + .5) * dt - .12)
            speed = math.copysign(max(0, abs(v) - .5 * t), v)
            rate = math.copysign(max(0, abs(w) - 2 * t), w)
            x += speed * math.cos(yaw + rate * dt / 2) * dt
            y += speed * math.sin(yaw + rate * dt / 2) * dt
            yaw += rate * dt
            c, s = math.cos(yaw), math.sin(yaw)
            for px, py, initial in nearby:
                dx, dy = px - x, py - y
                future = clearance_fn(c * dx + s * dy, -s * dx + c * dy)
                if (initial > 0 and future <= 0) or (initial <= 0 and future < initial - .002):
                    if _turn_fallback and linear != 0 and abs(angular) >= MIN_TURN_ONLY_RAD_S:
                        _,turn,state = guard_motion(ranges,angles,0.,angular,scan_ready,
                                                   measured_linear,measured_angular,False,clearance_fn)
                        if state != 'path_blocked':
                            return 0.,turn,'turn_only'
                    return 0.0, 0.0, 'path_blocked'
    return linear, angular, 'reverse_slow' if linear < 0 else 'ready'
