# generate random hotspots inside the rooms
import math
import random


def near_obstacle(x, y, obstacle, margin):
    x_min, x_max, y_min, y_max = obstacle
    return x_min - margin <= x <= x_max + margin and y_min - margin <= y <= y_max + margin


def generate_hotspots(settings, seed):
    rng = random.Random(seed)
    margin = settings["margin_m"]
    count = rng.randint(settings["count_min"], settings["count_max"])

    hotspots = []
    attempts = 0
    while len(hotspots) < count:
        attempts += 1
        if attempts > 10000:
            raise RuntimeError("Could not place the hotspots, check the settings")

        # pick a room first so small rooms are not left out
        room = rng.choice(settings["rooms_in_use"])
        x_min, x_max, y_min, y_max = rng.choice(settings["rooms"][room])
        x = round(rng.uniform(x_min + margin, x_max - margin), 2)
        y = round(rng.uniform(y_min + margin, y_max - margin), 2)

        # try again if the point is too close to an obstacle
        too_close = False
        for obstacle in settings["obstacles"]:
            if near_obstacle(x, y, obstacle, margin):
                too_close = True
        if too_close:
            continue

        # try again if the point is too close to another hotspot
        too_close = False
        for h in hotspots:
            if math.hypot(x - h["x_m"], y - h["y_m"]) < settings["min_separation_m"]:
                too_close = True
        if too_close:
            continue

        hotspots.append({
            "room": room,
            "x_m": x,
            "y_m": y,
            "peak_rise_c": settings["peak_rise_c"],
            "radius_m": settings["radius_m"],
        })
    return hotspots
