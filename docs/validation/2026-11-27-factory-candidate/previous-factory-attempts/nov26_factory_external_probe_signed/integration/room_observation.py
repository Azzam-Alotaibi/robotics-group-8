"""Known-free camera viewpoints derived only from observed door signs."""
import math


def viewpoints(navigator, pose, markers, paired_marker_ids, attempted):
    """Offer at most two lateral views per unpaired observed marker, never truth targets.

    A close view of one jamb can leave its partner too far away for detection.
    Offset on either side of the observed sign, on its outward-facing side.
    Every endpoint and route must be certified on the existing learned map.
    These are observation attempts, never assumed detections or room entries.
    """
    choices = []
    for marker_id,marker in markers.items():
        room = marker['room']
        if marker_id in paired_marker_ids or math.dist(pose[:2], (marker['x'], marker['y'])) > 4.:
            continue
        c, s = math.cos(marker['yaw']), math.sin(marker['yaw'])
        for side in (-1, 1):
            key = (room, marker_id, side)
            if key in attempted:
                continue
            point = (marker['x'] + 1.2*c - side*2.0*s,
                     marker['y'] + 1.2*s + side*2.0*c)
            cell = navigator.cell(point)
            if not navigator.is_free(cell):
                continue
            path = navigator.plan(navigator.cell(pose[:2]), cell, set())
            if not path:
                continue
            length = sum(math.dist(a,b)*navigator.grid.resolution for a,b in zip(path,path[1:]))
            choices.append((length, key, cell))
    return sorted(choices)

