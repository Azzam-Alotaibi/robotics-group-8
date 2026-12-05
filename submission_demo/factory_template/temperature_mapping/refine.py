"""Extra sampling points where the map says a hotspot may be but no sample
has confirmed one yet."""
import numpy as np

from .heat_map import connected_regions, min_distance


def refinement_points(heat_map, sample_xy, confirmed_xy, threshold, reachable=None,
                      confirm_radius=0.35, min_gap=0.2, min_rise=1.0):
    """One point per region that may be hot (mean + 2 sd at or above
    threshold, and mean at least min_rise above ambient) with no confirmed
    sample within confirm_radius: its hottest reachable cell that has no
    sample within min_gap.

    min_rise keeps out places that are only uncertain, like corners no sample
    reached. reachable(x, y) -> bool limits points to where the robot can go.
    """
    sd = heat_map.sd if heat_map.sd is not None else np.zeros_like(heat_map.mean)
    plausible = (heat_map.mean + 2 * sd >= threshold) & (heat_map.mean >= heat_map.ambient + min_rise)
    out = []
    for cells in connected_regions(plausible):
        r, c = np.array(cells).T
        xy = np.column_stack([heat_map.xs[c], heat_map.ys[r]])
        if min_distance(xy, confirmed_xy) <= confirm_radius:
            continue
        order = np.argsort(-heat_map.mean[r, c], kind="stable")
        if heat_map.support is not None:
            # cells the samples cover first: past them the mean is extrapolated
            # and tends to peak against a wall
            order = order[np.argsort(~heat_map.support[r, c][order], kind="stable")]
        for k in order:
            x, y = xy[k]
            # A warm reading on the rim of a hotspot can be the hottest cell of
            # the map, so stopping at it left the hotspot unconfirmed.
            if (reachable is None or reachable(x, y)) and min_distance(xy[k], sample_xy) > min_gap:
                out.append((float(x), float(y)))
                break
    return out

