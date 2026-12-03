"""Groups confirmed hot readings into one cluster per hot patch.

Neighbouring grid points over the same hotspot are about one sample spacing
apart, so a fixed merge radius smaller than the spacing splits one patch into
several clusters. Here a point joins a cluster when it is within link_m of any
point already in it, so a patch sampled at several neighbouring points stays
one cluster.
"""
import math


def group_points(points, link_m):
    """Returns lists of indices into points, one list per cluster."""
    if not math.isfinite(link_m) or link_m <= 0:
        raise ValueError('Hotspot link distance must be positive and finite')
    groups = []
    for i, p in enumerate(points):
        touching = [g for g in groups if any(math.dist(p, points[j]) <= link_m for j in g)]
        merged = [i]
        for g in touching:
            merged = g + merged
            groups.remove(g)
        groups.append(sorted(merged))
    return sorted(groups)


def hotspot_clusters(samples, link_m):
    """One record per cluster of confirmed samples, placed at its hottest reading."""
    confirmed = [s for s in samples if s['confirmed_above_threshold']]
    clusters = []
    for group in group_points([s['position_m'] for s in confirmed], link_m):
        members = [confirmed[i] for i in group]
        hottest = max(members, key=lambda s: s['mean_c'])
        clusters.append({'position_m': list(hottest['position_m']),
                         'peak_c': hottest['mean_c'],
                         'confirmations': len(members)})
    return clusters
