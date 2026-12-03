"""Hot readings over one patch make one cluster, not one per grid point."""
import json
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.hotspot_groups import group_points, hotspot_clusters
from integration.metrics import detection_metrics

# confirmed samples from final2_clean (layout1, 1.2 m spacing): three hot
# patches on the temperature map, but the old 0.8 m merge radius gave five
FINAL2_CLEAN_HOT = [((10.648, 27.075), 25.6), ((10.485, 28.155), 27.6),
                    ((-2.556, 28.340), 27.9), ((-2.688, 29.350), 25.8),
                    ((81.219, 20.977), 27.9)]


def sample(xy, mean_c, hot=True):
    return {'position_m': list(xy), 'mean_c': mean_c, 'time_s': 0.,
            'confirmed_above_threshold': hot}


class GroupingTests(unittest.TestCase):
    def test_neighbouring_grid_points_join_one_cluster(self):
        samples = [sample(xy, c) for xy, c in FINAL2_CLEAN_HOT]
        clusters = hotspot_clusters(samples, 1.5 * 1.2)
        self.assertEqual(len(clusters), 3)
        self.assertEqual(sorted(c['confirmations'] for c in clusters), [1, 2, 2])

    def test_cluster_sits_at_its_hottest_reading(self):
        samples = [sample((0, 0), 25.5), sample((1.2, 0), 28.0), sample((2.4, 0), 26.0)]
        [cluster] = hotspot_clusters(samples, 1.8)
        self.assertEqual(cluster['position_m'], [1.2, 0])
        self.assertEqual(cluster['peak_c'], 28.0)
        self.assertEqual(cluster['confirmations'], 3)

    def test_a_point_between_two_clusters_joins_them(self):
        groups = group_points([(0, 0), (3, 0), (1.5, 0)], 1.6)
        self.assertEqual(groups, [[0, 1, 2]])

    def test_separate_patches_stay_separate(self):
        groups = group_points([(0, 0), (1, 0), (5, 0), (6, 0)], 1.8)
        self.assertEqual(groups, [[0, 1], [2, 3]])

    def test_cool_readings_are_ignored(self):
        samples = [sample((0, 0), 26.), sample((1, 0), 22., hot=False)]
        self.assertEqual(len(hotspot_clusters(samples, 1.8)), 1)

    def test_bad_link_distance_is_rejected(self):
        for link in (0, -1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                group_points([(0, 0)], link)


class MetricTests(unittest.TestCase):
    def test_neighbours_over_one_region_are_not_false_positives(self):
        region = np.array([[0.0, 0.0], [0.1, 0.0]])
        samples = [sample((0, 0), 27.), sample((1.2, 0), 26.)]
        loose = detection_metrics(samples, [region], [0, 0, 0], link_m=1.8)
        self.assertEqual(loose['matched_regions'], 1)
        self.assertEqual(loose['false_positive_clusters'], 0)
        # the old 0.8 m link still counts the second point as its own cluster
        old = detection_metrics(samples, [region], [0, 0, 0])
        self.assertEqual(old['false_positive_clusters'], 1)

    def test_cluster_matches_through_its_nearest_member(self):
        region = np.array([[1.2, 0.0]])
        samples = [sample((0, 0), 27.), sample((1.2, 0), 26.)]
        result = detection_metrics(samples, [region], [0, 0, 0], link_m=1.8)
        self.assertEqual(result['matched_regions'], 1)
        self.assertAlmostEqual(result['position_error_to_region_m'][0], 0.)


if __name__ == '__main__':
    unittest.main()
