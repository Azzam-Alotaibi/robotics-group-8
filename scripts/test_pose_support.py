"""Full-body belief support uses the same geometry as the motion guard."""
from pathlib import Path
from types import SimpleNamespace
import json
import math
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.footprint_search import known_footprint
from integration.pose_pipeline import PosePipeline
from integration.pose_support import condition_configuration, feasible_poses
from localisation import GridMap, GridMarkov
from slam.geometry import compose


class PoseSupportTests(unittest.TestCase):
    def grid(self, resolution=.1, origin=(0., 0.)):
        data = np.zeros((22, 26))
        data[[0, -1], :] = 1
        data[:, [0, -1]] = 1
        data[9:14, 13] = -1
        data[6, 9] = .622459
        return GridMap(data, resolution, origin)

    def test_batch_matches_independent_body_queries_at_edges_and_unknowns(self):
        rng = np.random.default_rng(3102)
        for resolution in (.08, .1, .2):
            grid = self.grid(resolution, (-1.3, 2.7))
            poses = np.column_stack((rng.uniform(-1.7, -1.3+27*resolution, 350),
                                     rng.uniform(2.3, 2.7+23*resolution, 350),
                                     rng.uniform(-math.pi, math.pi, 350)))
            expected = [known_footprint(grid, p[:2], p[2]) for p in poses]
            np.testing.assert_array_equal(feasible_poses(grid, poses), expected)

    def belief(self):
        grid = self.grid()
        filter_ = GridMarkov(grid, heading_bins=8, robot_radius_m=0)
        filter_.belief.fill(0)
        return grid, filter_

    def test_conditioning_removes_only_existing_infeasible_mass(self):
        grid, filter_ = self.belief()
        filter_.belief[5, 5, 4] = .4
        filter_.belief[1, 1, 4] = .6
        before = filter_.belief.copy()
        map_before = grid.data.copy()
        result = condition_configuration(filter_, grid, (0, 0, 0))
        self.assertEqual(result['status'], 'conditioned')
        self.assertAlmostEqual(result['retained_mass'], .4)
        self.assertEqual(filter_.belief[5, 5, 4], 1)
        self.assertEqual(filter_.belief[1, 1, 4], 0)
        self.assertFalse(np.any((before == 0) & (filter_.belief > 0)))
        np.testing.assert_array_equal(grid.data, map_before)

    def test_tiny_remote_feasible_mode_is_not_promoted(self):
        grid, filter_ = self.belief()
        filter_.belief[5, 5, 4] = .049
        filter_.belief[1, 1, 4] = .951
        before = filter_.belief.copy()
        result = condition_configuration(filter_, grid, (0, 0, 0))
        self.assertEqual(result['status'], 'configuration_support_conflict')
        np.testing.assert_array_equal(filter_.belief, before)

    def test_pending_motion_is_applied_once_in_each_hypothesis_heading(self):
        grid, filter_ = self.belief()
        filter_.belief[5, 5, 4] = .5
        filter_.belief[5, 5, 6] = .5
        motion = (.12, -.04, .08)
        expected = [compose((.55, .55, filter_.headings[k]), motion) for k in (4, 6)]
        with patch('integration.pose_support.feasible_poses', return_value=np.array([True, True])) as query:
            condition_configuration(SimpleNamespace(local=filter_), grid, motion)
        np.testing.assert_allclose(query.call_args.args[1], expected)

    def test_invalid_support_inputs_are_rejected(self):
        grid, filter_ = self.belief()
        for limit in (True, 0, -1, float('nan'), 1.1):
            with self.assertRaises(ValueError):
                condition_configuration(filter_, grid, (0, 0, 0), limit)
        for poses in ([1, 2, 3], [[1, 2, float('nan')]]):
            with self.assertRaises(ValueError):
                feasible_poses(grid, poses)

    def pipeline(self, temporary):
        grid = self.grid()
        directory = Path(temporary)
        grid.save(directory/'map.json')
        (directory/'handoff.json').write_text(json.dumps({
            'pose': [.55, .55, 0], 'initial_uncertainty': {
                'position_sigma_m': .1, 'heading_sigma_rad': .1}}))
        metadata = dict(type='metadata', schema_version=1, distance_unit='m', angle_unit='rad',
                        lidar=dict(horizontal_resolution=31, field_of_view_rad=3., number_of_layers=1,
                                   min_range_m=.06, max_range_m=4.096,
                                   mount_translation_m=[.15, .02, .3],
                                   mount_rotation_axis_angle=[0, 0, 1, .1]))
        pipeline = PosePipeline(metadata, {'condition_body_prior': True})
        pipeline.resume(directory)
        return pipeline

    def test_pipeline_conflict_is_not_a_successful_scan_correction(self):
        with tempfile.TemporaryDirectory() as temporary:
            pipeline = self.pipeline(temporary)
            with patch('integration.pose_support.condition_configuration', return_value={
                    'status': 'configuration_support_conflict', 'retained_mass': .01}), \
                    patch.object(pipeline.filter, 'correct') as correct:
                report = pipeline.update([1.] * 31, [0, 0, 0], 1.)
            correct.assert_not_called()
            self.assertEqual(report['localisation_update']['status'], 'configuration_support_conflict')
            self.assertEqual(report['localisation_health']['accepted_corrections'], 0)

    def test_pipeline_body_query_excludes_sensor_extrinsic(self):
        with tempfile.TemporaryDirectory() as temporary:
            pipeline = self.pipeline(temporary)
            motion = np.array([.03, 0, .04])
            with patch('integration.pose_support.condition_configuration', return_value={
                    'status': 'conditioned', 'retained_mass': 1}) as support, \
                    patch.object(pipeline.filter, 'correct', return_value={
                        'status': 'corrected', 'used_beams': 24}) as correct:
                pipeline.update([1.] * 31, motion, 1.)
            np.testing.assert_allclose(support.call_args.args[2], motion)
            np.testing.assert_allclose(correct.call_args.args[4], compose(motion, pipeline.model.sensor_pose))


if __name__ == '__main__':
    unittest.main()
