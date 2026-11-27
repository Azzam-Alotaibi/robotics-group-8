"""Structured-wall assumptions must be explicit, local and measurement-only."""
from pathlib import Path
import sys
import math
import unittest
from unittest.mock import patch
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from slam.structural_heading import StructuralHeading,wall_axis
from slam.geometry import transform
from slam import Slam,LidarModel
from slam.matching import Match


def walls():
    return np.vstack([np.column_stack((np.linspace(-3,3,120),np.ones(120))),
                      np.column_stack((np.full(60,3),np.linspace(1,-1,60))),
                      np.column_stack((np.linspace(3,-3,120),-np.ones(120)))])


class HeadingTests(unittest.TestCase):
    def test_axis_learned_from_long_orthogonal_walls(self):
        self.assertAlmostEqual(wall_axis(walls()),0.,places=6)

    def test_rotated_unknown_building_does_not_become_world_north(self):
        anchor=StructuralHeading();first=transform(walls(),[0,0,.37])
        self.assertAlmostEqual(anchor.observe(first,0.),0.,places=6)
        turned=transform(first,[0,0,-.2])
        self.assertAlmostEqual(anchor.observe(turned,.23),.2,places=6)

    def test_curve_is_not_a_wall_reference(self):
        angles=np.linspace(-1.5,1.5,200)
        circle=np.column_stack((np.cos(angles),np.sin(angles)))
        self.assertIsNone(wall_axis(circle))

    def test_short_segments_cannot_anchor_heading(self):
        self.assertIsNone(wall_axis(walls()*.1))

    def test_conflicting_wall_axes_are_rejected(self):
        line=np.column_stack((np.linspace(-2,2,100),np.zeros(100)))
        points=np.vstack((line,transform(line,[0,4,math.pi/4])))
        self.assertIsNone(wall_axis(points))

    def test_nonfinite_observation_is_rejected(self):
        points=walls();points[3,0]=np.nan
        self.assertIsNone(wall_axis(points))

    def test_quadrant_uses_local_prediction_not_a_global_reset(self):
        anchor=StructuralHeading();anchor.observe(walls(),0.)
        self.assertAlmostEqual(anchor.observe(transform(walls(),[0,0,-1.6]),1.63),1.6,places=6)

    def test_large_heading_conflict_does_not_relocalise(self):
        anchor=StructuralHeading();anchor.observe(walls(),0.)
        self.assertIsNone(anchor.observe(transform(walls(),[0,0,-.4]),0.))

    def test_no_observation_does_not_choose_a_reference(self):
        anchor=StructuralHeading();self.assertIsNone(anchor.observe(np.empty((0,2)),.1))
        self.assertIsNone(anchor.axis)

    def test_default_slam_has_no_structural_prior(self):
        model=LidarModel(np.linspace(-2,2,20),.02,4.,np.zeros(3))
        self.assertIsNone(Slam(model).structural_heading)

    def test_enabled_heading_edge_contains_no_absolute_position_information(self):
        angles=np.linspace(-2,2,401)
        model=LidarModel(angles,.02,4.,np.zeros(3))
        ranges=np.minimum(2/np.maximum(abs(np.cos(angles)),1e-9),
                          2/np.maximum(abs(np.sin(angles)),1e-9))
        slam=Slam(model,structural_heading=True)
        slam.update(ranges,[0,0,0],1.)
        slam.update(ranges,[0,0,.2],2.)
        edges=[e for e in slam.graph.edges if e.kind=='structural_heading']
        self.assertEqual(len(edges),1)
        np.testing.assert_array_equal(edges[0].information[:2,:],np.zeros((2,3)))
        self.assertLess(abs(slam.pose[2]),.01)

    def test_conflicting_scan_match_cannot_paint_occupied_endpoints(self):
        angles=np.linspace(-2,2,401);model=LidarModel(angles,.02,4.,np.zeros(3))
        ranges=np.minimum(2/np.maximum(abs(np.cos(angles)),1e-9),
                          2/np.maximum(abs(np.sin(angles)),1e-9))
        slam=Slam(model,structural_heading=True);slam.update(ranges,[0,0,0],1.)
        bad=Match(np.array([0.,0.,.1]),True,.01,.9,'matched')
        with patch('slam.pipeline.icp',return_value=bad):slam.update(ranges,[0,0,.2],2.)
        self.assertFalse(slam.keyframes[-1].mapped)
        self.assertEqual(slam.keyframes[-1].status,'structural_heading_conflict')
        self.assertLess(abs(slam.pose[2]),.01)


if __name__=='__main__':unittest.main()
