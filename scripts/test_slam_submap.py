"""Local scan-submap tracking must preserve frames, rejection and observability."""
import unittest
from types import SimpleNamespace

import numpy as np

from slam.geometry import between,compose,transform
from slam.matching import icp,nearest_points,surface_normals
from slam.pipeline import LidarModel,Slam


def corner():
    x=np.linspace(-1.,1.,100)
    return np.vstack((np.c_[x,np.ones_like(x)],np.c_[np.ones_like(x),x]))


def fixture(count=2):
    slam=Slam(LidarModel(np.linspace(-1,1,80),.1,4.,np.zeros(3)),submap_keyframes=count)
    x=np.linspace(-1,1,100)
    slam.keyframes=[SimpleNamespace(mapped=True,points=corner()),
                    SimpleNamespace(mapped=True,points=np.c_[x,np.full_like(x,-2.)])]
    slam.graph.poses=[np.zeros(3),np.zeros(3)]
    slam.reference=1
    return slam


class SubmapTests(unittest.TestCase):
    def test_prior_view_restores_overlap_without_new_geometry_or_truth(self):
        single=fixture(1);local=fixture(2)
        self.assertFalse(icp(corner(),single.tracking_target()).accepted)
        match=icp(corner(),local.tracking_target())
        self.assertTrue(match.accepted)
        # Voxel selection changes the neighbours at the corner by a fraction
        # of a millimetre; it must not introduce meaningful pose drift.
        np.testing.assert_allclose(match.pose,np.zeros(3),atol=1e-4)

    def test_graph_corrections_change_submap_coordinates(self):
        slam=fixture()
        slam.graph.poses=[np.array([.2,-.1,.1]),np.array([.1,.3,.2])]
        anchor=slam.graph.poses[1].copy()
        a=slam.tracking_target()
        common=[1.7,-2.,.7]
        slam.graph.poses=[compose(common,p) for p in slam.graph.poses]
        b=slam.tracking_target()
        # A common change of global frame must not change relative geometry.
        np.testing.assert_allclose(a,b,atol=1e-12)
        self.assertTrue(np.isfinite(b).all())

    def test_rejected_frames_do_not_supply_map_geometry(self):
        slam=fixture()
        slam.keyframes[0].mapped=False
        np.testing.assert_allclose(slam.tracking_target()[:,1],-2.)

    def test_unmapped_reanchor_uses_only_its_raw_reference(self):
        slam=fixture()
        slam.keyframes[1].mapped=False
        self.assertIs(slam.tracking_target(),slam.keyframes[1].points)

    def test_far_older_keyframe_is_excluded(self):
        slam=fixture()
        slam.graph.poses[0]=np.array([10.,0.,0.])
        np.testing.assert_allclose(slam.tracking_target()[:,1],-2.)

    def test_invalid_submap_limits_are_rejected(self):
        for value in (0,11,True,1.5):
            with self.subTest(value=value),self.assertRaises(ValueError):
                fixture(value)


class IndexedMatchingTests(unittest.TestCase):
    def test_exact_nearest_neighbours_match_exhaustive_search(self):
        rng=np.random.default_rng(81)
        source,target=rng.normal(size=(400,2)),rng.normal(size=(1200,2))
        squared=((source[:,None]-target[None,:])**2).sum(axis=2)
        expected=squared.argmin(axis=1)
        indices,distances=nearest_points(source,target)
        np.testing.assert_array_equal(indices,expected)
        np.testing.assert_allclose(distances,np.sqrt(squared[np.arange(400),expected]),atol=1e-12)

    def test_normals_match_reference_local_covariance(self):
        points=corner()+np.random.default_rng(42).normal(0,.0001,(200,2))
        normals,valid=surface_normals(points)
        for i,point in enumerate(points):
            neighbours=points[np.argsort(((points-point)**2).sum(axis=1))[:7]]
            neighbours=neighbours[np.linalg.norm(neighbours-point,axis=1)<.3]
            values,vectors=np.linalg.eigh(np.cov(neighbours.T))
            expected=values[1]>1e-5 and values[0]/values[1]<.08
            self.assertEqual(bool(valid[i]),bool(expected))
            if expected:
                self.assertAlmostEqual(abs(normals[i]@vectors[:,0]),1.,places=10)

    def test_empty_and_sparse_normal_inputs_are_safe(self):
        for points in (np.empty((0,2)),np.zeros((1,2)),np.zeros((2,2))):
            normals,valid=surface_normals(points)
            self.assertFalse(valid.any())
            self.assertEqual(normals.shape,points.shape)


if __name__=='__main__':
    unittest.main()
