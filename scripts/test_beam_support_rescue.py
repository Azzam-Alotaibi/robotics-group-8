"""Observed sparse wall hits may be reconsidered without accepting clutter."""
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from localisation import GridMarkov
from localisation.demo import make_map, synthetic_scan


class BeamSupportRescueTests(unittest.TestCase):
    pose=(2.5,1.1,0.)

    def tracker(self, rescue):
        value=GridMarkov(make_map(),beam_skip=True,beam_support_rescue=rescue,max_beams=24)
        value.initialise(self.pose,.03,.03)
        return value

    def test_unsampled_genuine_hits_can_restore_a_scan(self):
        angles=np.linspace(-2.,2.,200)
        scan=np.full(200,.4)
        sampled=set(np.linspace(0,199,24,dtype=int))
        genuine=synthetic_scan(self.pose,angles)
        # Keep many real wall observations between the uniform sample bins.
        for index in range(200):
            if index not in sampled:scan[index]=genuine[index]
        baseline=self.tracker(False)
        self.assertEqual(baseline.correct(scan,angles,.06,8.)['status'],'sensor_mismatch')
        candidate=self.tracker(True)
        original_support=candidate.belief>0
        result=candidate.correct(scan,angles,.06,8.)
        self.assertEqual(result['status'],'corrected')
        self.assertGreaterEqual(result['used_beams'],6)
        self.assertLessEqual(result['used_beams'],24)
        self.assertEqual(float(candidate.belief[~original_support].sum()),0.)
        self.assertAlmostEqual(float(candidate.belief.sum()),1.)

    def test_all_clutter_still_rejects_and_preserves_belief(self):
        value=self.tracker(True);before=value.belief.copy()
        angles=np.linspace(-2.,2.,200)
        for _ in range(5):
            self.assertEqual(value.correct([.4]*200,angles,.06,8.)['status'],'sensor_mismatch')
        np.testing.assert_array_equal(value.belief,before)

    def test_flag_requires_boolean(self):
        with self.assertRaises(ValueError):GridMarkov(make_map(),beam_support_rescue=1)


if __name__=='__main__':unittest.main()
