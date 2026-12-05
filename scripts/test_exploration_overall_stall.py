"""Changing frontier goals must not hide a globally stationary explorer."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from integration.exploration import FrontierExplorer


class OverallStallTests(unittest.TestCase):
    def test_target_changes_and_corrected_map_poses_cannot_renew_encoder_deadline(self):
        value=FrontierExplorer(timeout_s=1000)
        # Stay in the bounded scanning branch so no synthetic map is needed.
        value.max_scan_s=1000
        for now in (0.,25.,50.,75.,91.):
            value.target=np.array([now,now])
            value.progress=now
            value.scan_started=now
            value.update(None,(now,now,0.),[],[],now,odometry=(0.,0.,0.))
        self.assertEqual((value.state,value.reason),('incomplete','exploration_no_motion'))
        self.assertEqual(value.overall_progress_time,0.)

    def test_real_encoder_translation_renews_overall_deadline(self):
        value=FrontierExplorer(timeout_s=1000,max_scan_s=1000)
        for now in (0.,50.,100.,150.):
            value.scan_started=now
            value.update(None,(0.,0.,0.),[],[],now,odometry=(now*.01,0.,0.))
        self.assertEqual(value.state,'scanning')
        self.assertEqual(value.overall_progress_time,150.)

    def test_repeated_heading_oscillation_does_not_count_as_unlimited_progress(self):
        value=FrontierExplorer(timeout_s=1000,max_scan_s=1000)
        for tick in range(110):
            value.scan_started=float(tick)
            value.update(None,(0.,0.,0.),[],[],float(tick),odometry=(0.,0.,.15*(tick%2)))
            if value.state=='incomplete':break
        self.assertEqual(value.reason,'exploration_no_motion')


if __name__=='__main__':
    unittest.main()
