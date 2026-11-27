"""Offline checks for pausing inspection before motion or sampling."""
import copy
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np
from localisation import GridMap
from integration.inspection import InspectionMission
from integration.localisation_guard import LocalisationGuard


def good_report():
    return {'mode':'localising', 'localisation_health':{'state':'tracking', 'reasons':[]},
            'localisation_uncertainty':{'position_std_m':.1, 'heading_circular_std_rad':.1}}


def mission():
    data = np.zeros((25, 25)); data[[0,-1],:] = 1; data[:,[0,-1]] = 1
    return InspectionMission(GridMap(data, .2), (1.1,1.1,0), en_route_readings=True)


class GuardTests(unittest.TestCase):
    def test_good_tracking_delegates_without_changing_command(self):
        m = mission(); m.update = Mock(return_value=(.12,.2))
        args = ((1.1,1.1,0), [], [], 27., 1.)
        self.assertEqual(LocalisationGuard().step(m,good_report(),*args,recovery_time_s=1.),(.12,.2))
        m.update.assert_called_once_with(*args)

    def test_pause_prevents_sampling_and_clears_partial_readings(self):
        m = mission(); m.readings = [27.,27.]; m.reading_positions = [[1.1,1.1]]*2
        m.update = Mock(side_effect=AssertionError('Mission must not run'))
        report = good_report(); report['localisation_health'] = {'state':'degraded','reasons':['correction_timeout']}
        original_map = m.grid.data.copy(); candidates = m.candidates
        self.assertEqual(LocalisationGuard().step(m,report,(1.1,1.1,0),[],[],27.,1.,recovery_time_s=1.), (0.,0.))
        self.assertEqual(m.state,'paused_localisation')
        self.assertEqual(m.readings,[]); self.assertEqual(m.reading_positions,[])
        self.assertEqual(m.samples,[]); self.assertEqual(m.en_route,[])
        self.assertEqual(m.candidates,candidates)
        np.testing.assert_array_equal(m.grid.data,original_map)
        self.assertFalse(m.summary(1.)['return_success'])
        json.dumps(m.summary(1.),allow_nan=False)

    def test_return_is_paused_and_latched_after_tracking_improves(self):
        m = mission(); m.state = 'returning'; m.update = Mock()
        report = good_report(); report['localisation_uncertainty']['position_std_m']=.5
        guard = LocalisationGuard()
        self.assertEqual(guard.step(m,report,recovery_time_s=1.),(0.,0.))
        self.assertEqual(guard.step(m,good_report(),recovery_time_s=2.),(0.,0.))
        self.assertEqual(m.state,'paused_localisation')
        m.update.assert_not_called()

    def test_missing_or_ambiguous_estimate_cannot_pass(self):
        guard=LocalisationGuard()
        for report in (None, {}, {'mode':'mapping'}, {'mode':'localising'}):
            self.assertTrue(guard.reasons(report))
        for value in (None,float('nan'),float('inf'),-.1,True):
            report=good_report();report['localisation_uncertainty']['heading_circular_std_rad']=value
            self.assertIn('heading_uncertain',guard.reasons(report))

    def test_thresholds_and_awaiting_first_correction(self):
        guard=LocalisationGuard(max_position_std_m=.2,max_heading_std_rad=.3)
        r=good_report();r['localisation_uncertainty']['position_std_m']=.2
        self.assertIn('position_uncertain',guard.reasons(r))
        r=good_report();r['localisation_uncertainty']['heading_circular_std_rad']=.3
        self.assertIn('heading_uncertain',guard.reasons(r))
        r=good_report();r['localisation_health']['state']='awaiting_correction'
        self.assertIn('awaiting_correction',guard.reasons(r))

    def test_cancelled_or_finished_mission_never_runs(self):
        for state in ('complete','cancelled','incomplete'):
            m=mission();m.state=state;m.update=Mock()
            self.assertEqual(LocalisationGuard().step(m,good_report(),recovery_time_s=2.),(0.,0.))
            self.assertEqual(m.state,state);m.update.assert_not_called()

    def test_invalid_limits_fail_at_configuration(self):
        for value in (0,-1,float('nan'),float('inf'),True,'0.5'):
            with self.assertRaises(ValueError):LocalisationGuard(max_position_std_m=value)
            with self.assertRaises(ValueError):LocalisationGuard(max_heading_std_rad=value)


if __name__ == '__main__':
    unittest.main(verbosity=2)
