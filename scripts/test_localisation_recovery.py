"""Bounded stopped-recovery checks, including real inspection pause wiring."""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from integration.localisation_recovery import StoppedRecovery
from integration.localisation_guard import LocalisationGuard
from test_localisation_guard import mission, good_report


def report(count=2, stamp=0):
    r=good_report()
    r['localisation_health'].update(accepted_corrections=count,last_correction_time_s=stamp,last_scan_status='corrected')
    r['pose']={'x_m':1.1,'y_m':1.1,'theta_rad':0.}
    return r


class RecoveryTests(unittest.TestCase):
    def test_old_corrections_and_future_timestamps_do_not_restore(self):
        recovery=StoppedRecovery(10,report(2,9),5)
        for value in (report(2,9),report(3,10),report(3,99)):
            self.assertEqual(recovery.update(11,value,[])['state'],'waiting_for_observations')

    def test_fresh_accepted_correction_restores_observations(self):
        recovery=StoppedRecovery(10,report(2,9),5)
        value=recovery.update(11,report(3,11),[])
        self.assertEqual(value['state'],'observations_restored')
        json.dumps(value,allow_nan=False)

    def test_timeout_is_exact_and_cannot_be_cleared_by_late_scan(self):
        recovery=StoppedRecovery(10,report(2,9),5)
        self.assertEqual(recovery.update(14.99,report(2,9),[])['state'],'waiting_for_observations')
        self.assertEqual(recovery.update(15,report(3,15),[])['state'],'failed')
        self.assertEqual(recovery.update(16,report(4,16),[])['state'],'failed')

    def test_inconsistent_or_uncertain_scan_does_not_restore(self):
        recovery=StoppedRecovery(10,report(2,9),5)
        self.assertEqual(recovery.update(11,report(3,11),['position_uncertain'])['state'],
                         'waiting_for_observations')

    def test_repeated_loss_does_not_extend_deadline(self):
        recovery=StoppedRecovery(10,report(2,9),5)
        recovery.update(11,report(3,11),[])
        self.assertEqual(recovery.update(14,report(3,11),['correction_timeout'])['state'],
                         'waiting_for_observations')
        self.assertEqual(recovery.update(15,report(3,11),['correction_timeout'])['state'],'failed')

    def test_guard_stays_stopped_on_success_and_failure(self):
        for succeeds in (True,False):
            m=mission();m.update=Mock(side_effect=AssertionError('Inspection ran while paused'))
            g=LocalisationGuard(recovery_timeout_s=2)
            bad=report();bad['localisation_health']['state']='degraded'
            self.assertEqual(g.step(m,bad,recovery_time_s=0),(0.,0.))
            next_report=report(3,1) if succeeds else bad
            self.assertEqual(g.step(m,next_report,recovery_time_s=1),(0.,0.))
            self.assertEqual(m.localisation_recovery['state'],
                             'observations_restored' if succeeds else 'waiting_for_observations')
            self.assertEqual(g.step(m,next_report,recovery_time_s=2),(0.,0.))
            self.assertEqual(m.localisation_recovery['state'],
                             'failed')
            self.assertEqual(m.state,'paused_localisation')
            self.assertEqual(m.samples,[]);m.update.assert_not_called()

    def test_time_and_timeout_validation(self):
        for v in (0,-1,float('inf'),float('nan'),True):
            with self.assertRaises(ValueError):LocalisationGuard(recovery_timeout_s=v)
        r=StoppedRecovery(10,report())
        for t in (9,float('inf'),float('nan')):
            with self.assertRaises(ValueError):r.update(t,report(),[])


if __name__=='__main__':
    unittest.main(verbosity=2)
