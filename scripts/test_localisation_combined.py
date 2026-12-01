"""Check interaction between localisation stopping and main's navigation recovery."""
import unittest
from unittest.mock import Mock
from test_localisation_guard import mission, good_report
from test_localisation_recovery import report
from integration.localisation_guard import LocalisationGuard

class CombinedTests(unittest.TestCase):
    def test_held_or_invalid_pose_cannot_move_or_sample(self):
        for status in ('bounded_encoder_continuation','unconstrained'):
            with self.subTest(status=status):
                m=mission();m.update=Mock(side_effect=AssertionError('Must remain stopped'))
                value=good_report();value['correction_guard']={'status':status}
                command=LocalisationGuard().step(m,value,(1.1,1.1,0),[],[],27,1,recovery_time_s=1)
                self.assertEqual(command,(0.,0.));self.assertEqual(m.state,'paused_localisation')
                self.assertIn('pose_correction_unavailable',m.reason)
                self.assertEqual(m.samples,[])

    def test_corrected_pose_outside_known_free_space_keeps_running(self):
        # Both statuses still report the corrected filter pose; navigation owns the body clearance.
        for status in ('no_known_free_continuation','hold_exhausted_or_unknown'):
            with self.subTest(status=status):
                m=mission();m.update=Mock(return_value=(.1,0.))
                value=good_report();value['correction_guard']={'status':status}
                command=LocalisationGuard().step(m,value,(1.1,1.1,0),[],[],27,1,recovery_time_s=1)
                self.assertEqual(command,(.1,0.));self.assertEqual(m.state,'inspecting')
                m.update.assert_called_once()

    def test_body_clearance_status_does_not_hide_a_real_localisation_fault(self):
        m=mission();m.update=Mock(side_effect=AssertionError('Must remain stopped'))
        value=good_report();value['correction_guard']={'status':'no_known_free_continuation'}
        value['localisation_health']={'state':'degraded','reasons':['correction_timeout']}
        self.assertEqual(LocalisationGuard().step(m,value,(1.1,1.1,0),[],[],27,1,recovery_time_s=1),(0.,0.))
        self.assertEqual(m.state,'paused_localisation')
        self.assertIn('correction_timeout',m.reason)

    def test_stopped_robot_with_unchanging_body_status_is_not_left_to_time_out(self):
        # Webots, compact layout 0 seed 2 uniform: the robot stopped by a doorway with
        # tracking health and a confident estimate, but the body status stayed
        # no_known_free_continuation, so the old guard paused until recovery_timeout.
        m=mission();m.update=Mock(return_value=(0.,0.));guard=LocalisationGuard()
        for i in range(60):
            value=report(i,i*.5);value['correction_guard']={'status':'no_known_free_continuation'}
            guard.step(m,value,(1.1,1.1,0),[],[],27,i*.5,recovery_time_s=i*.5)
            self.assertEqual(m.state,'inspecting')
        self.assertEqual(m.update.call_count,60)

    def test_held_corrections_do_not_build_resume_streak(self):
        m=mission();guard=LocalisationGuard()
        for i in range(5):
            value=report(i,i*.5);value['correction_guard']={'status':'bounded_encoder_continuation'}
            guard.step(m,value,recovery_time_s=i*.5)
            self.assertEqual(m.state,'paused_localisation')
        for i in range(5,8):
            value=report(i,i*.5);value['correction_guard']={'status':'accepted'}
            self.assertEqual(guard.step(m,value,recovery_time_s=i*.5),(0.,0.))
        self.assertEqual(m.state,'inspecting')

    def test_resume_discards_old_navigation_stall_timers(self):
        m=mission();m.state='paused_localisation';m._localisation_resume_state='inspecting'
        m.refuge_route_since=1.;m.refuge_target=('inspecting',m.target)
        m.logical_progress_time=m.encoder_progress_time=1.
        self.assertTrue(m.resume_after_localisation(10.,(1.1,1.1,0)))
        self.assertIsNone(m.refuge_route_since);self.assertIsNone(m.refuge_target)
        self.assertEqual(m.logical_progress_time,10.);self.assertEqual(m.encoder_progress_time,10.)

if __name__=='__main__': unittest.main()
