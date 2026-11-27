"""Stable recovery and resuming the original mission without old samples."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from integration.localisation_guard import LocalisationGuard
from integration.localisation_recovery import StoppedRecovery
from test_localisation_guard import mission
from test_localisation_recovery import report


class ResumeTests(unittest.TestCase):
    def test_three_distinct_corrections_over_minimum_duration(self):
        r=StoppedRecovery(0,report(0,0))
        self.assertEqual(r.update(.5,report(1,.5),[])['state'],'observations_restored')
        for _ in range(10):r.update(.6,report(1,.5),[])
        self.assertEqual(r.streak,1)
        r.update(1.,report(2,1.),[])
        self.assertEqual(r.update(1.5,report(3,1.5),[])['state'],'ready_to_resume')

    def test_many_rapid_corrections_do_not_skip_minimum_duration(self):
        r=StoppedRecovery(0,report(0,0))
        for i in range(1,5):r.update(i*.1,report(i,i*.1),[])
        self.assertEqual(r.state,'observations_restored')
        self.assertEqual(r.update(1.2,report(5,1.2),[])['state'],'ready_to_resume')

    def test_rejected_scan_resets_even_with_tracking_health(self):
        r=StoppedRecovery(0,report(0,0))
        r.update(.5,report(1,.5),[])
        rejected=report(1,.5);rejected['localisation_health']['last_scan_status']='sensor_mismatch'
        r.update(.8,rejected,[])
        self.assertEqual(r.streak,0)
        r.update(1.,report(2,1.),[])
        self.assertEqual(r.streak,1)

    def test_pose_drift_is_compared_with_first_stable_pose(self):
        r=StoppedRecovery(0,report(0,0))
        r.update(.5,report(1,.5),[])
        v=report(2,1.);v['pose']['x_m']+=.2;r.update(1.,v,[])
        v=report(3,1.5);v['pose']['x_m']+=.4;r.update(1.5,v,[])
        self.assertEqual(r.streak,1)
        self.assertNotEqual(r.state,'ready_to_resume')

    def test_heading_wrap_does_not_reset_streak(self):
        r=StoppedRecovery(0,report(0,0))
        for i,yaw in enumerate([math.pi-.02,-math.pi+.02,math.pi-.01],1):
            v=report(i,i*.5);v['pose']['theta_rad']=yaw;r.update(i*.5,v,[])
        self.assertEqual(r.state,'ready_to_resume')

    def test_skipped_correction_batch_and_missing_pose_cannot_count(self):
        r=StoppedRecovery(0,report(0,0))
        r.update(.5,report(1,.5),[])
        r.update(1.,report(10,1.),[])
        self.assertEqual(r.streak,1)
        v=report(11,1.5);v.pop('pose');r.update(1.5,v,[])
        self.assertEqual(r.streak,0)

    def test_original_phase_work_and_budget_survive_resume(self):
        for phase in ('inspecting','returning'):
            m=mission();m.state=phase;m.started=0.;m.target=m.candidates[0]
            m.samples=[{'existing':True}];m.visited={m.candidates[-1]}
            remaining=m.remaining.copy();candidates=m.candidates;target=m.target
            m.path=[(3,3)];m.readings=[27.,27.];m.reading_positions=[[1.1,1.1]]*2
            m.distance=2.;m.update=Mock(return_value=(.1,0.))
            g=LocalisationGuard();bad=report(0,0);bad['localisation_health']['state']='degraded'
            g.step(m,bad,recovery_time_s=0)
            for i in range(1,4):
                self.assertEqual(g.step(m,report(i,i*.5),recovery_time_s=i*.5),(0.,0.))
            self.assertEqual(m.state,phase);self.assertEqual(m.started,0.)
            self.assertEqual(m.target,target);self.assertEqual(m.remaining,remaining)
            self.assertEqual(m.candidates,candidates);self.assertEqual(m.samples,[{'existing':True}])
            self.assertEqual(m.distance,2.);self.assertEqual(m.path,[])
            self.assertEqual(m.readings,[]);self.assertIsNone(m.arrived_since)
            m.update.assert_not_called()
            self.assertEqual(g.step(m,report(3,1.5),recovery_time_s=1.6),(.1,0.))

    def test_resume_does_not_extend_mission_timeout(self):
        m=mission();m.started=0.;m.timeout=1.
        g=LocalisationGuard();bad=report(0,0);bad['localisation_health']['state']='degraded'
        g.step(m,bad,recovery_time_s=0)
        for i in range(1,4):g.step(m,report(i,i*.5),recovery_time_s=i*.5)
        self.assertEqual(m.state,'incomplete');self.assertEqual(m.reason,'mission_timeout')

    def test_sampling_after_resume_requires_new_settling_and_three_readings(self):
        m=mission();m.started=0.;m.target=m.home;m.remaining=[m.home]
        m.readings=[27.,27.];m.reading_positions=[[1.1,1.1]]*2
        g=LocalisationGuard();bad=report(0,0);bad['localisation_health']['state']='degraded'
        g.step(m,bad,recovery_time_s=0)
        for i in range(1,4):g.step(m,report(i,i*.5),recovery_time_s=i*.5)
        for t in (1.6,2.21,2.5):
            g.step(m,report(3,1.5),(1.1,1.1,0),[],[],27.,t,recovery_time_s=t)
            self.assertEqual(len(m.samples),0)
        g.step(m,report(3,1.5),(1.1,1.1,0),[],[],27.,2.8,recovery_time_s=2.8)
        self.assertEqual(len(m.samples),1)
        self.assertEqual(m.samples[0]['readings_c'],[27.,27.,27.])

    def test_new_settings_are_validated(self):
        for n in (0,1,True,2.5):
            with self.assertRaises(ValueError):LocalisationGuard(resume_corrections=n)
        for key in ('resume_stable_s','resume_position_tolerance_m','resume_heading_tolerance_rad'):
            for v in (0,-1,float('inf'),float('nan'),True):
                with self.assertRaises(ValueError):LocalisationGuard(**{key:v})


if __name__=='__main__':
    unittest.main(verbosity=2)
