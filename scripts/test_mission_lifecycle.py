"""Exercise startup evidence and observer termination across localisation pauses."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import json
import tempfile

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from integration.localisation_guard import LocalisationGuard
from integration.mission_lifecycle import InspectionStartup,terminal_mission,mission_checkpoint_key
from scripts.run_inspection_experiments import OBSERVER


def report(count,stamp,status='accepted',std=.1):
    return {'mode':'localising','pose':{'x_m':1.,'y_m':2.,'theta_rad':.1},
            'correction_guard':{'status':status},
            'localisation_uncertainty':{'position_std_m':std,'heading_circular_std_rad':.1},
            'localisation_health':{'state':'tracking','reasons':[],
                'accepted_corrections':count,'last_correction_time_s':stamp,
                'last_scan_status':'corrected'}}


class LifecycleTests(unittest.TestCase):
    def test_checkpoint_time_is_numeric_after_a_pause(self):
        paths=[Path('inspection_run_9000.json'),Path('inspection_run_100000.json'),Path('inspection_run_11000.json')]
        self.assertEqual(sorted(paths,key=mission_checkpoint_key)[-1].name,'inspection_run_100000.json')

    def test_replayed_checkpoint_name_sorts_before_timed_checkpoints(self):
        paths=[Path('inspection_run_9000.json'),Path('inspection_test.json'),Path('inspection_run_100.json')]
        ordered=sorted(paths,key=mission_checkpoint_key)
        self.assertEqual([p.name for p in ordered],
                         ['inspection_test.json','inspection_run_100.json','inspection_run_9000.json'])

    def test_fresh_stable_corrections_are_required_before_start(self):
        start=InspectionStartup(LocalisationGuard(),0.,report(0,0.))
        self.assertNotEqual(start.update(.5,report(1,.5))['state'],'ready_to_start')
        self.assertNotEqual(start.update(1.,report(2,1.))['state'],'ready_to_start')
        self.assertEqual(start.update(1.5,report(3,1.5))['state'],'ready_to_start')

    def test_repeated_reports_cannot_count_as_new_evidence(self):
        start=InspectionStartup(LocalisationGuard(),0.,report(0,0.))
        value=report(1,.5)
        for now in (.5,1.,1.5,2.):
            self.assertNotEqual(start.update(now,value)['state'],'ready_to_start')

    def test_held_or_uncertain_pose_keeps_startup_stopped(self):
        for settings in ({'status':'bounded_encoder_continuation'},{'std':.8}):
            start=InspectionStartup(LocalisationGuard(),0.,report(0,0.))
            for i in range(1,5):
                self.assertNotEqual(start.update(i*.5,report(i,i*.5,**settings))['state'],'ready_to_start')

    def test_startup_has_a_finite_failure_deadline(self):
        start=InspectionStartup(LocalisationGuard(recovery_timeout_s=2.),0.,{})
        self.assertEqual(start.update(2.,{})['state'],'failed')

    def test_saved_recoverable_pause_does_not_terminate_the_simulation(self):
        for state in ('waiting_for_observations','observations_restored','ready_to_resume'):
            self.assertFalse(terminal_mission({'state':'paused_localisation',
                'localisation_recovery':{'state':state}}))
        self.assertFalse(terminal_mission({'state':'paused_localisation'}))

    def test_real_terminal_states_and_failed_recovery_terminate(self):
        for state in ('complete','incomplete','cancelled'):
            self.assertTrue(terminal_mission({'state':state}))
        self.assertTrue(terminal_mission({'state':'paused_localisation',
            'localisation_recovery':{'state':'failed'}}))
        self.assertFalse(terminal_mission({'state':'inspecting'}))

    def run_observer(self,startup_failure=False):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);(root/'logs').mkdir();(root/'config').mkdir()
            (root/'config/observer.json').write_text(json.dumps({'mapping':False,'limit_s':20}))
            (root/'logs/inspection_1.json').write_text(json.dumps({'state':'paused_localisation',
                'localisation_recovery':{'state':'waiting_for_observations'}}))
            class Supervisor:
                def __init__(self):self.now=0;self.quit_time=None
                def getBasicTimeStep(self):return 32
                def step(self,ts):
                    if self.quit_time is not None or self.now>=8:return -1
                    self.now+=1
                    if self.now==3:
                        if startup_failure:(root/'inspection_start_failure.json').write_text('{}')
                        else:(root/'logs/inspection_2.json').write_text(json.dumps({'state':'complete'}))
                    return 0
                def getTime(self):return self.now
                def getFromDef(self,name):
                    field=SimpleNamespace(getSFVec3f=lambda:[0,0,.1],getSFRotation=lambda:[0,0,1,0])
                    return SimpleNamespace(getField=lambda name:field)
                def simulationQuit(self,code):self.quit_time=self.now
            observer=Supervisor();saved_path=list(sys.path)
            try:
                with patch.dict(sys.modules,{'controller':SimpleNamespace(Supervisor=lambda:observer)}):
                    exec(compile(OBSERVER,'generated_observer.py','exec'),{
                        '__file__':str(root/'controllers/experiment_observer/experiment_observer.py')})
            finally:sys.path[:]=saved_path
            return observer.quit_time,json.loads((root/'observer_result.json').read_text())

    def test_generated_observer_waits_through_pause_and_resume(self):
        when,result=self.run_observer()
        self.assertEqual(when,5)
        self.assertTrue(result['finished'])

    def test_generated_observer_reports_startup_failure_without_false_completion(self):
        when,result=self.run_observer(startup_failure=True)
        self.assertEqual(when,5)
        self.assertFalse(result['finished'])


if __name__=='__main__':unittest.main()
