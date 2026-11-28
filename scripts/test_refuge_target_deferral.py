"""A waiting refuge must not strand a different reachable mandatory point."""
from pathlib import Path
import json,sys,unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from integration.inspection import InspectionMission
from localisation import GridMap
ROOT=Path(__file__).resolve().parent/'fixtures/refuge_target_deferral'
class RefugeDeferralTests(unittest.TestCase):
    def setUp(self):
        self.state=json.loads((ROOT/'state.json').read_text());self.grid=GridMap.load(ROOT/'map.json')
    def mission(self):
        d=self.state;m=InspectionMission(self.grid,d['pose'],allow_start_margin=True)
        m.remaining=[tuple(c) for c in d['remaining']];m.target=tuple(d['target'])
        m.holding_cell=tuple(d['holding_cell']);m.holding_started=90.;m.hold_until=95.;m.started=80.
        return m
    def update(self,m,now=100.):
        d=self.state;return m.update(d['pose'],d['ranges'],d['angles'],None,now,odometry=(0.,0.,0.),allow_reverse=True)
    def test_recorded_refuge_defers_only_the_blocked_target(self):
        m=self.mission();remaining=m.remaining[:];old=m.target
        command=self.update(m)
        self.assertEqual(m.target,(12,36));self.assertEqual(m.remaining,remaining)
        self.assertEqual(command,(0.,0.));self.assertEqual(m.target_deferrals,1)
        self.assertEqual(m.deferrals_since_sample,1);self.assertEqual(m.samples,[])
        self.assertEqual(m.holding_cell,tuple(self.state['holding_cell']))
        self.assertIn(old,m.blocked_candidates)
    def test_alternative_still_needs_two_seconds_of_route_stability(self):
        m=self.mission();self.update(m)
        for now in (100.5,101.,102.):
            self.update(m,now);self.assertIsNotNone(m.holding_cell)
        self.update(m,102.6);self.assertIsNone(m.holding_cell)
        self.assertEqual(m.target,(12,36))
    def test_no_other_mandatory_point_preserves_the_original_timeout(self):
        m=self.mission();m.remaining=[m.target];self.update(m,156.)
        self.assertEqual(m.state,'incomplete');self.assertEqual(m.reason,'holding_route_timeout')
    def test_refuge_never_retries_an_already_attempted_target(self):
        m=self.mission();m.refuge_attempted_targets=set(m.remaining);old=m.target
        self.update(m);self.assertEqual(m.target,old);self.assertEqual(m.target_deferrals,0)
    def test_recorded_pre_refuge_deferral_does_not_disable_fresh_exit_choice(self):
        m=self.mission();m.deferrals_since_sample=1;remaining=m.remaining[:]
        self.update(m)
        self.assertEqual(m.target,(12,36));self.assertEqual(m.remaining,remaining)
        self.assertEqual(m.deferrals_since_sample,2)
        self.assertEqual(m.target_deferrals,1)
        self.assertIsNotNone(m.holding_cell)
if __name__=='__main__':unittest.main()
