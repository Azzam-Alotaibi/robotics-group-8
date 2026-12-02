"""A turn the guard keeps vetoing, from a recorded compact-room run."""
import json
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.inspection import InspectionMission
from integration.motion_guard import guard_motion
from integration.robot_geometry import pioneer_clearance
from localisation import GridMap

FIXTURE = ROOT / 'scripts/fixtures/inspection_veto_oscillation.json'


def recorded_mission():
    value = json.loads(FIXTURE.read_text(encoding='utf-8'))
    m = value['map']
    grid = GridMap(m['data'], m['resolution_m'], m['origin_xy_m'], m['frame'])
    nav = InspectionMission(grid, value['pose'], 'route', spacing_m=1.2,
                            allow_start_margin=True, prefer_static_clearance=True)
    nav.remaining = [tuple(c) for c in value['remaining']]
    nav.target = tuple(value['target_cell'])
    nav.started = 0.
    # One deferral already used since the last sample, as in the run.
    nav.deferrals_since_sample = 1
    return nav, value


def drive(nav, value, start, end):
    """Feed the same scan every log period with the guard in the loop."""
    commands = []
    now = start
    while now < end:
        command = nav.update(value['pose'], value['ranges'], value['angles'], None, now,
                             odometry=value['odometry'], allow_reverse=True)
        _, _, state = guard_motion(value['ranges'], value['angles'], *command,
                                   clearance_fn=pioneer_clearance)
        nav.guard_blocked = state == 'path_blocked'
        if nav.guard_blocked:
            nav.reset_passage(retry=False)
        commands.append((now, command, state))
        now += .128
    return commands


class VetoStallTests(unittest.TestCase):
    def test_vetoes_without_translation_count_as_a_stall(self):
        nav, _ = recorded_mission()
        nav.translation_progress_time = 0.
        for now in (1., 2., 3.):
            self.assertFalse(nav.turn_stalled(now, True))
        self.assertFalse(nav.turn_stalled(8., False))
        self.assertTrue(nav.turn_stalled(9., False))

    def test_two_vetoes_are_not_yet_a_stall(self):
        nav, _ = recorded_mission()
        nav.translation_progress_time = 0.
        nav.turn_stalled(1., True)
        nav.turn_stalled(2., True)
        self.assertFalse(nav.turn_stalled(9., False))

    def test_vetoes_before_the_last_move_are_forgotten(self):
        nav, _ = recorded_mission()
        nav.translation_progress_time = 0.
        for now in (1., 2., 3.):
            nav.turn_stalled(now, True)
        nav.translation_progress_time = 4.
        self.assertFalse(nav.turn_stalled(13., False))

    def test_recorded_veto_swing_settles_on_one_turn(self):
        nav, value = recorded_mission()
        commands = drive(nav, value, 0., 14.)
        vetoed = [c for c in commands if c[2] == 'path_blocked']
        self.assertGreaterEqual(len(vetoed), 3)
        late = [command for now, command, state in commands if now > 10.]
        self.assertTrue(late)
        self.assertEqual(nav.state, 'inspecting')
        # Once the stall is seen no vetoed grid turn is sent again: every
        # command the guard sees passes it and turns the same way.
        self.assertFalse([c for c in commands if c[0] > 10. and c[2] == 'path_blocked'])
        signs = {math.copysign(1, w) for v, w in late if w}
        self.assertEqual(len(signs), 1)


if __name__ == '__main__':
    unittest.main()
