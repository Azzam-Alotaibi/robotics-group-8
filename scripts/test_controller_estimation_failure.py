"""Inject estimation errors into the actual controller branch without Webots."""
import ast
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
TREE = ast.parse((ROOT/'controllers/robot_interface/robot_interface.py').read_text(encoding='utf-8'))
SAVER = next(node for node in TREE.body if isinstance(node, ast.FunctionDef) and node.name == 'save_exploration')
BRANCH = next(node for node in ast.walk(TREE) if isinstance(node, ast.Try)
              and any(isinstance(item, ast.Constant) and item.value == 'estimation_error'
                      for handler in node.handlers for item in ast.walk(handler)))


class EstimationFailureTests(unittest.TestCase):
    def test_active_failure_is_saved_once_and_completed_exploration_is_preserved(self):
        for state in ('exploring', 'scanning', 'complete', 'incomplete', 'cancelled'):
            with self.subTest(state=state), tempfile.TemporaryDirectory() as folder:
                events = []
                explorer = SimpleNamespace(state=state, reason=None, navigator=None)
                explorer.summary = lambda now: {'state': explorer.state, 'reason': explorer.reason}
                def fail(*args, **kwargs):
                    raise ValueError('invalid scan')
                namespace = dict(pose_pipeline=SimpleNamespace(update=fail), explorer=explorer,
                                 mission=None, integration_fault=None, log_dir=Path(folder),
                                 run_id='test', log_file=None, json=json, ranges=[], safety_ranges=[],
                                 x=0., y=0., theta=0., now=5.,
                                 write_json=lambda handle, event: events.append(event))
                exec(compile(ast.Module(body=[SAVER], type_ignores=[]), '<controller-save>', 'exec'), namespace)
                branch = compile(ast.Module(body=[BRANCH], type_ignores=[]), '<controller-error>', 'exec')
                exec(branch, namespace)
                exec(branch, namespace)
                active = state in ('exploring', 'scanning')
                self.assertEqual(explorer.state, 'incomplete' if active else state)
                self.assertEqual(len([event for event in events if event['type']=='exploration_finished']), int(active))
                self.assertEqual(len([event for event in events if event['type']=='estimation_error']), 1)
                path = Path(folder)/'exploration_test.json'
                self.assertEqual(path.exists(), active)
                if active:
                    self.assertEqual(json.loads(path.read_text())['reason'], 'estimation_error')


if __name__ == '__main__':
    unittest.main()
