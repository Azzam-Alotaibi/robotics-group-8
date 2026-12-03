"""Prevent incomplete or unobserved factory attempts from passing the audit."""
import ast
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
import shutil

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.audit_factory_run import audit,expected_room
from scripts.run_factory_acceptance import prepare
from scripts.archive_factory_run import archive,verify_archive
from scripts.report_factory_run import report


class FactoryAuditTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        (self.root / 'logs/slam_1').mkdir(parents=True)
        self.layout = {'rooms':[{'code':'A', 'bounds':[-1,1,-1,1]}]}
        self.markers = {'0':'A'}
        self.put('runtime.txt', 'fixed source', raw=True)
        self.put('source-manifest.json', {'runtime.txt':hashlib.sha256(b'fixed source').hexdigest()})
        self.put('launcher_outcome.json', {'status':'exited', 'returncode':0, 'observer_result_exists':True})
        self.put('logs/exploration_1.json', {'state':'complete'})
        self.put('logs/slam_1/map.json', {'origin_xy_m':[-1,-1], 'resolution_m':1})
        self.mission = {'state':'complete', 'reason':None, 'remaining':0, 'candidate_cells':[[1,1]],
                        'snapped_cells':[], 'samples':[{'target_position_m':[.5,.5], 'readings_c':[20,20,20]}]}
        self.put('logs/inspection_1.json', self.mission)
        self.robot = [{'type':'sample', 'simulation_time_s':t, 'room':'A', 'pose_estimate':{'mode':'localising'}} for t in (1,2)]
        self.robot += [{'type':'handoff', 'simulation_time_s':1.5, 'confirmed_markers':1}, {'type':'perception', 'door_room':'A', 'entered':'A'}]
        self.truth = [{'type':'sample', 'simulation_time_s':t/2, 'true_pose':{'x_m':0, 'y_m':0, 'theta_rad':0},
                       'collision_events':0, 'body_contact':False, 'contact_points_world_m':[]} for t in range(5)]
        self.traces()

    def put(self, path, value, raw=False):
        (self.root / path).write_text(value if raw else json.dumps(value), encoding='utf-8')

    def traces(self):
        for name, rows in (('robot_data_1', self.robot), ('ground_truth_1', self.truth)):
            self.put('logs/' + name + '.jsonl', ''.join(json.dumps(r)+'\n' for r in rows), raw=True)

    def result(self):
        return audit(self.root, self.layout, self.markers)

    def test_complete_observed_control(self):
        self.assertTrue(self.result()['accepted'])

    def test_saved_evaluation_layout_overrides_current_checkout_geometry(self):
        (self.root/'evaluation').mkdir()
        self.put('evaluation/plant_layout.json', self.layout)
        verdict = audit(self.root, marker_ids=self.markers)
        self.assertTrue(verdict['accepted'])
        self.assertEqual(verdict['physical_room_visits'], ['A'])

    def test_pinned_evaluation_geometry_survives_archive_and_rejects_changes(self):
        (self.root/'evaluation').mkdir()
        self.put('evaluation/plant_layout.json', self.layout)
        manifest=json.loads((self.root/'source-manifest.json').read_text())
        manifest['evaluation/plant_layout.json']=hashlib.sha256(
            (self.root/'evaluation/plant_layout.json').read_bytes()).hexdigest()
        self.put('source-manifest.json',manifest)
        (self.root/'config').mkdir()
        for name in ('inspection_factory.json','temperature_field.json','noise.json'):
            shutil.copyfile(ROOT/'config'/name,self.root/'config'/name)
        destination=self.root/'sealed-layout'
        archive(self.root,destination)
        verify_archive(destination)
        self.assertTrue(audit(destination,marker_ids=self.markers)['accepted'])
        changed={'rooms':self.layout['rooms']+[{'code':'B','bounds':[4,5,4,5]}]}
        self.put('evaluation/plant_layout.json',changed)
        self.assertFalse(audit(self.root,marker_ids=self.markers)['gates']['source_unchanged'])

    def test_unconfirmed_cleanup_cannot_seal_a_possibly_live_recording(self):
        for status in ('starting','cleanup_failed','unrecognised','interrupted_unknown'):
            with self.subTest(status=status):
                self.put('launcher_outcome.json',{'status':status})
                destination=self.root/f'sealed_{status}'
                with self.assertRaises(ValueError):archive(self.root,destination)
                self.assertFalse(destination.exists())

    def test_missing_recordings_remain_failed_unknown_and_archivable(self):
        (self.root/'config').mkdir()
        for name in ('inspection_factory.json','temperature_field.json','noise.json'):
            shutil.copyfile(ROOT/'config'/name,self.root/'config'/name)
        self.put('launcher_outcome.json',{'status':'wall_timeout','returncode':None,'observer_result_exists':False})
        for missing in ('robot_data_1','ground_truth_1'):
            with self.subTest(missing=missing):
                self.traces();(self.root/'logs'/f'{missing}.jsonl').unlink()
                verdict=self.result()
                self.assertFalse(verdict['accepted']);self.assertIsNone(verdict['collision_events'])
                self.assertIsNone(verdict['physical_return_error_m'])
                summary=report(self.root,self.root/'factory-report.json')
                self.assertEqual(summary['state'],'no_result');self.assertIsNone(summary['collisions'])
                destination=self.root/f'sealed_{missing}'
                archive(self.root,destination,retain_full=True);verify_archive(destination)
                self.assertFalse(audit(destination,self.layout,self.markers)['accepted'])

    def test_empty_physical_recording_cannot_turn_completion_into_success(self):
        self.truth=[];self.traces()
        verdict=self.result()
        self.assertFalse(verdict['accepted']);self.assertIsNone(verdict['collision_events'])
        summary=report(self.root,self.root/'factory-report.json')
        self.assertEqual(summary['state'],'no_result');self.assertIsNone(summary['true_distance_travelled_m'])

    def test_reported_completion_cannot_replace_missing_measurements(self):
        self.mission['samples'] = []
        self.put('logs/inspection_1.json', self.mission)
        result = self.result()
        self.assertFalse(result['accepted'])
        self.assertIn('mandatory_samples_complete', result['failed_checks'])

    def test_missing_contact_observations_are_unknown(self):
        self.truth[-1].pop('body_contact')
        self.traces()
        result = self.result()
        self.assertIsNone(result['collision_events'])
        self.assertFalse(result['gates']['zero_physical_contacts'])

    def from_map_run(self, home):
        # no exploration, no handoff and no stop before it: the run loaded a map
        self.robot = [r for r in self.robot if r['type'] != 'handoff']
        self.traces()
        (self.root / 'logs/exploration_1.json').unlink()
        self.put('from_map.json', {'map_directory': 'elsewhere', 'handoff_time_s': 9.0, 'home_world_m': home})

    def test_from_map_run_drops_only_the_mapping_gates(self):
        self.from_map_run([0, 0])
        verdict = self.result()
        self.assertTrue(verdict['accepted'])
        self.assertEqual(verdict['mode'], 'inspection_from_map')
        self.assertEqual(sorted(verdict['not_applicable_gates']),
                         ['all_installed_signs_confirmed', 'exploration_complete', 'stopped_map_handoff'])
        self.assertNotIn('exploration_complete', verdict['gates'])
        self.assertIn('inspection only', verdict['scope'].lower())

    def test_from_map_run_returns_to_where_the_map_was_started(self):
        self.from_map_run([2, 0])
        verdict = self.result()
        self.assertFalse(verdict['gates']['physical_return_below_035m'])
        self.assertAlmostEqual(verdict['physical_return_error_m'], 2.0)

    def test_full_run_without_mapping_still_fails(self):
        self.robot = [r for r in self.robot if r['type'] != 'handoff']
        self.traces()
        verdict = self.result()
        self.assertEqual(verdict['mode'], 'full_run')
        self.assertFalse(verdict['accepted'])
        self.assertIn('stopped_map_handoff', verdict['failed_checks'])

    def test_start_from_map_records_the_map_home(self):
        from scripts.run_factory_layout import start_from_map
        source = self.root / 'source/logs/slam_0'
        source.mkdir(parents=True)
        (source / 'summary.json').write_text(json.dumps({'final_timestamp_s': 2.0}), encoding='utf-8')
        rows = [{'type': 'sample', 'simulation_time_s': t, 'true_pose': {'x_m': -34 + t, 'y_m': -13.5, 'theta_rad': 0}}
                for t in (0.5, 1.0, 2.0, 3.0)]
        (source.parent / 'ground_truth_0.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows), encoding='utf-8')
        destination = self.root / 'dest'
        (destination / 'worlds').mkdir(parents=True)
        (destination / 'worlds/experiment.wbt').write_text(
            'DEF INSPECTION_ROBOT Pioneer3dx {\n  translation 0 0 0\n  rotation 0 0 1 0\n  controllerArgs [ "--slam" ]\n}\n',
            encoding='utf-8')
        (destination / 'source-manifest.json').write_text('{}', encoding='utf-8')
        start_from_map(destination, source)
        saved = json.loads((destination / 'from_map.json').read_text(encoding='utf-8'))
        self.assertEqual(saved['home_world_m'], [-33.5, -13.5])
        self.assertEqual(saved['handoff_time_s'], 2.0)
        self.assertIn('--load-map', (destination / 'worlds/experiment.wbt').read_text(encoding='utf-8'))

    def test_truncated_truth_cannot_pass_return(self):
        self.truth.pop()
        self.traces()
        self.assertFalse(self.result()['gates']['physical_trace_complete'])

    def test_unvisited_room_is_not_hidden_by_local_completion(self):
        self.layout['rooms'].append({'code':'B', 'bounds':[5,6,5,6]})
        self.assertFalse(self.result()['gates']['all_layout_room_interiors_visited'])

    def test_source_change_invalidates_pin(self):
        self.put('runtime.txt', 'changed source', raw=True)
        self.assertFalse(self.result()['gates']['source_unchanged'])

    def test_handoff_event_cannot_substitute_for_a_physical_stop(self):
        self.truth[3]['true_pose']['theta_rad'] = .2
        self.traces()
        self.assertFalse(self.result()['gates']['stopped_map_handoff'])

    def test_incorrect_room_label_cannot_pass_navigation_success(self):
        self.robot[1]['room'] = 'B'
        self.traces()
        self.assertFalse(self.result()['gates']['all_marked_interiors_correctly_labelled'])

    def test_camera_transition_delay_is_reported_with_bounded_grace(self):
        self.robot[0]['room']=None
        self.traces()
        result=self.result()
        self.assertTrue(result['accepted'])
        self.assertEqual(result['missing_interior_labels'],{'A':1})

    def test_persistent_unidentified_room_fails_after_transition_grace(self):
        self.robot[1]['room']=None
        self.traces()
        self.assertFalse(self.result()['gates']['all_marked_interiors_correctly_labelled'])

    def test_nested_quarantine_room_is_not_permanently_ambiguous(self):
        rooms=[{'code':'W05','bounds':[-4,4,-4,4]}, {'code':'SEC','bounds':[-1,1,-1,1]}]
        self.assertEqual(expected_room(rooms,0.,0.),('SEC',False))
        self.assertEqual(expected_room(rooms,1.2,0.),(None,True))

    def test_invalid_temperature_repeats(self):
        self.mission['samples'][0]['readings_c'] = [20,20,float('nan')]
        self.put('logs/inspection_1.json', self.mission)
        self.assertFalse(self.result()['gates']['valid_three_readings'])

    def test_runner_preserves_real_factory_and_selected_phase_budgets(self):
        destination = self.root / 'isolated'
        prepare(destination)
        original = (ROOT / 'worlds/pharmaceutical_plant_autonomous.wbt').read_text(encoding='utf-8')
        generated = (destination / 'worlds/experiment.wbt').read_text(encoding='utf-8')
        self.assertTrue(generated.startswith(original))
        ast.parse((destination / 'controllers/experiment_observer/experiment_observer.py').read_text())
        for name in ('inspection_factory.json', 'temperature_field.json', 'noise.json'):
            self.assertEqual((destination / 'config' / name).read_bytes(),
                             (ROOT / 'config' / name).read_bytes())
        selected = json.loads((destination / 'config/inspection_factory.json').read_bytes())
        self.assertEqual(json.loads((destination / 'config/observer.json').read_bytes())['limit_s'],
                         selected['exploration']['timeout_s'] + selected['inspection']['timeout_s'] + 30)
        self.assertEqual((destination/'evaluation/plant_layout.json').read_bytes(),
                         (ROOT/'docs/factory_scene/plant_layout.json').read_bytes())
        self.assertIn('evaluation/plant_layout.json',
                      json.loads((destination/'source-manifest.json').read_text()))
        with self.assertRaises(FileExistsError):
            prepare(destination)

    def test_runner_pins_overridden_budgets_and_extends_the_observer(self):
        source = ROOT / 'config/inspection_factory.json'
        original = source.read_bytes()
        expected = json.loads(original)
        expected['max_keyframes'] = 150000
        expected['exploration']['timeout_s'] = 86400
        expected['inspection']['timeout_s'] = 86400
        destination = self.root / 'extended'
        prepare(destination, max_keyframes=150000, exploration_timeout=86400, inspection_timeout=86400)
        config = (destination / 'config/inspection_factory.json').read_bytes()
        observer = (destination / 'config/observer.json').read_bytes()
        self.assertEqual(json.loads(config), expected)
        self.assertEqual(json.loads(observer)['limit_s'], 172830)
        manifest = json.loads((destination / 'source-manifest.json').read_bytes())
        for name, data in (('inspection_factory', config), ('observer', observer)):
            self.assertEqual(manifest[f'config/{name}.json'], hashlib.sha256(data).hexdigest())
        self.assertEqual(source.read_bytes(), original)

    def test_runner_keeps_unselected_budgets_and_later_explicit_cutoff(self):
        expected = json.loads((ROOT / 'config/inspection_factory.json').read_bytes())
        expected['exploration']['timeout_s'] = 86400
        cutoff = 86400 + expected['inspection']['timeout_s'] + 90
        destination = self.root / 'exploration-only-override'
        prepare(destination, cutoff, exploration_timeout=86400)
        self.assertEqual(json.loads((destination / 'config/inspection_factory.json').read_bytes()), expected)
        self.assertEqual(json.loads((destination / 'config/observer.json').read_bytes())['limit_s'], cutoff)

    def test_runner_rejects_invalid_budgets_before_creating_the_project(self):
        destination = self.root / 'invalid'
        for options in ({'exploration_timeout': 86400, 'simulation_limit': 86430},
                        {'simulation_limit': float('nan')}, {'inspection_timeout': float('inf')},
                        {'exploration_timeout': 0}, {'max_keyframes': 1}, {'max_keyframes': 2.5}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                prepare(destination, **options)
        self.assertFalse(destination.exists())

    def test_observer_reads_only_complete_error_events(self):
        destination = self.root / 'observer-project'
        prepare(destination)
        tree = ast.parse((destination / 'controllers/experiment_observer/experiment_observer.py').read_text())
        helper = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == 'controller_fault')
        namespace = {'root':destination, 'json':json, 'recording':None}
        exec(compile(ast.Module(body=[helper], type_ignores=[]), '<observer-helper>', 'exec'), namespace)
        fault = namespace['controller_fault']
        self.assertFalse(fault())
        (destination / 'logs').mkdir()
        path = destination / 'logs/robot_data_test.jsonl'
        path.write_text('{"type": "integration_error", "action":"freeze"}', encoding='utf-8')
        try:
            self.assertFalse(fault())
            with path.open('a', encoding='utf-8') as handle: handle.write('\n')
            self.assertTrue(fault())
            self.assertEqual(json.loads((destination / 'observer_failure.json').read_text())['action'], 'freeze')
            # The observer polls again during its shutdown grace. EOF must not
            # turn a terminal failure into an indefinitely idle simulation.
            self.assertTrue(fault())
            self.assertTrue(fault())
            with path.open('a',encoding='utf-8') as handle:
                handle.write(json.dumps({'type':'inspection_refused','reason':'Entrance is not reachable'})+'\n')
            self.assertTrue(fault())
            self.assertEqual(json.loads((destination/'observer_failure.json').read_text())['type'],'inspection_refused')
            with path.open('a',encoding='utf-8') as handle:
                handle.write(json.dumps({'type':'estimation_error','error':'invalid scan'})+'\n')
            self.assertTrue(fault())
            self.assertEqual(json.loads((destination/'observer_failure.json').read_text())['type'],'estimation_error')
            self.assertTrue(fault())
        finally:
            if namespace['recording'] is not None: namespace['recording'].close()

    def test_archived_truth_labels_and_full_recording_recompute_the_same_verdict(self):
        (self.root/'config').mkdir()
        for name in ('inspection_factory.json','temperature_field.json','noise.json'):
            shutil.copyfile(ROOT/'config'/name,self.root/'config'/name)
        destination=self.root/'sealed'
        archive(self.root,destination,retain_full=True)
        self.assertTrue(verify_archive(destination)['full_controller_recording_retained'])
        self.assertTrue(audit(destination,self.layout,self.markers)['accepted'])
        target=next((destination/'full-controller').glob('*.gz'))
        with target.open('ab') as handle:handle.write(b'corrupted')
        with self.assertRaises(AssertionError):verify_archive(destination)

    def test_audit_verdict_is_json_serializable(self):
        verdict=audit(self.root,self.layout,self.markers)
        restored=json.loads(json.dumps(verdict))
        self.assertTrue(restored['accepted'])
        self.assertTrue(all(type(value) is bool for value in restored['gates'].values()))

    def test_legacy_archive_retains_actual_textures_missing_from_its_old_pin(self):
        (self.root/'config').mkdir()
        for name in ('inspection_factory.json','temperature_field.json','noise.json'):
            shutil.copyfile(ROOT/'config'/name,self.root/'config'/name)
        texture=self.root/'worlds/textures/legacy.png'
        texture.parent.mkdir(parents=True);texture.write_bytes(b'actual legacy texture bytes')
        destination=self.root/'sealed'
        archive(self.root,destination)
        self.assertEqual((destination/'worlds/textures/legacy.png').read_bytes(),texture.read_bytes())
        self.assertNotIn('worlds/textures/legacy.png',json.loads((destination/'source-manifest.json').read_text()))
        self.assertIn('worlds/textures/legacy.png',json.loads((destination/'evidence-index.json').read_text()))
        verify_archive(destination)


if __name__ == '__main__':
    unittest.main()
