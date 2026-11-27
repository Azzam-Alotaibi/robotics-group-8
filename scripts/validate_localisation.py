"""Run localisation and shared-pipeline checks; report skips separately."""
import argparse
import ast
import hashlib
import importlib
import importlib.util
import json
from pathlib import Path
import platform
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
MODULES = (
    'test_localisation', 'test_localisation_health',
    'test_localisation_uncertainty', 'test_localisation_guard',
    'test_localisation_recovery', 'test_localisation_resume',
    'test_localisation_scenarios', 'test_localisation_benchmark',
    'test_localisation_tuning', 'test_integration',
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Use a new output file; existing evidence is not overwritten')
    suite = unittest.TestSuite()
    for name in MODULES:
        module = importlib.import_module(name)
        if name == 'test_integration' and importlib.util.find_spec('cv2') is None:
            cls = module.IntegrationTests
            method = 'test_windows_marker_arguments_are_literal_forward_slash_paths'
            setattr(cls, method, unittest.skip('OpenCV is not installed')(getattr(cls, method)))
        suite.addTests(unittest.defaultTestLoader.loadTestsFromModule(module))
    sources = sorted(set(
        list((ROOT / 'localisation').glob('*.py'))
        + list((ROOT / 'integration').glob('*.py'))
        + [ROOT / 'controllers/robot_interface/robot_interface.py', Path(__file__)]
        + [ROOT / 'scripts' / (name + '.py') for name in MODULES]
        + [ROOT / 'scripts/benchmark_localisation.py', ROOT / 'scripts/tune_localisation.py']
    ))
    syntax_errors = []
    hashes = {}
    for path in sources:
        relative = path.relative_to(ROOT).as_posix()
        hashes[relative] = hashlib.sha256(path.read_bytes()).hexdigest()
        try:
            ast.parse(path.read_text(encoding='utf-8-sig'), filename=relative)
        except SyntaxError as error:
            syntax_errors.append({'file': relative, 'line': error.lineno, 'message': error.msg})
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    report = {
        'scope': 'offline localisation and shared-pipeline regression checks',
        'python': platform.python_version(),
        'tests_run': result.testsRun,
        'passed': result.testsRun - len(result.failures) - len(result.errors) - len(result.skipped),
        'skipped': [{'test': test.id(), 'reason': reason} for test, reason in result.skipped],
        'failures': [test.id() for test, _ in result.failures],
        'errors': [test.id() for test, _ in result.errors],
        'syntax_errors': syntax_errors,
        'source_sha256': hashes,
        'webots_run': False,
        'limits': 'Does not validate live motor commands, physical stopping, factory accuracy or full mission completion.',
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', encoding='utf-8') as handle:
        json.dump(report, handle, indent=2, allow_nan=False)
        handle.write('\n')
    print(f"{report['passed']} passed; {len(result.skipped)} skipped; "
          f"{len(result.failures)} failed; {len(result.errors)} errors; "
          f"{len(syntax_errors)} syntax errors")
    return 0 if result.wasSuccessful() and not syntax_errors else 1


if __name__ == '__main__':
    raise SystemExit(main())
