"""Pin a factory template: v4 scene assets + the project's current runtime source."""
import hashlib, json, shutil, sys
from pathlib import Path
scene, project, dest = map(Path, sys.argv[1:4])
if dest.exists(): raise SystemExit('destination exists')
shutil.copytree(scene, dest, ignore=shutil.ignore_patterns('__pycache__', 'logs', '*.wbproj', 'runtime.ini'))
RUNTIME = ('integration', 'slam', 'localisation', 'perception', 'simulated_sensors', 'temperature_mapping')
for name in RUNTIME:
    shutil.rmtree(dest / name, ignore_errors=True)
    shutil.copytree(project / name, dest / name, ignore=shutil.ignore_patterns('__pycache__', 'tests', '*.pyc'))
shutil.copy2(project / 'controllers/robot_interface/robot_interface.py',
             dest / 'controllers/robot_interface/implementation.txt')
# keep the scene's own marker table (6 marked rooms, 12 signs)
shutil.copy2(scene / 'perception/marker_ids.json', dest / 'perception/marker_ids.json')
for stale in ('source-manifest.json', 'geometry-check.json', 'screenshot-selection.json', 'outer-roads-change.json'):
    (dest / stale).unlink(missing_ok=True)
pins = {p.relative_to(dest).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
        for folder in RUNTIME + ('controllers', 'config', 'worlds', 'evaluation')
        for p in sorted((dest / folder).rglob('*')) if p.is_file()}
(dest / 'source-manifest.json').write_text(json.dumps(pins, indent=2), encoding='utf-8')
print(len(pins), 'pinned files')
