"""The factory runner's --noise option writes the level into the run's own config."""
import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scripts.run_factory_layout import use_noise
from simulated_sensors.lidar_noise import LidarNoise
from simulated_sensors.odometry_noise import OdometryNoise


def run_folder(folder):
    """A run folder with the noise file as the repository ships it."""
    run = Path(folder)
    (run / 'config').mkdir()
    noise = run / 'config' / 'noise.json'
    noise.write_text(json.dumps({'odometry_level': 'none', 'lidar_level': 'none', 'seed': 1}), encoding='utf-8')
    manifest = {'config/noise.json': hashlib.sha256(noise.read_bytes()).hexdigest()}
    (run / 'source-manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
    return run, noise


class FactoryNoiseTests(unittest.TestCase):
    def test_both_sensors_get_the_level_and_the_seed_is_kept(self):
        with tempfile.TemporaryDirectory() as folder:
            run, noise = run_folder(folder)
            use_noise(run, 'low')
            self.assertEqual(json.loads(noise.read_text(encoding='utf-8')),
                             {'odometry_level': 'low', 'lidar_level': 'low', 'seed': 1})

    def test_the_controller_loaders_read_it_as_noise(self):
        with tempfile.TemporaryDirectory() as folder:
            run, noise = run_folder(folder)
            self.assertEqual((OdometryNoise.from_config(noise).k, LidarNoise.from_config(noise).k), (0.0, 0.0))
            use_noise(run, 'low')
            self.assertGreater(OdometryNoise.from_config(noise).k, 0.0)
            self.assertGreater(LidarNoise.from_config(noise).k, 0.0)

    def test_the_run_fingerprint_follows_the_new_file(self):
        # the audit compares these fingerprints with the files it finds
        with tempfile.TemporaryDirectory() as folder:
            run, noise = run_folder(folder)
            use_noise(run, 'medium')
            manifest = json.loads((run / 'source-manifest.json').read_text(encoding='utf-8'))
            self.assertEqual(manifest['config/noise.json'], hashlib.sha256(noise.read_bytes()).hexdigest())


if __name__ == '__main__':
    unittest.main()
