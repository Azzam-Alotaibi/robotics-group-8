"""Keep the body-prior five-room candidate scoped on the latest runtime."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from scripts.run_five_room_demo import prepare, ROOT


class FiveRoomLatestRuntimeTests(unittest.TestCase):
    def test_candidate_preserves_latest_heading_model_and_original_shared_settings(self):
        original = (ROOT/'config/inspection.json').read_bytes()
        with tempfile.TemporaryDirectory() as folder:
            destination = prepare(Path(folder)/'run', fast_test=True)
            settings = json.loads((destination/'config/inspection.json').read_text())
            self.assertTrue(settings['slam']['manhattan_heading'])
            self.assertTrue(settings['condition_body_prior'])
            self.assertFalse(settings['filter'].get('replace_still_scans', False))
            self.assertEqual(settings['max_keyframes'], 6000)
            self.assertEqual(settings['inspection']['linear_speed_m_s'], .24)
            self.assertEqual(settings['inspection']['radius_m'], .32)
            pins = json.loads((destination/'source-manifest.json').read_text())
            for name, digest in pins.items():
                self.assertEqual(hashlib.sha256((destination/name).read_bytes()).hexdigest(), digest)
        self.assertEqual((ROOT/'config/inspection.json').read_bytes(), original)


if __name__ == '__main__':
    unittest.main()
