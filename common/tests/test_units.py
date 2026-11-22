"""Small pure units + every stage config / params file in the repository."""
import unittest
from pathlib import Path

from pd_safety.config import load_stage
from pd_safety.messages import Request
from pd_safety.preflight import check_value, parse_params
from pd_safety.px4 import decode_mode, encode_mode
from pd_safety.runaway import RunawayDetector

REPO = Path(__file__).resolve().parents[2]
STAGES = sorted(REPO.glob('*/configs/stage*.toml'))


class PureUnits(unittest.TestCase):
    def test_px4_modes_roundtrip(self):
        for name, expect in [('OFFBOARD', 'OFFBOARD'), ('POSCTL', 'POSCTL'),
                             ('HOLD', 'AUTO.LOITER'), ('RTL', 'AUTO.RTL'), ('LAND', 'AUTO.LAND')]:
            self.assertEqual(decode_mode(encode_mode(name)), expect)

    def test_request_parse_rejects_bad(self):
        good = Request(1, 1.0, 's', 'body', 0.1, 0.2).to_bytes()
        self.assertEqual(Request.parse(good).vy, 0.2)
        for bad in [b'{"seq":1,"stamp":1,"source":"s","frame":"xyz","vx":0,"vy":0}',
                    b'{"seq":1,"stamp":1,"source":"s","frame":"ned","vx":NaN,"vy":0}',
                    b'not json']:
            with self.assertRaises((ValueError, KeyError)):
                Request.parse(bad)

    def test_runaway(self):
        d = RunawayDetector(window=2.0, growth=1.6)
        hits = [d.update(i * 0.1, 0.1 + 0.02 * i, 0.5) for i in range(25)]
        self.assertTrue(any(hits))
        d = RunawayDetector()
        self.assertFalse(any(d.update(i * 0.1, 0.3 - 0.01 * i, 0.5) for i in range(25)))
        d = RunawayDetector()
        self.assertFalse(any(d.update(i * 0.1, 0.1 + 0.02 * i, 0.0) for i in range(25)))

    def test_check_value(self):
        self.assertTrue(check_value(5, '5')[0])
        self.assertTrue(check_value(1.0, '1')[0])
        self.assertFalse(check_value(4, '5')[0])
        self.assertTrue(check_value(7, '>0')[0])
        self.assertFalse(check_value(0, '>0')[0])
        self.assertTrue(check_value(3, '!=0')[0])
        self.assertFalse(check_value(3, 'TODO')[0])
        self.assertFalse(check_value(None, '1')[0])

    def test_control(self):
        try:
            from pd_tracker.control import velocity
        except ImportError:
            self.skipTest('no OpenCV/numpy needed? control is pure; import failed')
        self.assertEqual(velocity(None, 640, 480, 4)[:2], (0.0, 0.0))
        self.assertEqual(velocity((330, 250), 640, 480, 4)[:2], (0.0, 0.0))   # dead zone
        f, r, _ = velocity((320, 0), 640, 480, 4)
        self.assertGreater(f, 0)
        self.assertAlmostEqual(r, 0)
        f, r, _ = velocity((640, 240), 640, 480, 40)
        self.assertAlmostEqual(r, 0.7)


class RepoConfigs(unittest.TestCase):
    def test_found_all_stages(self):
        names = {p.parent.parent.name for p in STAGES}
        self.assertTrue({'SITL', 'HITL', 'flight_indoor', 'flight_outdoor'} <= names, names)

    def test_stage_configs_valid_and_params_parse(self):
        for path in STAGES:
            with self.subTest(stage=path.parent.parent.name):
                stage = load_stage(path)
                params = path.parent / stage.preflight.get('params_file', 'px4.params')
                rules = dict(parse_params(params))
                self.assertIn('COM_OF_LOSS_T', rules)
                self.assertIn('COM_OBL_RC_ACT', rules)
                for wp in stage.mission.get('waypoints', []):
                    from pd_safety.mission import validate
                    self.assertEqual(validate(stage, [tuple(wp)]), [])

    def test_real_stages_are_strict(self):
        for path in STAGES:
            stage = load_stage(path)
            if path.parent.parent.name.startswith('flight_'):
                with self.subTest(stage=stage.name):
                    self.assertFalse(stage.allow_sim_pilot)
                    self.assertTrue(stage.preflight.get('required'))
                    self.assertTrue(stage.preflight.get('require_rc', True))
                    self.assertFalse(stage.limits.allow_reengage)


if __name__ == '__main__':
    unittest.main()
