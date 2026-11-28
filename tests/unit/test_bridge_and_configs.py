"""Trusted Python around the core: unit conversion, config files, parsers, small helpers."""
import math
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
GEN = REPO / 'generated'
sys.path.insert(0, str(GEN / 'common' / 'src'))

from pd_safety import core                              # noqa: E402
from pd_safety.config import Limits, load_stage         # noqa: E402
from pd_safety.messages import Request, Vehicle         # noqa: E402
from pd_safety.preflight import check_value, parse_params  # noqa: E402
from pd_safety.px4 import decode_mode, encode_mode      # noqa: E402
from pd_safety.runaway import RunawayDetector           # noqa: E402
from pd_tracker.control import velocity                 # noqa: E402

STAGES = sorted(GEN.glob('*/configs/stage*.toml'))


class Bridge(unittest.TestCase):
    def test_vehicle_conversion(self):
        v = Vehicle(heartbeat_age=0.1, pos_age=0.05, home_known=True, armed=True, in_air=True,
                    mode='OFFBOARD', pos_n=1.2345, pos_e=-2.0, alt=4.0, yaw=0.5, battery_pct=77)
        c = core.to_vehicle(v)
        self.assertEqual((c.heartbeatAge, c.posAge, c.posN, c.posE, c.alt, c.yaw, c.batteryPct),
                         (100, 50, 1234, -2000, 4000, 500, 77))
        self.assertTrue(c.offboard)
        self.assertFalse(core.to_vehicle(Vehicle(mode='POSCTL')).offboard)

    def test_non_finite_telemetry_becomes_invalid(self):
        v = Vehicle(heartbeat_age=0.1, pos_age=0.0, home_known=True, pos_n=math.nan)
        self.assertEqual(core.to_vehicle(v).posAge, core.UNKNOWN_AGE_MS)
        self.assertEqual(core.to_vehicle(Vehicle()).heartbeatAge, core.UNKNOWN_AGE_MS)
        self.assertEqual(core.to_vehicle(Vehicle(battery_pct=None)).batteryPct, -1)

    def test_config_problems_come_from_core(self):
        self.assertEqual(core.config_problems(Limits()), [])
        bad = Limits(alt_min=5.0, alt_target=4.0, fence_margin=20.0)
        self.assertEqual(core.config_problems(bad),
                         ['AltitudeOrder', 'FenceNorthTooNarrow', 'FenceEastTooNarrow'])

    def test_nested_in_px4(self):
        l = Limits()   # corner sqrt(8^2+12^2) = 14.4 m, top 6.7 m, 0.7 m/s
        self.assertTrue(core.nested_in_px4(l, 20, 10, 3.0))
        self.assertFalse(core.nested_in_px4(l, 14, 10, 3.0))
        self.assertFalse(core.nested_in_px4(l, 20, 6.5, 3.0))
        self.assertFalse(core.nested_in_px4(l, 20, 10, 0.7))
        self.assertFalse(core.nested_in_px4(l, math.nan, 10, 3.0))

    def test_command_and_names(self):
        import SafetyCore
        cmd = SafetyCore.Option_Some(SafetyCore.Command_Command(700, -350, 100, 1571))
        self.assertEqual(core.command_si(cmd), {'vn': 0.7, 've': -0.35, 'vd': 0.1, 'yaw': 1.571})
        self.assertIsNone(core.command_si(SafetyCore.Option_None()))
        self.assertEqual(core.reason_text(SafetyCore.Reason_Fault(SafetyCore.HealthProblem_BatteryLow())),
                         'Fault(BatteryLow)')
        self.assertEqual(core.phase_name(SafetyCore.Phase_Braking()), 'BRAKING')


class Configs(unittest.TestCase):
    def test_found_all_stages(self):
        names = {p.parent.parent.name for p in STAGES}
        self.assertTrue({'SITL', 'HITL', 'flight_indoor', 'flight_outdoor'} <= names, names)

    def test_stage_configs_valid_and_params_parse(self):
        from pd_safety.mission import validate
        for path in STAGES:
            with self.subTest(stage=path.parent.parent.name):
                stage = load_stage(path)                       # raises if core rejects limits
                rules = dict(parse_params(path.parent / stage.preflight.get('params_file', 'px4.params')))
                for name in ('COM_OF_LOSS_T', 'COM_OBL_RC_ACT', 'GF_MAX_HOR_DIST',
                             'GF_MAX_VER_DIST', 'MPC_XY_VEL_MAX'):
                    self.assertIn(name, rules)
                for wp in stage.mission.get('waypoints', []):
                    self.assertEqual(validate(stage, [tuple(wp)]), [])

    def test_real_stages_are_strict(self):
        for path in STAGES:
            if path.parent.parent.name.startswith('flight_'):
                stage = load_stage(path)
                with self.subTest(stage=stage.name):
                    self.assertFalse(stage.allow_sim_pilot)
                    self.assertTrue(stage.preflight.get('required'))
                    self.assertTrue(stage.preflight.get('require_rc', True))
                    self.assertFalse(stage.limits.allow_reengage)

    def test_nested_with_own_params(self):
        """Each stage's supervisor envelope fits inside the PX4 limits in its params file."""
        for path in STAGES:
            stage = load_stage(path)
            rules = dict(parse_params(path.parent / stage.preflight['params_file']))
            with self.subTest(stage=stage.name):
                self.assertTrue(core.nested_in_px4(stage.limits, float(rules['GF_MAX_HOR_DIST']),
                                                   float(rules['GF_MAX_VER_DIST']),
                                                   float(rules['MPC_XY_VEL_MAX'])))


class Helpers(unittest.TestCase):
    def test_px4_modes_roundtrip(self):
        for name, expect in [('OFFBOARD', 'OFFBOARD'), ('POSCTL', 'POSCTL'),
                             ('HOLD', 'AUTO.LOITER'), ('RTL', 'AUTO.RTL'), ('LAND', 'AUTO.LAND')]:
            self.assertEqual(decode_mode(encode_mode(name)), expect)

    def test_request_parse(self):
        good = Request(1, 1.0, 's', 'ned', 0.1, 0.2).to_bytes()
        self.assertEqual(Request.parse(good).vy, 0.2)
        for bad in [Request(1, 1.0, 's', 'body', 0.1, 0.2).to_bytes(),
                    b'{"seq":1,"stamp":1,"source":"s","frame":"ned","vx":NaN,"vy":0}',
                    b'not json']:
            with self.assertRaises((ValueError, KeyError)):
                Request.parse(bad)

    def test_check_value(self):
        self.assertTrue(check_value(5, '5')[0])
        self.assertFalse(check_value(4, '5')[0])
        self.assertTrue(check_value(7, '>0')[0])
        self.assertFalse(check_value(3, 'TODO')[0])
        self.assertFalse(check_value(None, '1')[0])

    def test_runaway(self):
        d = RunawayDetector(window=2.0, growth=1.6)
        self.assertTrue(any(d.update(i * 0.1, 0.1 + 0.02 * i, 0.5) for i in range(25)))
        d = RunawayDetector()
        self.assertFalse(any(d.update(i * 0.1, 0.3 - 0.01 * i, 0.5) for i in range(25)))

    def test_control(self):
        self.assertEqual(velocity(None, 640, 480, 4)[:2], (0.0, 0.0))
        self.assertEqual(velocity((330, 250), 640, 480, 4)[:2], (0.0, 0.0))   # dead zone
        f, r, _ = velocity((320, 0), 640, 480, 4)
        self.assertGreater(f, 0)


if __name__ == '__main__':
    unittest.main()
