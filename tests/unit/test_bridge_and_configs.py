"""Trusted Python around the core: unit conversion, config files, parsers, small helpers."""
import math
import os
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
GEN = REPO / 'generated'
sys.path.insert(0, str(GEN / 'common' / 'src'))

from pd_safety import core                              # noqa: E402
from pd_safety.config import GnssLimits, Limits, load_gnss, load_limits, load_stage  # noqa: E402
from pd_safety.messages import Request, Vehicle         # noqa: E402
from pd_safety.preflight import check_value, parse_params, position_check  # noqa: E402
from pd_safety.px4 import decode_mode, encode_mode      # noqa: E402
from pd_safety.runaway import RunawayDetector           # noqa: E402
from pd_tracker.control import velocity                 # noqa: E402

STAGES = sorted(GEN.glob('*/configs/stage*.toml'))


class Bridge(unittest.TestCase):
    def test_vehicle_conversion(self):
        v = Vehicle(heartbeat_age=0.1, pos_age=0.05, home_known=True, armed=True, in_air=True,
                    mode='OFFBOARD', pos_n=1.2345, pos_e=-2.0, alt=4.0, yaw=0.5, battery_pct=77,
                    battery_age=0.25)
        c = core.to_vehicle(v)
        self.assertEqual((c.heartbeatAge, c.posAge, c.posN, c.posE, c.alt, c.yaw, c.batteryPct,
                          c.batteryAge, c.batteryWarn),
                         (100, 50, 1234, -2000, 4000, 500, 77, 250, False))
        self.assertTrue(c.offboard)
        self.assertFalse(core.to_vehicle(Vehicle(mode='POSCTL')).offboard)

    def test_non_finite_telemetry_becomes_invalid(self):
        v = Vehicle(heartbeat_age=0.1, pos_age=0.0, home_known=True, pos_n=math.nan)
        self.assertEqual(core.to_vehicle(v).posAge, core.UNKNOWN_AGE_MS)
        self.assertEqual(core.to_vehicle(Vehicle()).heartbeatAge, core.UNKNOWN_AGE_MS)
        self.assertEqual(core.to_vehicle(Vehicle(battery_pct=None)).batteryPct, -1)
        self.assertEqual(core.to_vehicle(Vehicle(battery_pct=math.nan)).batteryPct, -1)
        self.assertEqual(core.to_vehicle(Vehicle()).batteryAge, core.UNKNOWN_AGE_MS)
        self.assertFalse(core.to_vehicle(Vehicle(battery_warn=1)).batteryWarn)   # only True counts

    def test_battery_unknown_stale_or_warning_brakes(self):
        """require_battery (default): no battery data, stale data or a PX4 warning -> never ACTIVE."""
        L = core.to_limits(Limits())
        good = dict(heartbeat_age=0.1, pos_age=0.05, home_known=True, armed=True, in_air=True,
                    mode='OFFBOARD', alt=4.0, battery_pct=80, battery_age=0.5)
        cases = {'ok': {}, 'unknown': {'battery_pct': None}, 'stale': {'battery_age': 6.0},
                 'never': {'battery_age': math.inf}, 'warn': {'battery_warn': True},
                 'low': {'battery_pct': 20}}
        for name, change in cases.items():
            with self.subTest(case=name):
                req = Request(1, 9.99, 't', 'ned', 0.1, 0.0)
                s, o = core.step(self.ready(L), 10.0, Vehicle(**{**good, **change}), req, L)
                phase = core.phase_name(o.phase)
                self.assertEqual(phase, 'ACTIVE' if name == 'ok' else 'LATCHED', (name, phase))
        lax = core.to_limits(Limits(require_battery=False))
        s, o = core.step(self.ready(lax, battery_pct=None), 10.0, Vehicle(**{**good, 'battery_pct': None}),
                         Request(1, 9.99, 't', 'ned', 0.1, 0.0), lax)
        self.assertEqual(core.phase_name(o.phase), 'ACTIVE')
        # OFFBOARD already on in the very first cycle: never ACTIVE, even when healthy
        s, o = core.step(core.init(), 10.0, Vehicle(**good), Request(1, 9.99, 't', 'ned', 0.1, 0.0), L)
        self.assertEqual(core.phase_name(o.phase), 'LATCHED')

    @staticmethod
    def ready(L, gl=None, **change):
        """State after one healthy cycle with the pilot flying (STANDBY, ready)."""
        v = dict(heartbeat_age=0.1, pos_age=0.05, home_known=True, armed=True, in_air=True,
                 mode='POSCTL', alt=4.0, battery_pct=80, battery_age=0.5,
                 gps_fix=3, satellites=12, gps_h_acc=0.8, gps_v_acc=1.5, gps_age=0.2)
        args = (core.init(), 9.95, Vehicle(**{**v, **change}), None, L) + ((gl,) if gl is not None else ())
        s, o = core.step(*args)
        assert core.phase_name(o.phase) == 'STANDBY' and o.cmd.is_Some, o
        return s

    def test_stick_conversion(self):
        """messages.Vehicle sticks -> core units; rubbish means "no stick data"."""
        v = core.to_vehicle(Vehicle(stick_z=0.5, stick_move=0.31, stick_age=0.1))
        self.assertEqual((v.stickZ, v.stickMove, v.stickAge), (500, 310, 100))
        v = core.to_vehicle(Vehicle(stick_z=-3.0, stick_move=7.0, stick_age=0.0))
        self.assertEqual((v.stickZ, v.stickMove), (-1000, 1000))
        for bad in (dict(stick_z=math.nan), dict(stick_move=math.inf), dict()):
            v = core.to_vehicle(Vehicle(**bad))
            self.assertEqual((v.stickZ, v.stickMove, v.stickAge), (0, 0, core.UNKNOWN_AGE_MS))

    def test_manual_control_decoding(self):
        """PX4's MANUAL_CONTROL -> throttle -1..1 and the largest roll/pitch/yaw deflection.
        A ground station's (another system) or another component's message is ignored."""
        from pymavlink.dialects.v20 import common as m
        from pd_safety.link import Link

        class Msg:
            def __init__(self, sysid, compid, x, y, z, r):
                self.x, self.y, self.z, self.r = x, y, z, r
                self._ids = (sysid, compid)

            def get_type(self):
                return 'MANUAL_CONTROL'

            def get_srcSystem(self):
                return self._ids[0]

            def get_srcComponent(self):
                return self._ids[1]
        link = Link.__new__(Link)
        link.target_system, link.seen, link.sticks = 1, {}, (0.0, 0.0)
        link._handle(Msg(255, 190, 900, 0, 1000, 0), 1.0)          # QGC gamepad, forwarded
        link._handle(Msg(1, 191, 900, 0, 1000, 0), 1.0)            # some other component
        self.assertEqual((link.sticks, link.seen), ((0.0, 0.0), {}))
        link._handle(Msg(1, m.MAV_COMP_ID_AUTOPILOT1, -100, 350, 750, 200), 2.0)
        self.assertEqual(link.sticks, (0.5, 0.35))
        self.assertEqual(link.seen, {'MANUAL_CONTROL': 2.0})

    def test_gnss_conversion_and_gate(self):
        g = core.to_gnss(Vehicle(gps_fix=3, satellites=12, gps_h_acc=0.8, gps_v_acc=1.5, gps_age=0.2))
        self.assertEqual((g.fixType, g.numSv, g.hAcc, g.vAcc, g.age), (3, 12, 800, 1500, 200))
        u = core.to_gnss(Vehicle(gps_fix=3.0, satellites=True, gps_h_acc=math.nan, gps_v_acc=-1))
        self.assertEqual((u.fixType, u.numSv, u.hAcc, u.vAcc, u.age),
                         (0, 0, core.UNKNOWN_ACC_MM, core.UNKNOWN_ACC_MM, core.UNKNOWN_AGE_MS))
        G = GnssLimits(required=True, min_satellites=10, max_h_acc=1.5)
        good = Vehicle(gps_fix=3, satellites=12, gps_h_acc=0.8, gps_v_acc=1.5, gps_age=0.2)
        self.assertTrue(core.gnss_ok(good, G))
        for change in ({'gps_fix': 2}, {'gps_fix': 7}, {'satellites': 9}, {'gps_h_acc': 1.6},
                       {'gps_v_acc': 4.1}, {'gps_age': 1.1}, {'gps_h_acc': math.inf}):
            with self.subTest(change=change):
                bad = Vehicle(**{**good.__dict__, **change})
                self.assertFalse(core.gnss_ok(bad, G))
        # ACTIVE only with a good fix when required; the same vehicle flies when not required
        L = core.to_limits(Limits())
        v = dict(heartbeat_age=0.1, pos_age=0.05, home_known=True, armed=True, in_air=True,
                 mode='OFFBOARD', alt=4.0, battery_pct=80, battery_age=0.5)
        req = Request(1, 9.99, 't', 'ned', 0.1, 0.0)
        for veh, gl, want in ((Vehicle(**v, **{k: good.__dict__[k] for k in ('gps_fix', 'satellites', 'gps_h_acc', 'gps_v_acc', 'gps_age')}), G, 'ACTIVE'),
                              (Vehicle(**v), G, 'LATCHED'),
                              (Vehicle(**v), GnssLimits(), 'ACTIVE')):
            gl = core.to_gnss_limits(gl)
            s, o = core.step(self.ready(L, gl), 10.0, veh, req, L, gl)
            self.assertEqual(core.phase_name(o.phase), want)

    def test_bad_gnss_config_refused(self):
        self.assertEqual(load_gnss({}), GnssLimits())
        for bad in ({'min_fix_type': 2}, {'min_satellites': 3}, {'max_h_acc': 0}, {'max_age': -1},
                    {'required': 'yes'}, {'min_satellites': 8.5}, {'max_v_acc': float('inf')},
                    {'bogus': 1}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                load_gnss(bad)
        for bad in ({'require_battery': 1}, {'battery_timeout': 0}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                load_limits(bad)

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
                    # outdoors the pilot may hand over again after a latch (user's choice,
                    # 2026-12-09); the core only goes LATCHED -> STANDBY with OFFBOARD off
                    self.assertEqual(stage.limits.allow_reengage, stage.name == 'flight_outdoor')
                    self.assertTrue(stage.limits.require_battery)
                    self.assertEqual(stage.gnss.required, stage.name == 'flight_outdoor')

    def test_indoor_is_manual_only(self):
        """Indoor stays manual-only (preflight demands an INVALID position, so no OFFBOARD) even
        though EKF2 now fuses the down-camera flow; PX4 arms without GPS on baro height, fence off,
        and the tracker computes the flow that the supervisor relays."""
        path = next(p for p in STAGES if p.parent.parent.name == 'flight_indoor')
        stage = load_stage(path)
        rules = dict(parse_params(path.parent / stage.preflight['params_file']))
        self.assertTrue(stage.preflight.get('manual_only'))
        self.assertEqual((rules['EKF2_OF_CTRL'], rules['EKF2_EV_CTRL'], rules['EKF2_HGT_REF'],
                          rules['COM_ARM_WO_GPS'], rules['GF_ACTION'], rules['SENS_FLOW_ROT']),
                         ('0', '4', '0', '1', '0', '0'))
        self.assertTrue(stage.raw['flow']['enabled'] and stage.raw['flow']['forward']
                        and stage.raw['flow']['ev'])
        for path in STAGES:
            if path.parent.parent.name != 'flight_indoor':
                self.assertFalse(load_stage(path).preflight.get('manual_only', False))

    def test_flight_stages_soft_vertical_accel(self):
        """A full stick must not slam the motors (bench-supply brownout 2026-12-06)."""
        for path in STAGES:
            stage = load_stage(path)
            if stage.name.startswith('flight_'):
                rules = dict(parse_params(path.parent / stage.preflight['params_file']))
                with self.subTest(stage=stage.name):
                    self.assertLessEqual(float(rules['MPC_ACC_UP_MAX']), 2.0)
                    self.assertLessEqual(float(rules['MPC_ACC_DOWN_MAX']), 2.0)

    def test_position_check(self):
        self.assertTrue(position_check({}, True)[0])
        self.assertFalse(position_check({}, False)[0])
        self.assertTrue(position_check({'manual_only': True}, False)[0])     # shadow only: GO
        self.assertFalse(position_check({'manual_only': True}, True)[0])     # hw changed: NO-GO

    def test_flight_stages_use_one_camera(self):
        """One down camera does YOLO and live video; a second source would fight it for the
        device (V4L2 streams to one process). Fixed by-id path, never /dev/videoN."""
        for path in STAGES:
            stage = load_stage(path)
            if stage.name.startswith('flight_'):
                with self.subTest(stage=stage.name):
                    self.assertNotIn('front_source', stage.tracker)
                    self.assertTrue(stage.tracker['down_source'].startswith('/dev/v4l/by-id/'))
                    # camera is mounted sideways: frames turn 90 deg left (CCW) before YOLO,
                    # control and video; both flight stages must agree (same airframe)
                    self.assertEqual(stage.tracker['rotation_deg'], 270)
                    # weights exist and match the provenance file written when they were trained
                    import hashlib, json
                    w = (path.parent / stage.tracker['weights']).resolve()
                    info = json.loads(w.with_suffix('.json').read_text())
                    self.assertEqual(hashlib.sha256(w.read_bytes()).hexdigest(), info['sha256'])
                    self.assertEqual(stage.tracker['imgsz'], info['imgsz'])

    def test_fence_margin_budget(self):
        """fence_margin >= e_pos + v*t_lat + k*v^2/(2a) on real-flight stages
        (derivation and measured k: not_safety_critical/common/docs/fence-margin.md)."""
        indoor_flow_error, t_lat, k = 0.30, 0.15, 2.0
        for path in STAGES:
            stage = load_stage(path)
            if not stage.name.startswith('flight_'):
                continue
            l = stage.limits
            e_pos = stage.gnss.max_h_acc if stage.gnss.required else indoor_flow_error
            need = e_pos + l.max_xy_speed * t_lat + k * l.max_xy_speed ** 2 / (2 * l.max_xy_accel)
            with self.subTest(stage=stage.name):
                self.assertGreaterEqual(l.fence_margin, need, f'{stage.name}: need {need:.2f} m')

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
    def test_read_pid_ignores_dead_and_zombie(self):
        # found by the SITL rc_loss flake: a mission that exited under a background shell stays
        # a zombie, os.kill(pid, 0) still succeeds, and fault_inject skipped its own requester
        import os, subprocess, tempfile, time
        from pd_safety.blackbox import read_pid
        with tempfile.TemporaryDirectory() as d:
            self.assertIsNone(read_pid(d, 'requester'))                     # no file
            (Path(d) / 'requester.pid').write_text(str(os.getpid()))
            self.assertEqual(read_pid(d, 'requester'), os.getpid())        # alive
            if not os.path.isdir('/proc'):
                return                         # zombie detection needs Linux /proc
            child = subprocess.Popen([sys.executable, '-c', 'pass'])       # exits, not reaped
            time.sleep(0.5)
            (Path(d) / 'requester.pid').write_text(str(child.pid))
            self.assertIsNone(read_pid(d, 'requester'))                     # zombie
            child.wait()
            self.assertIsNone(read_pid(d, 'requester'))                     # gone

    def test_pilot_input_matches_params_file(self):
        from pd_safety.preflight import pilot_input_check
        rc, joy = [('RC_MAP_KILL_SW', '>0')], [('COM_RC_IN_MODE', '1')]
        self.assertTrue(pilot_input_check({}, rc)[0])                            # default: rc
        self.assertFalse(pilot_input_check({}, joy)[0])                          # rc without kill
        self.assertTrue(pilot_input_check({'pilot_input': 'joystick'}, joy)[0])
        self.assertFalse(pilot_input_check({'pilot_input': 'joystick'}, rc)[0])
        self.assertFalse(pilot_input_check({'pilot_input': 'joystick'}, joy + rc)[0])
        self.assertFalse(pilot_input_check({'pilot_input': 'gamepad'}, joy)[0])
        self.assertTrue(pilot_input_check({'require_rc': False}, [])[0])         # SITL
        for path in STAGES:                                                      # real files
            stage = load_stage(path)
            rules = parse_params(path.parent / stage.preflight['params_file'])
            with self.subTest(stage=stage.name):
                self.assertTrue(pilot_input_check(stage.preflight, rules)[0])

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

    def test_request_parse_only_raises_value_error(self):
        """Found by tests/long/fuzz.py: these used to raise OverflowError / RecursionError,
        which the supervisor did not catch, so one UDP packet could kill it."""
        for bad in [b'{"seq":Infinity,"stamp":1,"source":"s","frame":"ned","vx":0,"vy":0}',
                    b'{"seq":1e400,"stamp":1,"source":"s","frame":"ned","vx":0,"vy":0}',
                    b'{"seq":NaN,"stamp":1,"source":"s","frame":"ned","vx":0,"vy":0}',
                    b'{"seq":1.5,"stamp":1,"source":"s","frame":"ned","vx":0,"vy":0}',
                    b'{"seq":true,"stamp":1,"source":"s","frame":"ned","vx":0,"vy":0}',
                    b'[' * 4000, b'[1]', b'"str"', b'null', b'\xff\xfe', b'{' * 5000]:
            with self.subTest(packet=bad[:40]), self.assertRaises(ValueError):
                Request.parse(bad)

    def test_bad_limits_refused_with_clear_error(self):
        from pd_safety.config import load_limits
        for bad in [{'max_xy_speed': math.inf}, {'max_xy_speed': math.nan}, {'rate_hz': 0},
                    {'fence_north': [1.0]}, {'alt_max': 'high'}]:
            with self.subTest(limits=bad), self.assertRaises(ValueError):
                load_limits(bad)

    def test_param_encoding_roundtrip(self):
        from pymavlink import mavutil
        from pd_safety.link import decode_param, encode_param
        m = mavutil.mavlink
        for value, ptype in [(921600, m.MAV_PARAM_TYPE_INT32), (102, m.MAV_PARAM_TYPE_INT32),
                             (-1, m.MAV_PARAM_TYPE_INT32), (0.3, m.MAV_PARAM_TYPE_REAL32)]:
            self.assertAlmostEqual(decode_param(encode_param(value, ptype), ptype), value, places=6)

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

    def test_control_direction_and_limits(self):
        """The Python shell around Guidance.dfy: units, signs, bad input."""
        kw = dict(hfov=0.85, gain=0.5, max_speed=0.3, dead_zone=0.15)
        # rotated frame 480 x 640, 1.5 m up. 100 px right -> 0.141 m/s right, nothing forward
        f, r, e = velocity((340, 320), 480, 640, 1.5, **kw)
        self.assertEqual(f, 0.0)
        self.assertAlmostEqual(r, 0.141, places=2)
        self.assertAlmostEqual(e, 100 / 480, places=6)
        fl, rl, _ = velocity((140, 320), 480, 640, 1.5, **kw)
        self.assertEqual((fl, rl), (0.0, -r))                      # mirror image
        f, r, _ = velocity((240, 170), 480, 640, 1.5, **kw)        # above the centre = ahead
        self.assertGreater(f, 0)
        self.assertEqual(r, 0.0)
        f, r, _ = velocity((240, 470), 480, 640, 1.5, **kw)        # below = behind
        self.assertLess(f, 0)
        # every corner: towards the ball, never faster than max_speed, never zero
        for cx, cy, sf, sr in ((0, 0, 1, -1), (480, 0, 1, 1), (0, 640, -1, -1), (480, 640, -1, 1)):
            f, r, _ = velocity((cx, cy), 480, 640, 3.0, **kw)
            self.assertGreater(f * sf, 0)
            self.assertGreater(r * sr, 0)
            self.assertLessEqual(math.hypot(f, r), 0.3 + 1e-9)
            self.assertGreater(math.hypot(f, r), 0.3 * 15 / 16 - 0.01)    # LimitNormTight
        # twice as high -> twice the ground distance -> twice the speed (below the limit)
        lo = velocity((340, 320), 480, 640, 0.6, **kw)[1]
        hi = velocity((340, 320), 480, 640, 1.2, **kw)[1]
        self.assertAlmostEqual(hi, 2 * lo, delta=0.002)
        # bad input: stand still
        nan, inf = float('nan'), float('inf')
        for bad in (((nan, 320), 480, 640, 1.5), ((340, inf), 480, 640, 1.5),
                    ((340, 320), 0, 640, 1.5), ((340, 320), 480, 640, nan),
                    ((340, 320), 480, 640, 0.0), ((340, 320), 480, 640, -2.0),
                    ((900, 320), 480, 640, 1.5), ((-5, 320), 480, 640, 1.5)):
            self.assertEqual(velocity(*bad, **kw)[:2], (0.0, 0.0), bad)
        for badkw in (dict(kw, hfov=0.0), dict(kw, hfov=nan), dict(kw, gain=-1.0),
                      dict(kw, max_speed=0.0), dict(kw, dead_zone=0.6)):
            self.assertEqual(velocity((340, 320), 480, 640, 1.5, **badkw)[:2], (0.0, 0.0), badkw)



try:
    import cv2  # noqa: F401
    HAVE_CV2 = True
except ImportError:
    HAVE_CV2 = False


@unittest.skipUnless(HAVE_CV2, 'needs OpenCV (tracker venv)')
class TrackerCamera(unittest.TestCase):
    @unittest.skipUnless(os.path.isdir('/proc'), 'needs Linux /proc')
    def test_device_holders_names_the_other_process(self):
        import subprocess, tempfile
        from pd_tracker.camera import device_holders
        with tempfile.NamedTemporaryFile() as f:
            self.assertEqual(device_holders(f.name), [])     # our own fd does not count
            child = subprocess.Popen([sys.executable, '-c',
                                      f'f = open({f.name!r}); import time; time.sleep(30)'])
            try:
                for _ in range(50):
                    found = device_holders(f.name)
                    if found:
                        break
                    import time; time.sleep(0.1)
                self.assertEqual([p for p, _ in found], [child.pid])
            finally:
                child.kill(); child.wait()

    def test_missing_camera_reports_and_closes(self):
        import time
        from pd_tracker.camera import CaptureSource
        src = CaptureSource('/dev/video-does-not-exist')
        for _ in range(50):
            if src.error:
                break
            time.sleep(0.05)
        self.assertIn('not found', src.error)
        self.assertIsNone(src.latest())
        t = time.monotonic()
        src.close()
        self.assertLess(time.monotonic() - t, 1.5)
        self.assertFalse(src.thread.is_alive())

    def test_web_server_shares_one_camera(self):
        import json, threading, time, urllib.error, urllib.request
        import numpy as np
        from pd_tracker.app import Shared, make_server, serve
        from pd_tracker.camera import Source

        class Fake(Source):
            pass
        down = Fake()
        down._put(np.zeros((48, 64, 3), np.uint8))
        server = make_server('127.0.0.1', 0)
        port = server.server_address[1]
        self.assertIsInstance(make_server('127.0.0.1', port), OSError)   # port taken
        stop = threading.Event()
        serve(server, Shared(), {'down': down}, stop)
        base = f'http://127.0.0.1:{port}'
        try:
            snap = urllib.request.urlopen(base + '/snapshot.jpg', timeout=3).read()
            self.assertEqual(snap[:2], b'\xff\xd8')                      # JPEG
            down.error = 'camera busy, held by pid 1 (x)'
            health = json.load(urllib.request.urlopen(base + '/health', timeout=3))
            self.assertEqual(health['camera_error'], {'down': down.error})
            self.assertIsNone(health['stream'])                          # no stream_host
            self.assertIn(b'/snapshot.jpg', urllib.request.urlopen(base + '/', timeout=3).read())
            for gone in ('/raw.mjpg', '/down.mjpg'):                     # video goes to QGC now
                with self.assertRaises(urllib.error.HTTPError):
                    urllib.request.urlopen(base + gone, timeout=3)
        finally:
            stop.set()
            server.shutdown()
            server.server_close()


    def test_stream_pipeline(self):
        from pd_tracker.stream import pipeline
        h264 = pipeline(480, 640, '192.168.0.5', 5600, 'h264', 1500, 15)
        self.assertEqual(h264[0], 'gst-launch-1.0')
        for part in ('width=480', 'height=640', 'framerate=15/1', 'x264enc', 'rtph264pay',
                     'host=192.168.0.5', 'port=5600', 'bitrate=1500', 'key-int-max=15'):
            self.assertIn(part, h264)
        h265 = pipeline(480, 640, '192.168.0.5', 5600, 'h265')
        self.assertIn('x265enc', h265)
        self.assertIn('rtph265pay', h265)
        with self.assertRaises(ValueError):
            pipeline(480, 640, '192.168.0.5', 5600, 'mjpeg')
        with self.assertRaises(ValueError):
            pipeline(480, 640, '', 5600)

    def test_stream_survives_missing_encoder(self):
        import numpy as np, shutil, time
        from pd_tracker.stream import UdpStream
        s = UdpStream('127.0.0.1', 5999, 'h264', 500, 15)
        try:
            s.put(np.zeros((64, 48, 3), np.uint8))
            time.sleep(0.3)
            if shutil.which('gst-launch-1.0') is None:
                self.assertEqual(s.describe()['error'], 'gst-launch-1.0 not found')
            self.assertEqual(s.describe()['to'], 'udp://127.0.0.1:5999')
        finally:
            t = time.monotonic()
            s.close()
            self.assertLess(time.monotonic() - t, 3.0)

    def test_stage_stream_settings(self):
        from pd_tracker.stream import CODECS
        for path in STAGES:
            tr = load_stage(path).tracker
            with self.subTest(stage=path.name):
                self.assertIn(tr.get('stream_codec', 'h264'), CODECS)
                self.assertIn(tr.get('stream_view', 'down'), ('down', 'front'))


if __name__ == '__main__':
    unittest.main()
