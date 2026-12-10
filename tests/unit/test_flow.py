"""Down-camera optical flow: estimator signs and scale, the supervisor relay, MAVLink encoding."""
import json
import math
import socket
import sys
import time
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
GEN = REPO / 'generated'
sys.path.insert(0, str(GEN / 'common' / 'src'))

try:                                                        # CI has no OpenCV: skip, like the
    import cv2                                              # tracker tests in test_bridge_and_configs
    import numpy as np
except ImportError:
    raise unittest.SkipTest('needs OpenCV (tracker venv)')

import pd_safety                                            # noqa: E402,F401 (MAVLink 2 first)
from pd_safety.config import UDP_DEFAULTS, load_stage       # noqa: E402
from pd_safety.flow_ev import FlowToVelocity, GyroHistory  # noqa: E402
from pd_safety.supervisor import FlowInbox                  # noqa: E402
from pd_tracker.flow import FlowEstimator, Odometry, focal_px  # noqa: E402

HFOV = 1.2
RNG = np.random.default_rng(7)
FLOOR = cv2.cvtColor(cv2.GaussianBlur((RNG.random((1600, 1600)) * 255).astype(np.uint8),
                                      (0, 0), 2.0), cv2.COLOR_GRAY2BGR)


def view(cx, cy, yaw_deg=0.0, w=640, h=480):
    """Camera image of the textured floor centred at (cx, cy), image top = nose."""
    M = cv2.getRotationMatrix2D((cx, cy), yaw_deg, 1.0)
    M[0, 2] += w / 2 - cx
    M[1, 2] += h / 2 - cy
    return cv2.warpAffine(FLOOR, M, (w, h))


def pair(a, b, dt=1 / 15):
    est = FlowEstimator(HFOV)
    assert est.update(0.0, view(*a)) is None
    return est.update(dt, view(*b))


def px(rad, width=640):
    return rad * focal_px(width, HFOV)


class Estimator(unittest.TestCase):
    def test_moving_right_gives_negative_x(self):
        s = pair((800, 800), (806, 800))          # camera 6 px right -> floor slides left
        self.assertAlmostEqual(px(s.x), -6.0, delta=0.15)
        self.assertAlmostEqual(px(s.y), 0.0, delta=0.15)
        self.assertGreater(s.quality, 200)

    def test_moving_forward_gives_positive_y(self):
        s = pair((800, 800), (800, 794))          # camera 6 px toward the nose (image top)
        self.assertAlmostEqual(px(s.y), 6.0, delta=0.15)
        self.assertAlmostEqual(px(s.x), 0.0, delta=0.15)

    def test_yaw_does_not_leak_into_flow(self):
        s = pair((800, 800, 0.0), (800, 800, 4.0))
        self.assertLess(abs(px(s.x)) + abs(px(s.y)), 0.3)
        self.assertAlmostEqual(math.degrees(s.yaw), -4.0, delta=0.1)

    def test_dt_and_rate(self):
        s = pair((800, 800), (806, 800), dt=0.05)
        self.assertEqual(s.dt_us, 50000)
        self.assertAlmostEqual(s.rate()[0], s.x / 0.05)

    def test_featureless_floor_has_zero_quality(self):
        est = FlowEstimator(HFOV)
        flat = np.full((480, 640, 3), 128, np.uint8)
        est.update(0.0, flat)
        s = est.update(0.1, flat)
        self.assertEqual((s.quality, s.x, s.y), (0, 0.0, 0.0))

    def test_gap_or_size_change_restarts(self):
        est = FlowEstimator(HFOV, max_gap=0.5)
        est.update(0.0, view(800, 800))
        self.assertIsNone(est.update(1.0, view(800, 800)))      # gap > max_gap
        self.assertIsNotNone(est.update(1.05, view(802, 800)))
        self.assertIsNone(est.update(1.10, view(802, 800, w=320, h=240)))   # size change
        self.assertIsNone(est.update(1.10, view(802, 800, w=320, h=240)))   # same stamp

    def test_bad_hfov_rejected(self):
        with self.assertRaises(ValueError):
            FlowEstimator(0.0)

    def test_odometry_recovers_square_path(self):
        est, odo = FlowEstimator(HFOV), Odometry()
        f = focal_px(640, HFOV)                    # px per metre at 1 m height
        cx, cy, t = 800.0, 800.0, 0.0
        est.update(t, view(cx, cy))
        for dx, dy in [(0, -1)] * 20 + [(1, 0)] * 20:          # 0.5 m forward, 0.5 m right
            cx, cy, t = cx + dx * f / 40, cy + dy * f / 40, t + 1 / 15
            odo.add(est.update(t, view(cx, cy)), 1.0)
        self.assertAlmostEqual(odo.x, 0.5, delta=0.03)
        self.assertAlmostEqual(odo.y, 0.5, delta=0.03)


class Relay(unittest.TestCase):
    GOOD = {'t': 10.0, 'dt_us': 66000, 'x': 0.01, 'y': -0.02, 'q': 200, 'n': 50}

    def check(self, **change):
        return FlowInbox.check({**self.GOOD, **change}, 10.1, 0.3, 9.0)

    def test_valid_sample_passes(self):
        self.assertEqual(self.check(), (66000, 0.01, -0.02, 200, 10.0))

    def test_rejections(self):
        for change in ({'t': 9.5}, {'t': 10.2}, {'dt_us': 500}, {'dt_us': 66000.0},
                       {'dt_us': True}, {'q': 256}, {'q': 1.5}, {'q': True},
                       {'x': math.nan}, {'y': 1.5}, {'x': 'a'}):
            with self.subTest(change=change):
                self.assertIsInstance(self.check(**change), str)
        self.assertIsInstance(FlowInbox.check({'t': 10.0}, 10.1, 0.3, 9.0), str)
        self.assertIsInstance(FlowInbox.check([1, 2], 10.1, 0.3, 9.0), str)
        self.assertIsInstance(FlowInbox.check(self.GOOD, 10.1, 0.3, 10.0), str)  # not newer

    def test_forward_sends_valid_and_counts_drops(self):
        class FakeLink:
            def __init__(self):
                self.sent = []

            def send_optical_flow(self, *a):
                self.sent.append(a)

        inbox = FlowInbox(0)
        port = inbox.sock.getsockname()[1]
        out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        now = time.monotonic()
        for d in ({**self.GOOD, 't': now - 0.05}, {**self.GOOD, 't': now - 0.04, 'q': 999},
                  {**self.GOOD, 't': now - 0.03}):
            out.sendto(json.dumps(d).encode(), ('127.0.0.1', port))
        out.sendto(b'not json', ('127.0.0.1', port))
        time.sleep(0.05)
        link = FakeLink()
        rejected = inbox.forward(link, time.monotonic())
        self.assertEqual(len(link.sent), 2)
        self.assertEqual((inbox.sent, inbox.dropped, len(rejected)), (2, 2, 2))


def gyro_const(p, q, t_end=20.0):
    g = GyroHistory()
    for i in range(int(t_end * 50) + 1):            # 50 Hz, FC boot clock == ours + 100 s
        g.add(100.0 + i / 50, i * 20, p, q)
    return g


class FlowEv(unittest.TestCase):
    """flow -> body velocity (flow_ev.py): gyro compensation, signs, height, rejections."""
    def conv(self):
        c = FlowToVelocity(cam_height=0.1, gyro_lag_s=0.067)
        c.update_ground(-0.5, True)                  # landed at z = -0.5 (NED)
        return c

    def test_gyro_clock_mapping_uses_least_delayed_message(self):
        g = GyroHistory()
        g.add(10.050, 0, 0.0, 0.0)                    # 50 ms queued
        g.add(10.021, 20, 1.0, 2.0)                   # 1 ms: the true offset is 10.000
        self.assertAlmostEqual(g.offset, 10.001, places=6)
        self.assertEqual(g.mean(10.015, 10.025), (1.0, 2.0))
        self.assertIsNone(g.mean(11.0, 11.1))         # not covered

    def test_gyro_history_restarts_after_fc_reboot(self):
        g = gyro_const(0.3, 0.0, t_end=5.0)
        g.add(200.0, 10, 0.0, 0.0)                    # boot clock went back: FC rebooted
        self.assertEqual(len(g.buf), 1)
        self.assertAlmostEqual(g.offset, 199.99)

    def test_pure_rotation_gives_zero_velocity(self):
        c, g = self.conv(), gyro_const(0.4, -0.3)
        dt = 0.066
        r = c.convert(119.5, 66000, 0.4 * dt, -0.3 * dt, 255, -1.5, g)   # flow == gyro
        self.assertAlmostEqual(r[0], 0.0, places=6)
        self.assertAlmostEqual(r[1], 0.0, places=6)
        self.assertAlmostEqual(r[3], 1.1)            # h = (-0.5 - -1.5) + 0.1

    def test_translation_signs_and_scale(self):
        c, g = self.conv(), gyro_const(0.0, 0.0)
        # forward 0.5 m/s at h 1.1: flow y = +0.5/1.1 rad/s; right 0.2 m/s: flow x = -0.2/1.1
        r = c.convert(119.5, 50000, -0.2 / 1.1 * 0.05, 0.5 / 1.1 * 0.05, 200, -1.5, g)
        self.assertAlmostEqual(r[0], 0.5, places=6)
        self.assertAlmostEqual(r[1], 0.2, places=6)
        self.assertGreater(r[2], 0.05)

    def test_rejections(self):
        c, g = self.conv(), gyro_const(0.0, 0.0)
        self.assertIsInstance(c.convert(119.5, 66000, 0, 0, 49, -1.5, g), str)       # quality
        self.assertIsInstance(c.convert(119.5, 66000, 0, 0, 255, None, g), str)      # no z
        self.assertIsInstance(c.convert(130.0, 66000, 0, 0, 255, -1.5, g), str)      # no gyro
        self.assertIsInstance(c.convert(119.5, 66000, 0.5, 0, 255, -1.5, g), str)    # too fast
        fresh = FlowToVelocity(0.1, 0.067)                                           # never landed
        self.assertIsInstance(fresh.convert(119.5, 66000, 0, 0, 255, -1.5, g), str)

    def test_height_is_clamped(self):
        c = self.conv()
        self.assertEqual(c.height(0.0), 0.1)          # below the ground reference
        self.assertEqual(c.height(-50.0), 3.0)
        with self.assertRaises(ValueError):
            FlowToVelocity(0.0, 0.067)

    def test_inbox_sends_ev_only_when_converted(self):
        class FakeLink:
            landed_state, armed = 1, False             # on the ground, disarmed
            local = (0.0, 0.0, -0.5, 0, 0, 0)

            def __init__(self):
                self.gyro = None
                self.flow, self.ev = [], []

            def fresh(self, *_):
                return True

            def send_optical_flow(self, *a):
                self.flow.append(a)

            def send_vision_velocity_body(self, *a):
                self.ev.append(a)

        inbox = FlowInbox(0, ev=FlowToVelocity(0.1, 0.0))
        port = inbox.sock.getsockname()[1]
        link = FakeLink()
        now = time.monotonic()
        link.gyro = GyroHistory()
        for i in range(200):                            # gyro covering the last 4 s, zero rates
            link.gyro.add(now - 4 + i / 50, i * 20, 0.0, 0.0)
        out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for d in ({**Relay.GOOD, 't': now - 0.05, 'y': 0.01},
                  {**Relay.GOOD, 't': now - 0.04, 'q': 10}):        # too blurred for EV
            out.sendto(json.dumps(d).encode(), ('127.0.0.1', port))
        time.sleep(0.05)
        rejected = inbox.forward(link, time.monotonic())
        self.assertEqual((len(link.flow), len(link.ev)), (2, 1))
        self.assertEqual((inbox.ev_sent, inbox.ev_skipped), (1, 1))
        self.assertTrue(rejected[0].startswith('ev: quality'))
        v_fwd, v_right, sd, quality = link.ev[0]
        self.assertAlmostEqual(v_fwd, 0.01 / 0.066 * 0.1, places=6)    # h = cam_height on the floor
        self.assertEqual(quality, 200 * 100 // 255)


class Encoding(unittest.TestCase):
    def test_link_sends_optical_flow_rad(self):
        from pymavlink import mavutil
        from pd_safety.link import Link
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(('127.0.0.1', 0))
        rx.settimeout(2.0)
        link = Link(f'udpout:127.0.0.1:{rx.getsockname()[1]}')
        link.send_optical_flow(66000, 0.01, -0.02, 200)
        data = rx.recv(512)
        parser = mavutil.mavlink.MAVLink(None)
        msg = parser.parse_buffer(data)[0]
        self.assertEqual(msg.get_type(), 'OPTICAL_FLOW_RAD')
        self.assertEqual((msg.integration_time_us, msg.quality), (66000, 200))
        self.assertAlmostEqual(msg.integrated_x, 0.01, places=6)
        self.assertAlmostEqual(msg.integrated_y, -0.02, places=6)
        self.assertTrue(math.isnan(msg.integrated_xgyro))      # PX4 then uses its own gyro
        self.assertEqual(msg.distance, -1.0)                    # unknown -> no distance_sensor


class EncodingEv(unittest.TestCase):
    def test_link_sends_body_velocity_odometry(self):
        from pymavlink import mavutil
        from pd_safety.link import Link
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(('127.0.0.1', 0))
        rx.settimeout(2.0)
        link = Link(f'udpout:127.0.0.1:{rx.getsockname()[1]}')
        link.send_vision_velocity_body(0.4, -0.2, 0.1, 78)
        msg = mavutil.mavlink.MAVLink(None).parse_buffer(rx.recv(512))[0]
        m = mavutil.mavlink
        self.assertEqual(msg.get_type(), 'ODOMETRY')
        self.assertEqual((msg.child_frame_id, msg.estimator_type, msg.quality),
                         (m.MAV_FRAME_BODY_FRD, m.MAV_ESTIMATOR_TYPE_VISION, 78))
        self.assertTrue(math.isnan(msg.x) and math.isnan(msg.q[0]))   # PX4 skips pose
        self.assertAlmostEqual(msg.vx, 0.4, places=6)
        self.assertAlmostEqual(msg.vy, -0.2, places=6)
        self.assertEqual(msg.vz, 0.0)                                  # must be finite
        cov = msg.velocity_covariance
        self.assertAlmostEqual(cov[0], 0.01, places=6)
        self.assertAlmostEqual(cov[6], 0.01, places=6)
        self.assertEqual(cov[11], 25.0)


class Configs(unittest.TestCase):
    def test_flow_port_default_and_stage_switches(self):
        self.assertEqual(UDP_DEFAULTS['flow_port'], 14663)
        ports = {UDP_DEFAULTS['request_port'], *UDP_DEFAULTS['status_ports']}
        self.assertNotIn(UDP_DEFAULTS['flow_port'], ports)
        indoor = load_stage(GEN / 'flight_indoor' / 'configs' / 'stage.toml').raw['flow']
        outdoor = load_stage(GEN / 'flight_outdoor' / 'configs' / 'stage.toml').raw['flow']
        self.assertTrue(indoor['enabled'] and indoor['forward'])
        # outdoor params fuse flow (EKF2_OF_CTRL 1): forwarding there stays off until verified
        self.assertFalse(outdoor['enabled'] or outdoor['forward'])




class Announce(unittest.TestCase):
    """Supervisor -> QGC status lines (STATUSTEXT over the telemetry radio)."""

    def test_lines_and_rate_limit(self):
        from pd_safety.supervisor import Announcer, NOTICE, WARNING
        a = Announcer(min_interval=1.0)
        self.assertEqual(a.update(0.0, 'STANDBY', 'Ready'), (NOTICE, 'Supervisor READY: OFFBOARD allowed'))
        self.assertIsNone(a.update(0.05, 'STANDBY', 'Ready'))                 # unchanged: silent
        self.assertIsNone(a.update(0.5, 'ACTIVE', 'Forwarding'))              # too soon: held back
        self.assertEqual(a.update(1.0, 'ACTIVE', 'Forwarding'), (NOTICE, 'Supervisor ACTIVE: tracking'))
        self.assertIsNone(a.update(5.0, 'ACTIVE', 'PilotEngaged'))            # same line
        sev, text = a.update(6.0, 'LATCHED', 'EngagedBeforeReady')
        self.assertEqual((sev, text), (WARNING, 'Supervisor LATCHED: EngagedBeforeReady'))
        # flapping faster than the limit: only the latest state goes out
        self.assertIsNone(a.update(6.2, 'STANDBY', 'NotReady(BatteryLow)'))
        self.assertIsNone(a.update(6.4, 'STANDBY', 'Ready'))
        self.assertEqual(a.update(7.0, 'STANDBY', 'Ready')[1], 'Supervisor READY: OFFBOARD allowed')
        for phase, reason in (('STANDBY', 'NotReady(AltitudeOutOfBand)'), ('BRAKING', 'Fault(OutsideFence)'),
                              ('LATCHED', 'NoConsent(AltitudeOutOfBand)'), ('DISARMED', 'DisarmedNow')):
            sev, text = Announcer.line(phase, reason)
            self.assertLessEqual(len(text), 50)
            self.assertTrue(text.startswith('Supervisor '))

    def test_statustext_encoding(self):
        from pymavlink.dialects.v20 import common as m
        from pd_safety.link import Link
        sent = []

        class Mav:
            def statustext_send(self, severity, text):
                sent.append((severity, text))
        link = Link.__new__(Link)
        link.mav = Mav()
        link.send_statustext('Supervisor READY: OFFBOARD allowed', m.MAV_SEVERITY_NOTICE)
        link.send_statustext('x' * 80 + '\u00e9', 4)
        self.assertEqual(sent[0], (5, b'Supervisor READY: OFFBOARD allowed'))
        self.assertEqual((sent[1][0], len(sent[1][1])), (4, 50))




class Overlay(unittest.TestCase):
    """The arrow on the video is the supervisor's command, turned into the picture's frame."""

    def test_command_arrow_direction(self):
        from pd_tracker.app import draw, flown_command, Shared
        st = lambda phase, cmd, shadow, yaw: {'phase': phase, 'reason': '', 'command': cmd,
                                              'shadow': shadow,
                                              'vehicle': {'yaw': yaw, 'mode': 'OFFBOARD',
                                                          'alt': 4.0, 'battery_pct': 80}}
        north = {'vn': 1.0, 've': 0.0, 'vd': -0.2, 'yaw': 0.0}
        f, r, up, flown = flown_command(st('ACTIVE', north, None, 0.0))
        self.assertEqual((round(f, 6), round(r, 6), up, flown), (1.0, 0.0, 0.2, True))
        f, r, _, _ = flown_command(st('ACTIVE', north, None, math.pi / 2))    # nose east
        self.assertEqual((round(f, 6), round(r, 6)), (0.0, -1.0))             # north is to the left
        self.assertEqual(flown_command(st('STANDBY', None, north, 0.0))[3], False)
        self.assertIsNone(flown_command(st('LATCHED', None, None, 0.0)))
        self.assertIsNone(flown_command(None))
        frame = np.zeros((640, 480, 3), np.uint8)
        img = draw(frame, 'DOWN', Shared(), st('ACTIVE', north, None, 0.0))
        green = (img[:, :, 1] == 255) & (img[:, :, 0] == 0) & (img[:, :, 2] == 0)
        ys, xs = np.nonzero(green[:600])                  # the arrow, without the label at the bottom
        self.assertLess(ys.min(), 180)                    # points up the picture = forward
        self.assertLess(abs(xs.mean() - 240), 12)
        # not armed: no supervisor command, the tracker's request is drawn instead (orange)
        img = draw(frame, 'DOWN', Shared(), st('DISARMED', None, None, 0.0), req=(0.0, 1.0))
        orange = (img[:, :, 0] == 0) & (img[:, :, 1] == 128) & (img[:, :, 2] == 255)
        ys, xs = np.nonzero(orange[:600])
        self.assertGreater(xs.max(), 240 + 120)           # points right
        self.assertLess(abs(ys.mean() - 320), 12)


class Recording(unittest.TestCase):
    """pd_tracker.record: flight video that survives a power cut."""

    def test_pipeline(self):
        from pd_tracker.record import pipeline
        args = pipeline(480, 640, 3000, 15)
        text = ' '.join(args)
        self.assertIn('width=480 height=640 framerate=15/1', text)
        self.assertIn('mpegtsmux', args)                 # no trailer: a cut-off file still plays
        self.assertIn('key-int-max=15', args)            # a key frame every second
        self.assertEqual(args[-3:], ['fdsink', 'fd=1', 'sync=false'])
        self.assertNotIn('filesink', text)               # the tracker writes (and fsyncs) the file

    def test_writes_while_active_and_file_is_on_disk_before_close(self):
        """With `cat` as the encoder the file must hold exactly the frames, be readable while
        recording is still running (nothing waits for a close), and start anew per episode."""
        import tempfile
        import numpy as np
        from pd_tracker.record import Recorder

        def wait(cond, timeout=5.0):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                if cond():
                    return True
                time.sleep(0.02)
            return False
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(Path(tmp) / 'video', fps=50, command=lambda w, h, kbps, fps: ['cat'])
            rec.SYNC_S = 0.05
            frame = np.full((4, 6, 3), 7, np.uint8)
            try:
                rec.update(frame, False)                              # not autonomous: no file
                time.sleep(0.2)
                self.assertEqual(rec.describe()['recording'], False)
                self.assertFalse((Path(tmp) / 'video').exists())
                rec.update(frame, True)
                self.assertTrue(wait(lambda: rec.bytes >= 5 * frame.size))
                first = Path(rec.describe()['file'])
                self.assertRegex(first.name, r'^offboard-\d{8}-\d{6}\.ts$')
                data = first.read_bytes()                             # still recording
                self.assertGreaterEqual(len(data), 5 * frame.size)
                self.assertEqual(set(data), {7})
                rec.update(None, True)                                # camera lost: episode ends
                self.assertTrue(wait(lambda: not rec.describe()['recording']))
                size = first.stat().st_size
                self.assertEqual(size % frame.size, 0)                # whole frames, file closed
                rec.update(frame, True)                               # next episode: another file
                self.assertTrue(wait(lambda: rec.describe()['recording']
                                     and rec.describe()['file'] != str(first)))
                self.assertEqual(first.stat().st_size, size)
                self.assertIsNone(rec.describe()['error'])
            finally:
                rec.close()
            self.assertEqual(len(list((Path(tmp) / 'video').glob('*.ts'))), 2)

    def test_missing_encoder_is_reported_not_raised(self):
        import tempfile
        import numpy as np
        from pd_tracker.record import Recorder
        with tempfile.TemporaryDirectory() as tmp:
            rec = Recorder(tmp, command=lambda *a: ['no-such-encoder-xyz'])
            try:
                rec.update(np.zeros((2, 2, 3), np.uint8), True)
                time.sleep(0.4)
                self.assertIn('not found', rec.describe()['error'])
                self.assertFalse(rec.describe()['recording'])
            finally:
                rec.close()

if __name__ == '__main__':
    unittest.main()
