import math
import unittest

from pd_safety.config import Limits
from pd_safety.messages import Request, Vehicle
from pd_safety.supervisor_core import Phase, Supervisor

L = Limits(max_xy_speed=0.7, max_xy_accel=1.0, fence_north=(-8, 8), fence_east=(-12, 12),
           fence_margin=1.0, request_timeout=0.3, brake_time=1.5, min_battery_pct=30)


def flying(**kw):
    base = dict(link_ok=True, armed=True, in_air=True, mode='POSCTL', pos_ok=True, alt=4.0,
                battery_pct=90.0)
    base.update(kw)
    return Vehicle(**base)


def req(t, vx=0.0, vy=0.0, frame='body', alt=None, seq=[0]):
    seq[0] += 1
    return Request(seq[0], t, 'test', frame, vx, vy, alt)


def engage(sup, t=0.0, **kw):
    sup.step(t, flying(**kw), req(t))
    return sup.step(t + 0.05, flying(mode='OFFBOARD', **kw), req(t + 0.05))


class SupervisorTest(unittest.TestCase):
    def test_disarmed_is_silent(self):
        out = Supervisor(L).step(0, Vehicle(link_ok=True), None)
        self.assertEqual(out.phase, Phase.DISARMED)
        self.assertIsNone(out.command)

    def test_on_ground_does_not_consent_to_offboard(self):
        out = Supervisor(L).step(0, flying(in_air=False), req(0))
        self.assertEqual(out.phase, Phase.STANDBY)
        self.assertIsNone(out.command)

    def test_standby_streams_hold_and_shadow(self):
        out = Supervisor(L).step(0, flying(), req(0, 0.5))
        self.assertEqual(out.phase, Phase.STANDBY)
        self.assertEqual((out.command.vn, out.command.ve), (0.0, 0.0))
        self.assertIsNotNone(out.shadow)

    def test_active_clamps_speed_and_ramps(self):
        sup = Supervisor(L)
        self.assertEqual(engage(sup).phase, Phase.ACTIVE)
        speeds = []
        t = 0.05
        for _ in range(40):
            t += 0.05
            out = sup.step(t, flying(mode='OFFBOARD'), req(t, 50.0, 0.0))
            speeds.append(out.command.xy_speed)
        self.assertLessEqual(max(speeds), 0.7 + 1e-9)
        self.assertLess(speeds[0], 0.06)                       # accel limit 1 m/s^2
        self.assertAlmostEqual(speeds[-1], 0.7, places=6)

    def test_stale_request_brakes_then_latches(self):
        sup = Supervisor(L)
        engage(sup)
        out = sup.step(0.5, flying(mode='OFFBOARD'), None)
        self.assertEqual(out.phase, Phase.BRAKING)
        self.assertEqual(out.command.xy_speed, 0.0)
        out = sup.step(1.9, flying(mode='OFFBOARD'), None)
        self.assertEqual(out.phase, Phase.BRAKING)
        out = sup.step(2.1, flying(mode='OFFBOARD'), None)
        self.assertEqual(out.phase, Phase.LATCHED)
        self.assertIsNone(out.command)

    def test_requests_resuming_do_not_unlatch(self):
        sup = Supervisor(L)
        engage(sup)
        sup.step(0.5, flying(mode='OFFBOARD'), None)
        sup.step(2.5, flying(mode='OFFBOARD'), None)
        out = sup.step(2.6, flying(mode='OFFBOARD'), req(2.6, 0.3))
        self.assertEqual(out.phase, Phase.LATCHED)
        self.assertIsNone(out.command)

    def test_pilot_mode_change_latches_until_disarm(self):
        sup = Supervisor(L)
        engage(sup)
        out = sup.step(0.2, flying(mode='POSCTL'), req(0.2, 0.3))
        self.assertEqual(out.phase, Phase.LATCHED)
        self.assertIsNone(out.command)
        out = sup.step(10, flying(mode='OFFBOARD'), req(10, 0.3))
        self.assertIsNone(out.command)                         # never fights the pilot
        sup.step(11, Vehicle(link_ok=True, armed=False), None)
        out = sup.step(12, flying(), req(12))
        self.assertEqual(out.phase, Phase.STANDBY)

    def test_reengage_when_allowed(self):
        sup = Supervisor(Limits(allow_reengage=True, reengage_delay=3.0))
        engage(sup)
        sup.step(0.2, flying(mode='AUTO.LOITER'), req(0.2))
        self.assertIsNone(sup.step(1.0, flying(mode='AUTO.LOITER'), req(1.0)).command)
        out = sup.step(3.5, flying(mode='AUTO.LOITER'), req(3.5))
        self.assertEqual(out.phase, Phase.STANDBY)
        self.assertIsNotNone(out.command)

    def test_fence_stops_outward_motion(self):
        sup = Supervisor(L)
        engage(sup, pos_n=6.9)
        out = None
        for i in range(30):
            t = 0.1 + i * 0.05
            out = sup.step(t, flying(mode='OFFBOARD', pos_n=6.9), req(t, 0.7, 0.0, 'ned'))
        self.assertLessEqual(out.command.vn, math.sqrt(2 * 1.0 * 0.1) + 1e-9)
        for i in range(30):
            t = 2 + i * 0.05
            out = sup.step(t, flying(mode='OFFBOARD', pos_n=7.0), req(t, 0.7, 0.0, 'ned'))
        self.assertEqual(out.command.vn, 0.0)
        for i in range(30):                                    # inward is allowed
            t = 4 + i * 0.05
            out = sup.step(t, flying(mode='OFFBOARD', pos_n=7.0), req(t, -0.7, 0.0, 'ned'))
        self.assertLess(out.command.vn, -0.5)

    def test_outside_hard_fence_brakes(self):
        sup = Supervisor(L)
        engage(sup)
        out = sup.step(0.2, flying(mode='OFFBOARD', pos_e=12.2), req(0.2))
        self.assertEqual(out.phase, Phase.BRAKING)

    def test_low_battery_brakes(self):
        sup = Supervisor(L)
        engage(sup)
        out = sup.step(0.2, flying(mode='OFFBOARD', battery_pct=25.0), req(0.2))
        self.assertEqual(out.phase, Phase.BRAKING)

    def test_heartbeat_loss_latches(self):
        sup = Supervisor(L)
        engage(sup)
        out = sup.step(0.2, flying(mode='OFFBOARD', link_ok=False), req(0.2))
        self.assertEqual(out.phase, Phase.LATCHED)

    def test_altitude_request_clamped(self):
        sup = Supervisor(L)
        engage(sup)
        out = sup.step(0.1, flying(mode='OFFBOARD', alt=4.0), req(0.1, alt=99.0))
        self.assertAlmostEqual(out.command.vd, -L.max_z_speed)  # climb, but only to alt_max
        out = sup.step(0.15, flying(mode='OFFBOARD', alt=6.0), req(0.15, alt=99.0))
        self.assertAlmostEqual(out.command.vd, 0.0)

    def test_body_frame_uses_yaw(self):
        sup = Supervisor(L)
        engage(sup, yaw=math.pi / 2)
        out = None
        for i in range(40):
            t = 0.1 + i * 0.05
            out = sup.step(t, flying(mode='OFFBOARD', yaw=math.pi / 2), req(t, 0.5, 0.0))
        self.assertAlmostEqual(out.command.vn, 0.0, places=6)
        self.assertAlmostEqual(out.command.ve, 0.5, places=6)

    def test_offboard_without_consent_latches(self):
        sup = Supervisor(L)
        sup.step(0, flying(in_air=False), None)
        out = sup.step(0.1, flying(mode='OFFBOARD', pos_ok=False), req(0.1))
        self.assertEqual(out.phase, Phase.LATCHED)
        self.assertIsNone(out.command)


if __name__ == '__main__':
    unittest.main()
