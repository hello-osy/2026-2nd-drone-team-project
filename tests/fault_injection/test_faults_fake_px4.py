"""Automated fault injection: real generated supervisor against a fake PX4.

Each test breaks one thing and checks which layer catches it and what PX4 receives:
  - "brake then silence": zero-velocity setpoints for brake_time, then NOTHING
    (real PX4 then runs its offboard-loss failsafe, COM_OF_LOSS_T)
  - "silence now": no setpoint at all from the next cycle on
SITL/HITL versions of these tests: tests/SITL, tests/HITL (generated/<stage>/scripts/faults.sh).
"""
import math
import os
import signal
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fake_px4 import POSCTL, OFFBOARD, Requester, Rig, requester_process   # noqa: E402

BRAKE = 1.0          # brake_time in the rig config
WARMUP = 2.5         # supervisor reaches ACTIVE and forwards


class Faults(unittest.TestCase):
    def setUp(self):
        self.rig = Rig().start()
        self.req = None

    def tearDown(self):
        if self.req:
            self.req.running = False
        self.rig.stop()

    def active_with(self, vn=0.3, ve=0.0):
        self.req = Requester(self.rig.req_port, vn, ve)
        self.req.start()
        self.rig.engage()
        time.sleep(WARMUP - 1.5)
        sp = self.rig.fake.since(time.monotonic() - 0.5)
        self.assertTrue(sp and all(math.hypot(s[1], s[2]) > 1e-6 for s in sp),
                        'never reached ACTIVE (no motion setpoints)')

    def assert_brake_then_silence(self, t0, label):
        braking = [s for s in self.rig.fake.since(t0 + 0.35) if s[0] < t0 + BRAKE - 0.1]
        self.assertTrue(braking, f'{label}: no braking setpoints')
        self.assertTrue(all(math.hypot(s[1], s[2]) < 1e-9 and abs(s[3]) < 1e-9 for s in braking),
                        f'{label}: braking setpoints must be zero')
        self.assertEqual(self.rig.fake.since(t0 + BRAKE + 0.6), [], f'{label}: must go silent')

    # ---------------------------------------------------------------- requester faults
    def test_requester_killed(self):
        proc = requester_process(self.rig.req_port)
        try:
            self.rig.engage()
            time.sleep(WARMUP - 1.5)
            proc.send_signal(signal.SIGKILL)
            t0 = time.monotonic()
            time.sleep(BRAKE + 1.5)
            self.assert_brake_then_silence(t0, 'SIGKILL requester')
        finally:
            proc.kill()
            proc.wait()

    def test_requester_frozen(self):
        proc = requester_process(self.rig.req_port)
        try:
            self.rig.engage()
            time.sleep(WARMUP - 1.5)
            proc.send_signal(signal.SIGSTOP)
            t0 = time.monotonic()
            time.sleep(BRAKE + 1.5)
            self.assert_brake_then_silence(t0, 'SIGSTOP requester')
            proc.send_signal(signal.SIGCONT)
            time.sleep(1.0)
            self.assertEqual(self.rig.fake.since(time.monotonic() - 0.8), [],
                             'resumed requests must not unlatch')
        finally:
            proc.kill()
            proc.wait()

    def test_bogus_request_is_clamped(self):
        self.active_with(vn=50.0, ve=-30.0)
        worst = max(math.hypot(s[1], s[2]) for s in self.rig.fake.since(0))
        self.assertLessEqual(worst, 0.7 + 1e-9)

    def test_crash_packets_do_not_stop_supervisor(self):
        """Packets found by fuzzing that used to kill the supervisor process."""
        import socket
        self.active_with()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for _ in range(20):
            for bad in [b'{"seq":Infinity,"stamp":1,"source":"x","frame":"ned","vx":0,"vy":0}',
                        b'[' * 4000, b'{"seq":1e400}', b'\xff' * 100]:
                sock.sendto(bad, ('127.0.0.1', self.rig.req_port))
            time.sleep(0.05)
        time.sleep(0.5)
        self.assertIsNone(self.rig.proc.poll(), 'supervisor died')
        sp = self.rig.fake.since(time.monotonic() - 0.4)
        self.assertTrue(sp and all(math.hypot(s[1], s[2]) > 1e-6 for s in sp),
                        'flight must continue on the valid requests')

    # ---------------------------------------------------------------- pilot / PX4 faults
    def test_pilot_override_latches_immediately(self):
        self.active_with()
        self.rig.fake.mode = POSCTL
        t0 = time.monotonic()
        time.sleep(1.0)
        self.assertEqual(self.rig.fake.since(t0 + 0.4), [], 'still sending after mode change')
        self.rig.fake.mode = OFFBOARD          # switching back must not resume
        time.sleep(1.0)
        self.assertEqual(self.rig.fake.since(time.monotonic() - 0.8), [])

    def test_heartbeat_loss(self):
        self.active_with()
        self.rig.fake.heartbeat_on = False
        t0 = time.monotonic()
        time.sleep(2.5)                        # heartbeat_timeout 1.5 s
        self.assertEqual(self.rig.fake.since(t0 + 1.9), [], 'still sending without heartbeat')

    def test_position_loss(self):
        self.active_with()
        self.rig.fake.local_on = False
        t0 = time.monotonic() + 0.5            # telemetry_timeout 0.5 s
        time.sleep(BRAKE + 2.0)
        self.assert_brake_then_silence(t0, 'position loss')

    def test_outside_hard_fence(self):
        self.active_with()
        self.rig.fake.pos = [8.5, 2.0, 4.0]    # hard fence north 8 m
        t0 = time.monotonic()
        time.sleep(BRAKE + 1.5)
        self.assert_brake_then_silence(t0, 'outside fence')

    def test_low_battery(self):
        self.active_with()
        self.rig.fake.battery = 20             # min_battery_pct 30
        t0 = time.monotonic() + 0.3            # battery status is sent at 5 Hz
        time.sleep(BRAKE + 1.8)
        self.assert_brake_then_silence(t0, 'low battery')

    def test_battery_data_lost(self):
        """Battery reports stop in flight: after battery_timeout (5 s) the data is unknown and,
        with require_battery (default), the supervisor brakes instead of flying blind."""
        self.active_with()
        self.rig.fake.battery_on = False
        t0 = time.monotonic() + 5.3
        time.sleep(5.3 + BRAKE + 1.5)
        self.assert_brake_then_silence(t0, 'battery data lost')

    def test_px4_battery_warning(self):
        self.active_with()
        self.rig.fake.charge_state = 2         # MAV_BATTERY_CHARGE_STATE_LOW, percentage still 80
        t0 = time.monotonic() + 0.3
        time.sleep(BRAKE + 1.8)
        self.assert_brake_then_silence(t0, 'PX4 battery warning')

    def test_fence_braking_distance(self):
        self.rig.fake.pos = [6.9, 2.0, 4.0]    # soft fence north at 7.0 m, room 0.1 m
        self.active_with(vn=0.7)
        recent = self.rig.fake.since(time.monotonic() - 1.0)
        self.assertTrue(recent)
        for s in recent:                       # v^2 <= 2 a room  (a = 1 m/s^2)
            self.assertLessEqual(s[1] ** 2, 2 * 1.0 * 0.1 + 1e-6)

    def test_offboard_without_consent_latches(self):
        """PX4 enters OFFBOARD while the supervisor has no valid position: it never consents,
        latches, and stays silent even after position data comes back."""
        self.rig.fake.local_on = False
        self.req = Requester(self.rig.req_port, 0.3)
        self.req.start()
        time.sleep(1.0)
        self.rig.fake.mode = OFFBOARD
        time.sleep(1.0)
        self.rig.fake.local_on = True
        time.sleep(1.5)
        self.assertEqual(self.rig.fake.since(0), [], 'must never send without consent')

    def test_gps_degraded_outdoor(self):
        """[gnss] required: a good fix lets the supervisor forward; when the fix degrades
        (2D, few satellites) it brakes even though PX4 still reports a fresh local position."""
        self.rig.stop()
        self.rig = Rig('\n[gnss]\nrequired = true\nmin_satellites = 8\nmax_h_acc = 2.0\n')
        self.rig.fake.gps_on = True
        self.rig.start()
        self.active_with()
        self.rig.fake.gps = (2, 5, 800, 1200)
        t0 = time.monotonic() + 0.3            # GPS_RAW_INT is sent at 5 Hz
        time.sleep(BRAKE + 1.8)
        self.assert_brake_then_silence(t0, 'GPS degraded')

    def test_no_gps_never_consents_outdoor(self):
        self.rig.stop()
        self.rig = Rig('\n[gnss]\nrequired = true\n')
        self.rig.start()                       # fake sends no GPS_RAW_INT at all
        self.req = Requester(self.rig.req_port, 0.3)
        self.req.start()
        self.rig.engage()
        time.sleep(2.0)
        self.assertTrue(all(math.hypot(sp[1], sp[2]) < 1e-9 for sp in self.rig.fake.since(0)),
                        'motion without a GPS fix')

    # ---------------------------------------------------------------- supervisor fault
    def test_supervisor_stall_does_not_resume_on_stale_state(self):
        """Supervisor paused (SIGSTOP) long enough for >500 MAVLink messages to queue while the
        pilot takes over. On resume it must act on the NEWEST state (pilot has control) and send
        no motion, not on the oldest queued OFFBOARD heartbeat. Found in SITL supervisor_freeze."""
        self.active_with()
        os.kill(self.rig.proc.pid, signal.SIGSTOP)
        time.sleep(5.5)                        # still OFFBOARD: >500 messages (~110/s) queue up
        self.rig.fake.mode = POSCTL            # then the pilot / PX4 failsafe takes over
        time.sleep(3.0)
        t0 = time.monotonic()
        os.kill(self.rig.proc.pid, signal.SIGCONT)
        time.sleep(1.5)
        moving = [sp for sp in self.rig.fake.since(t0) if math.hypot(sp[1], sp[2]) > 1e-9]
        self.assertEqual(moving, [], 'motion setpoints after resuming on stale telemetry')

    # ---------------------------------------------------------------- supervisor fault
    def test_supervisor_killed(self):
        self.active_with()
        os.kill(self.rig.proc.pid, signal.SIGKILL)
        t0 = time.monotonic()
        time.sleep(1.0)
        self.assertEqual(self.rig.fake.since(t0 + 0.2), [],
                         'setpoints after the supervisor died (hidden resender?)')


if __name__ == '__main__':
    unittest.main()
