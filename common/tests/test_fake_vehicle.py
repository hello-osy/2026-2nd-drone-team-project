"""End-to-end against a fake PX4 (pymavlink over localhost UDP).

Proves the key property: when the requester stops, the supervisor brakes and then sends
NOTHING, so the real PX4 would trigger its offboard-loss failsafe.
"""
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

try:
    from pymavlink import mavutil
except ImportError:
    mavutil = None

SRC = Path(__file__).resolve().parents[1] / 'src'


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    return port


class FakePX4(threading.Thread):
    """Armed, in air, OFFBOARD, hovering at 4 m. Records received velocity setpoints."""
    def __init__(self, port):
        super().__init__(daemon=True)
        self.conn = mavutil.mavlink_connection(f'udpout:127.0.0.1:{port}', source_system=1,
                                               source_component=1)
        self.setpoints, self.running = [], True
        self.mode = (6 << 16)                     # OFFBOARD

    def run(self):
        m = mavutil.mavlink
        mav, t0, last_hb = self.conn.mav, time.monotonic(), 0.0
        while self.running:
            now = time.monotonic()
            ms = int((now - t0) * 1000)
            if now - last_hb > 0.2:
                mav.heartbeat_send(m.MAV_TYPE_QUADROTOR, m.MAV_AUTOPILOT_PX4,
                                   m.MAV_MODE_FLAG_SAFETY_ARMED | m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                   self.mode, m.MAV_STATE_ACTIVE)
                mav.extended_sys_state_send(0, m.MAV_LANDED_STATE_IN_AIR)
                mav.home_position_send(0, 0, 0, 0.0, 0.0, 0.0, [1, 0, 0, 0], 0, 0, 0)
                mav.battery_status_send(0, 0, 0, 2500, [16000] + [65535] * 9, -1, -1, -1, 80)
                last_hb = now
            mav.local_position_ned_send(ms, 1.0, 2.0, -4.0, 0.0, 0.0, 0.0)
            mav.attitude_send(ms, 0, 0, 0.0, 0, 0, 0)
            while True:
                msg = self.conn.recv_match(blocking=False)
                if msg is None:
                    break
                if msg.get_type() == 'SET_POSITION_TARGET_LOCAL_NED':
                    self.setpoints.append((time.monotonic(), msg.vx, msg.vy, msg.vz))
            time.sleep(0.02)


@unittest.skipIf(mavutil is None, 'pymavlink not installed')
class FakeVehicleTest(unittest.TestCase):
    def test_link_decodes_vehicle(self):
        from pd_safety.link import Link
        port = free_port()
        link = Link(f'udpin:127.0.0.1:{port}')
        fake = FakePX4(port)
        fake.start()
        try:
            end = time.monotonic() + 3
            while time.monotonic() < end:
                link.poll()
                v = link.vehicle()
                if v.pos_ok and v.battery_pct is not None:
                    break
                time.sleep(0.02)
            self.assertTrue(v.link_ok and v.armed and v.in_air and v.pos_ok)
            self.assertEqual(v.mode, 'OFFBOARD')
            self.assertAlmostEqual(v.alt, 4.0)
            self.assertAlmostEqual(v.pos_e, 2.0)
            self.assertEqual(v.battery_pct, 80.0)
        finally:
            fake.running = False

    def test_supervisor_goes_silent_when_requester_stops(self):
        from pd_safety.client import RequestSender
        port, req_port = free_port(), free_port()
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / 'stage' / 'configs' / 'stage.toml'
            cfg.parent.mkdir(parents=True)
            cfg.write_text(f'''
[stage]
name = "fake"
[link]
connection = "udpin:127.0.0.1:{port}"
[udp]
request_port = {req_port}
status_ports = [{free_port()}, {free_port()}]
[limits]
brake_time = 1.0
''')
            fake = FakePX4(port)
            fake.start()
            env = {**os.environ, 'PYTHONPATH': str(SRC)}
            proc = subprocess.Popen([sys.executable, '-m', 'pd_safety.supervisor',
                                     '--config', str(cfg)], env=env,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            try:
                sender = RequestSender(req_port, 'test')
                end = time.monotonic() + 4
                while time.monotonic() < end:          # supervisor sees OFFBOARD -> ACTIVE
                    sender.send('body', 0.5, 0.0)
                    time.sleep(0.05)
                stop_at = time.monotonic()
                time.sleep(2.5)                        # requester silent
                sp = fake.setpoints
                moving = [s for s in sp if s[0] < stop_at and abs(s[1]) > 0.3]
                braking = [s for s in sp if stop_at + 0.4 < s[0] < stop_at + 1.0]
                after = [s for s in sp if s[0] > stop_at + 1.6]
                self.assertTrue(moving, 'supervisor never forwarded the request')
                self.assertTrue(all(abs(s[1]) <= 0.7 + 1e-6 for s in sp))
                self.assertTrue(braking and all(abs(s[1]) < 1e-6 for s in braking))
                self.assertEqual(after, [], 'supervisor must be silent after braking')
            finally:
                fake.running = False
                proc.terminate()
                out = proc.communicate(timeout=5)[0]
            self.assertIn('ACTIVE', out)
            self.assertIn('LATCHED', out)
            logs = list((Path(tmp) / 'stage' / 'logs').glob('*-supervisor.jsonl'))
            self.assertTrue(logs and 'BRAKING' in logs[0].read_text())


if __name__ == '__main__':
    unittest.main()
