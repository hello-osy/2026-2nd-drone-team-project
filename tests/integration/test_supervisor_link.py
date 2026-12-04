"""Link decoding and the end-to-end path: requester -> generated supervisor -> fake PX4."""
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fake_px4 import GEN_SRC, FakePX4, Requester, Rig, free_port   # noqa: E402

sys.path.insert(0, str(GEN_SRC))


class LinkDecoding(unittest.TestCase):
    def test_link_reports_raw_telemetry(self):
        from pd_safety.link import Link
        port = free_port()
        link, fake = Link(f'udpin:127.0.0.1:{port}'), FakePX4(port)
        fake.start()
        try:
            end, v = time.monotonic() + 3, None
            while time.monotonic() < end:
                link.poll()
                v = link.vehicle()
                if v.pos_ok and v.battery_pct is not None:
                    break
                time.sleep(0.02)
            self.assertTrue(v.link_ok and v.armed and v.in_air and v.home_known)
            self.assertEqual(v.mode, 'POSCTL')
            self.assertAlmostEqual(v.alt, 4.0)
            self.assertAlmostEqual(v.pos_e, 2.0)
            self.assertLess(v.heartbeat_age, 0.5)
            self.assertEqual(v.battery_pct, 80.0)
        finally:
            fake.running = False


class EndToEnd(unittest.TestCase):
    def test_forward_then_brake_then_silence(self):
        rig = Rig().start()
        req = Requester(rig.req_port, vn=0.5)
        req.start()
        try:
            rig.engage()
            time.sleep(1.5)
            moving = rig.fake.since(0)
            self.assertTrue(any(abs(s[1] - 0.5) < 1e-6 for s in moving), 'request not forwarded')
            req.running = False
            stop_at = time.monotonic()
            time.sleep(2.5)
            braking = [s for s in rig.fake.since(stop_at + 0.4) if s[0] < stop_at + 0.9]
            self.assertTrue(braking and all(abs(s[1]) < 1e-9 for s in braking))
            self.assertEqual(rig.fake.since(stop_at + 1.6), [], 'must be silent after braking')
        finally:
            out = rig.stop()
        self.assertIn('ACTIVE', out)
        self.assertIn('LATCHED', out)


if __name__ == '__main__':
    unittest.main()
