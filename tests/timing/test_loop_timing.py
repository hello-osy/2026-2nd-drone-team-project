"""Supervisor loop timing, measured where it matters: setpoint arrival at (fake) PX4.

Pass criteria (20 Hz loop, PX4 COM_OF_LOSS_T = 1 s):
  median gap 50 ms +-15 ms, p99 < 150 ms, max < 400 ms (well inside the 1 s failsafe window).
Run under load with tests/timing/stress.sh (stress-ng) and on the Jetson; record the numbers.
"""
import statistics
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fake_px4 import Requester, Rig   # noqa: E402

DURATION = float(__import__('os').environ.get('PD_TIMING_SECONDS', '6'))


class LoopTiming(unittest.TestCase):
    def test_setpoint_period(self):
        rig = Rig().start()
        req = Requester(rig.req_port, vn=0.2)
        req.start()
        try:
            rig.engage()
            time.sleep(1.0)
            t0 = time.monotonic()
            time.sleep(DURATION)
            stamps = [s[0] for s in rig.fake.since(t0)]
        finally:
            req.running = False
            rig.stop()
        gaps = sorted(1000 * (b - a) for a, b in zip(stamps, stamps[1:]))
        self.assertGreater(len(gaps), DURATION * 15)
        med, p99, worst = statistics.median(gaps), gaps[int(0.99 * (len(gaps) - 1))], gaps[-1]
        print(f'\n[timing] {len(gaps)} gaps: median {med:.1f} ms, p99 {p99:.1f} ms, '
              f'max {worst:.1f} ms', flush=True)
        self.assertLess(abs(med - 50), 15)
        self.assertLess(p99, 150)
        self.assertLess(worst, 400)


if __name__ == '__main__':
    unittest.main()
