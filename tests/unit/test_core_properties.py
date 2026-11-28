"""Runtime cross-check of the COMPILED core (generated Python + Dafny runtime + bridge).

Dafny proves the properties for the Dafny program; this test re-checks them on the Python
that actually runs, over thousands of random cycles, to catch translation, runtime or bridge
problems. Units below are the core's (mm, mm/s, ms)."""
import random
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'generated' / 'common' / 'src'))

from pd_safety import core                     # noqa: E402
from pd_safety.config import load_stage        # noqa: E402
import SafetyCore                              # noqa: E402  (on sys.path via core)

C = SafetyCore.default__
ALLOWED = {
    'DISARMED': {'DISARMED', 'STANDBY', 'ACTIVE', 'BRAKING', 'LATCHED'},
    'STANDBY': {'DISARMED', 'STANDBY', 'ACTIVE', 'BRAKING', 'LATCHED'},
    'ACTIVE': {'DISARMED', 'ACTIVE', 'BRAKING', 'LATCHED'},
    'BRAKING': {'DISARMED', 'BRAKING', 'LATCHED'},
    'LATCHED': {'DISARMED', 'LATCHED'},           # + STANDBY only if allow_reengage
}


def random_vehicle(rng, L):
    """Mostly healthy flight near the fence edges and altitude limits, sometimes one fault."""
    def near(lo, hi):
        r = rng.random()
        if r < 0.03:
            return rng.choice([lo - rng.randint(1, 2000), hi + rng.randint(1, 2000)])  # outside
        return rng.choice([rng.randint(lo, hi), rng.randint(hi - 1500, hi), rng.randint(lo, lo + 1500)])
    v = SafetyCore.Vehicle_Vehicle(
        rng.randint(0, 200), rng.randint(0, 100), True, True, True, True,
        near(L.fenceNLo, L.fenceNHi), near(L.fenceELo, L.fenceEHi),
        rng.choice([rng.randint(L.altMin, L.altMax), L.altMin, L.altMax,
                    rng.randint(L.altMin - L.altMargin, L.altMax + L.altMargin)]),
        rng.randint(-2000, 2000), rng.randint(-2000, 2000), rng.randint(-3142, 3142),
        rng.choice([-1, 50, 90]))
    fault = rng.random()
    if fault < 0.02:
        v = v._replace(heartbeatAge=rng.choice([L.heartbeatTimeout + 1, 10 ** 9]))
    elif fault < 0.04:
        v = v._replace(posAge=L.telemetryTimeout + 1)
    elif fault < 0.06:
        v = v._replace(offboard=False)
    elif fault < 0.07:
        v = v._replace(armed=False)
    elif fault < 0.08:
        v = v._replace(batteryPct=10)
    elif fault < 0.09:
        v = v._replace(inAir=False)
    return v


def random_request(rng, now):
    if rng.random() < 0.02:
        return SafetyCore.Option_None()
    alt = SafetyCore.Option_None() if rng.random() < 0.5 else SafetyCore.Option_Some(rng.randint(-5000, 99000))
    big = rng.choice([700, 5000, 50000])
    return SafetyCore.Option_Some(SafetyCore.Request_Request(
        now - (rng.randint(0, 120) if rng.random() < 0.97 else rng.choice([400, -100])),
        rng.randint(-big, big), rng.randint(-big, big), alt))


def fence_ok(pos, vel, lo, hi, m, a):
    if vel > 0 and vel * vel > 2 * a * (hi - m - pos):
        return False
    if vel < 0 and vel * vel > 2 * a * (pos - (lo + m)):
        return False
    return True


class CompiledCoreProperties(unittest.TestCase):
    def check_run(self, stage_file, seed, cycles=20000):
        stage = load_stage(stage_file)
        L = core.to_limits(stage.limits)
        rng = random.Random(seed)
        s, now = C.Init(), 1_000_000
        sent = {'ACTIVE': 0, 'BRAKING': 0, 'STANDBY': 0}
        for _ in range(cycles):
            now += rng.choice([50, 50, 50, 10, 300, 2000])
            v = random_vehicle(rng, L)
            before = core.phase_name(s.phase)
            s, o = C.Step(s, now, v, random_request(rng, now), L)
            after = core.phase_name(s.phase)
            allowed = ALLOWED[before] | ({'STANDBY'} if before == 'LATCHED' and L.allowReengage else set())
            self.assertIn(after, allowed, f'{before} -> {after}')
            self.assertEqual(core.phase_name(o.phase), after)
            if not o.cmd.is_Some:
                continue
            c = o.cmd.value
            sent[after] = sent.get(after, 0) + 1
            self.assertLessEqual(c.vn ** 2 + c.ve ** 2, L.maxXySpeed ** 2)
            self.assertLessEqual(abs(c.vd), L.maxZSpeed)
            self.assertTrue(fence_ok(v.posN, c.vn, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel))
            self.assertTrue(fence_ok(v.posE, c.ve, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel))
            if v.alt >= L.altMax:
                self.assertGreaterEqual(c.vd, 0)
            if v.alt <= L.altMin:
                self.assertLessEqual(c.vd, 0)
            self.assertTrue(C.LinkFresh(v, L))
            self.assertNotIn(after, ('LATCHED', 'DISARMED'))
            if after in ('BRAKING', 'STANDBY'):
                self.assertEqual((c.vn, c.ve, c.vd), (0, 0, 0))
        # the run must really exercise forwarding and braking, not sit latched
        self.assertGreater(sent["ACTIVE"], cycles // 25, sent)
        self.assertGreater(sent['BRAKING'], 20, sent)

    def test_every_stage_config(self):
        files = sorted((REPO / 'generated').glob('*/configs/stage*.toml'))
        self.assertGreaterEqual(len(files), 5)
        for i, f in enumerate(files):
            with self.subTest(stage=str(f.relative_to(REPO))):
                self.check_run(f, seed=i)

    def test_latch_is_sticky_without_reengage(self):
        stage = load_stage(REPO / 'generated' / 'flight_indoor' / 'configs' / 'stage.toml')
        L = core.to_limits(stage.limits)
        self.assertFalse(L.allowReengage)
        rng = random.Random(7)
        s = SafetyCore.State_State(SafetyCore.Phase_Latched(), SafetyCore.Reason_ModeChanged(),
                                   0, 0, 0, 0, False, 0, 0)
        now = 10_000
        for _ in range(2000):
            now += 50
            v = random_vehicle(rng, L)
            v = v._replace(armed=True)
            s, o = C.Step(s, now, v, random_request(rng, now), L)
            self.assertEqual(core.phase_name(s.phase), 'LATCHED')
            self.assertFalse(o.cmd.is_Some)


if __name__ == '__main__':
    unittest.main()
