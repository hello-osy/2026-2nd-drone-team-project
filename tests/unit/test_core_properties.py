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
import GnssGate                                # noqa: E402  (on sys.path via core)
import SafetyCore                              # noqa: E402

C = SafetyCore.default__
G = GnssGate.default__
ALLOWED = {
    'DISARMED': {'DISARMED', 'STANDBY', 'LATCHED'},     # ACTIVE only from STANDBY (ready)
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
        rng.choice([90] * 60 + [L.minBatteryPct, L.minBatteryPct - 1]), rng.randint(0, 1000), False)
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
    elif fault < 0.093:
        v = v._replace(batteryPct=-1)                                   # unknown
    elif fault < 0.096:
        v = v._replace(batteryAge=rng.choice([L.batteryTimeout + 1, 10 ** 9]))   # stale
    elif fault < 0.098:
        v = v._replace(batteryWarn=True)                                # PX4 battery warning
    return v


def random_gnss(rng, GL):
    """Mostly a good fix, sometimes one degraded field."""
    g = GnssGate.Gnss_Gnss(rng.choice([3, 4, 6]), rng.randint(GL.minSv, 20), rng.randint(0, GL.maxHAcc),
                           rng.randint(0, GL.maxVAcc), rng.randint(0, GL.maxAge))
    f = rng.random()
    if f < 0.003:
        g = g._replace(fixType=rng.choice([0, 1, 2, 7]))
    elif f < 0.006:
        g = g._replace(numSv=GL.minSv - 1)
    elif f < 0.009:
        g = g._replace(hAcc=rng.choice([GL.maxHAcc + 1, 10 ** 9]))
    elif f < 0.012:
        g = g._replace(vAcc=GL.maxVAcc + 1)
    elif f < 0.015:
        g = g._replace(age=GL.maxAge + 1)
    return g


# ---- independent re-statements (do not call the core's own predicates)
def battery_ok(v, L):
    known = v.batteryPct >= 0 and 0 <= v.batteryAge <= L.batteryTimeout
    return not v.batteryWarn and (v.batteryPct >= L.minBatteryPct if known else not L.requireBattery)


def active_healthy(v, L):
    return (v.offboard and v.inAir and battery_ok(v, L)
            and 0 <= v.heartbeatAge <= L.heartbeatTimeout and 0 <= v.posAge <= L.telemetryTimeout
            and v.homeKnown
            and L.fenceNLo <= v.posN <= L.fenceNHi and L.fenceELo <= v.posE <= L.fenceEHi
            and L.altMin - L.altMargin <= v.alt <= L.altMax + L.altMargin)


def gnss_ok(g, GL):
    return (GL.minFixType <= g.fixType <= 6 and g.numSv >= GL.minSv and 0 <= g.hAcc <= GL.maxHAcc
            and 0 <= g.vAcc <= GL.maxVAcc and 0 <= g.age <= GL.maxAge)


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
        GL = core.to_gnss_limits(stage.gnss)
        rng = random.Random(seed)
        s, now = C.Init(), 1_000_000
        sent = {'ACTIVE': 0, 'BRAKING': 0, 'STANDBY': 0}
        active_cycles = 0
        for _ in range(cycles):
            now += rng.choice([50, 50, 50, 10, 300, 2000])
            v = random_vehicle(rng, L)
            g = random_gnss(rng, GL)
            before = core.phase_name(s.phase)
            if before == 'DISARMED':          # the pilot takes off by hand before handing over
                v = v._replace(offboard=False)
            was_ready = before == 'STANDBY' and s.reason.is_Ready
            s, o = G.StepG(s, now, v, g, random_request(rng, now), L, GL)
            after = core.phase_name(s.phase)
            if after in ('ACTIVE', 'BRAKING') and before not in ('ACTIVE', 'BRAKING'):
                self.assertTrue(was_ready, f'{before} -> {after} without STANDBY/Ready')
            if after == 'ACTIVE':                                     # Active => healthy
                active_cycles += 1
                self.assertTrue(active_healthy(v, L), v)
                if GL.required:
                    self.assertTrue(gnss_ok(g, GL), g)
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
        # the run must really exercise forwarding and braking, not sit latched (stages without
        # re-engage stay latched until the next random disarm, hence the modest bound)
        self.assertGreater(sent["ACTIVE"], cycles // 40, sent)
        self.assertGreater(sent['BRAKING'], 20, sent)
        self.assertGreater(active_cycles, cycles // 40)

    def test_gnss_not_required_is_plain_step(self):
        stage = load_stage(REPO / 'generated' / 'flight_indoor' / 'configs' / 'stage.toml')
        L, GL = core.to_limits(stage.limits), core.to_gnss_limits(stage.gnss)
        self.assertFalse(GL.required)
        rng = random.Random(3)
        s1 = s2 = C.Init()
        now = 1000
        for _ in range(3000):
            now += 50
            v, req = random_vehicle(rng, L), random_request(rng, now)
            s1, o1 = G.StepG(s1, now, v, G.NoFix(), req, L, GL)
            s2, o2 = C.Step(s2, now, v, req, L)
            self.assertEqual((s1, o1), (s2, o2))

    def test_bad_fix_never_active(self):
        stage = load_stage(REPO / 'generated' / 'flight_outdoor' / 'configs' / 'stage.toml')
        L, GL = core.to_limits(stage.limits), core.to_gnss_limits(stage.gnss)
        self.assertTrue(GL.required)
        rng = random.Random(4)
        s, now = C.Init(), 1000
        for _ in range(3000):
            now += 50
            s, o = G.StepG(s, now, random_vehicle(rng, L), G.NoFix(), random_request(rng, now), L, GL)
            self.assertNotEqual(core.phase_name(o.phase), 'ACTIVE')

    def test_every_stage_config(self):
        files = sorted((REPO / 'generated').glob('*/configs/stage*.toml'))
        self.assertGreaterEqual(len(files), 5)
        for i, f in enumerate(files):
            with self.subTest(stage=str(f.relative_to(REPO))):
                self.check_run(f, seed=i)

    def test_core_is_not_a_no_op(self):
        """The compiled core really forwards, brakes for a bounded time and limits exactly
        (OutEngage / OutForward / ComputeCmdExact / OutBrake / RunBrakingBounded)."""
        stage = load_stage(REPO / 'generated/flight_indoor/configs/stage.toml')
        L = core.to_limits(stage.limits)
        C = SafetyCore.default__

        def veh(offboard, n=0):
            return SafetyCore.Vehicle_Vehicle(100, 20, True, True, True, offboard, n, 0, L.altTarget,
                                              0, 0, 1571, 80, 100, False)

        def req(stamp, vn, ve):
            return SafetyCore.Option_Some(SafetyCore.Request_Request(stamp, vn, ve, SafetyCore.Option_None()))

        s, o = C.Step(C.Init(), 1000, veh(False), SafetyCore.Option_None(), L)
        self.assertEqual(core.phase_name(o.phase), 'STANDBY')
        self.assertEqual(core.command_si(o.cmd), {'vn': 0, 've': 0, 'vd': 0, 'yaw': 1.571})
        s, o = C.Step(s, 1050, veh(True), req(1040, 0, 0), L)
        self.assertEqual(core.phase_name(o.phase), 'ACTIVE')
        self.assertEqual(core.command_si(o.cmd), {'vn': 0, 've': 0, 'vd': 0, 'yaw': 1.571})
        s, o = C.Step(s, 1100, veh(True), req(1090, 20, -10), L)
        self.assertEqual((o.cmd.value.vn, o.cmd.value.ve, o.cmd.value.vd), (20, -10, 0))   # unchanged
        # ramp up to the speed limit: one accel step per cycle, then exactly the request
        t, seen = 1100, []
        for _ in range(40):
            t += 50
            s, o = C.Step(s, t, veh(True), req(t - 10, L.maxXySpeed, 0), L)
            seen.append(o.cmd.value.vn)
        dv = L.maxXyAccel * 50 // 1000
        self.assertTrue(all(b - a <= dv for a, b in zip([20] + seen, seen)))
        self.assertEqual(seen[-1], L.maxXySpeed)
        # at the soft fence the outward part is cut to exactly zero, inward stays free
        soft = L.fenceNHi - L.fenceMargin
        _, o = C.Step(s, t + 50, veh(True, soft), req(t + 40, L.maxXySpeed, 0), L)
        self.assertEqual(o.cmd.value.vn, 0)
        fence = (L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel)
        self.assertEqual(C.FenceAxis(soft + 100, 300, *fence), 0)
        self.assertEqual(C.FenceAxis(soft + 100, -300, *fence), -300)
        # stale request: zero velocity for less than brake_time, then silent for good
        t0 = t + 1000
        s, o = C.Step(s, t0, veh(True), req(t, 100, 0), L)
        self.assertEqual(core.phase_name(o.phase), 'BRAKING')
        cycles = 0
        while core.phase_name(o.phase) == 'BRAKING':
            self.assertEqual((o.cmd.value.vn, o.cmd.value.ve, o.cmd.value.vd), (0, 0, 0))
            cycles += 1
            s, o = C.Step(s, t0 + 50 * cycles, veh(True), req(t0 + 50 * cycles - 10, 100, 0), L)
            self.assertLessEqual(50 * cycles, L.brakeTime)
        self.assertEqual(core.phase_name(o.phase), 'LATCHED')
        self.assertFalse(o.cmd.is_Some)
        # a clock that jumps backwards while braking ends the brake instead of extending it
        s2, _ = C.Step(C.Init(), 950, veh(False), SafetyCore.Option_None(), L)
        s2, o2 = C.Step(s2, 1000, veh(True), SafetyCore.Option_None(), L)
        self.assertEqual(core.phase_name(o2.phase), 'BRAKING')
        s2, o2 = C.Step(s2, 1000 - L.brakeTime - 1, veh(True), SafetyCore.Option_None(), L)
        self.assertEqual(core.phase_name(o2.phase), 'LATCHED')

    def test_no_engage_without_standby(self):
        """OFFBOARD already on when the supervisor starts (or right after arming): never ACTIVE."""
        stage = load_stage(REPO / 'generated/flight_indoor/configs/stage.toml')
        L = core.to_limits(stage.limits)
        C = SafetyCore.default__
        v = SafetyCore.Vehicle_Vehicle(100, 20, True, True, True, True, 0, 0, L.altTarget,
                                       0, 0, 0, 80, 100, False)
        s, t = C.Init(), 1000
        for _ in range(100):
            r = SafetyCore.Option_Some(SafetyCore.Request_Request(t - 10, 100, 0, SafetyCore.Option_None()))
            s, o = C.Step(s, t, v, r, L)
            self.assertEqual(core.phase_name(o.phase), 'LATCHED')
            self.assertFalse(o.cmd.is_Some)
            t += 50
        self.assertTrue(s.reason.is_EngagedBeforeReady)

    def test_shadow_has_no_history(self):
        """The shadow command depends on the picture only, not on what flew before."""
        stage = load_stage(REPO / 'generated/flight_indoor/configs/stage.toml')
        L = core.to_limits(stage.limits)
        C = SafetyCore.default__
        v = SafetyCore.Vehicle_Vehicle(100, 20, True, True, True, False, 0, 0, L.altTarget,
                                       0, 0, 0, 80, 100, False)
        r = SafetyCore.Option_Some(SafetyCore.Request_Request(990, 200, -100, SafetyCore.Option_None()))
        fresh = C.Init()
        used = SafetyCore.State_State(fresh.phase, fresh.reason, 0, -250, 250, 900, True, 0, 0)
        a = C.Step(fresh, 1000, v, r, L)[1].shadow
        b = C.Step(used, 1000, v, r, L)[1].shadow
        self.assertTrue(a.is_Some)
        self.assertEqual(a, b)
        self.assertEqual((a.value.vn, a.value.ve), (200, -100))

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
