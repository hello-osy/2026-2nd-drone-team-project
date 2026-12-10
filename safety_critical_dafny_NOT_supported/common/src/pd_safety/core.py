"""Bridge to the Dafny-verified core (generated/common/src/pd_core).

Trusted, not verified: this file only converts units and data shapes.
  Python side: metres, m/s, seconds, radians, floats
  Dafny core : millimetres, mm/s, milliseconds, milliradians, ints
Rules that keep the bridge simple to review:
  * non-finite or missing telemetry becomes "never received" (age = UNKNOWN_AGE_MS), so the
    core's own validity checks reject it;
  * every decision (what to send, phase changes, config validity) is made by the core.
"""
import math
import sys
from pathlib import Path

_CORE = Path(__file__).resolve().parents[1] / 'pd_core'
if str(_CORE) not in sys.path:
    sys.path.insert(0, str(_CORE))

import _dafny            # noqa: E402  (Dafny runtime, generated)
import GnssGate          # noqa: E402
import SafetyConfig      # noqa: E402
import SafetyCore        # noqa: E402

UNKNOWN_AGE_MS = 10 ** 9
_C = SafetyCore.default__
_CFG = SafetyConfig.default__
_G = GnssGate.default__


def mm(x):
    return int(round(x * 1000.0))


def finite(*xs):
    return all(isinstance(x, (int, float)) and math.isfinite(x) for x in xs)


def age_ms(age_s):
    return int(age_s * 1000) if finite(age_s) and age_s >= 0 else UNKNOWN_AGE_MS


# ---------------------------------------------------------------- limits
def to_limits(l):
    """config.Limits (floats, SI) -> Dafny Limits (ints)."""
    return SafetyConfig.Limits_Limits(
        mm(l.max_xy_speed), mm(l.max_xy_accel), mm(l.max_z_speed), int(round(l.alt_kp * 1000)),
        mm(l.alt_target), mm(l.alt_min), mm(l.alt_max), mm(l.alt_margin),
        mm(l.fence_north[0]), mm(l.fence_north[1]), mm(l.fence_east[0]), mm(l.fence_east[1]),
        mm(l.fence_margin),
        mm(l.request_timeout), mm(l.telemetry_timeout), mm(l.heartbeat_timeout), mm(l.brake_time),
        int(round(1000.0 / l.rate_hz)), int(round(l.min_battery_pct)),
        bool(l.allow_reengage), mm(l.reengage_delay),
        bool(l.require_battery), mm(l.battery_timeout), bool(l.require_sticks))


def config_problems(l):
    """Names of every violated rule (empty list = valid), decided by SafetyConfig.Problems."""
    return [type(p).__name__.split('_', 1)[1] for p in _CFG.Problems(to_limits(l))]


def nested_in_px4(l, gf_hor_m, gf_ver_m, px4_max_xy):
    if not finite(gf_hor_m, gf_ver_m, px4_max_xy):
        return False
    return bool(_CFG.NestedInPx4(to_limits(l), mm(gf_hor_m), mm(gf_ver_m), mm(px4_max_xy)))


# ---------------------------------------------------------------- vehicle / request
def to_vehicle(v):
    """messages.Vehicle -> Dafny Vehicle."""
    nums = (v.pos_n, v.pos_e, v.alt, v.vel_n, v.vel_e, v.yaw)
    pos_age = age_ms(v.pos_age) if finite(*nums) else UNKNOWN_AGE_MS
    n, e, a, vn, ve, yaw = (mm(x) if finite(x) else 0 for x in nums)
    bat = int(v.battery_pct) if finite(v.battery_pct) and v.battery_pct >= 0 else -1
    return SafetyCore.Vehicle_Vehicle(
        age_ms(v.heartbeat_age), pos_age, bool(v.home_known), bool(v.armed), bool(v.in_air),
        v.mode == 'OFFBOARD', n, e, a, vn, ve, yaw, bat, age_ms(v.battery_age),
        v.battery_warn is True, *sticks(v))


def sticks(v):
    """(stickZ, stickMove, stickAge) in 1/1000 of full deflection; unusable numbers -> stale."""
    if not finite(v.stick_z, v.stick_move):
        return 0, 0, UNKNOWN_AGE_MS
    z = max(-1000, min(1000, int(round(v.stick_z * 1000))))
    move = max(0, min(1000, int(round(abs(v.stick_move) * 1000))))
    return z, move, age_ms(v.stick_age)


# ---------------------------------------------------------------- GNSS gate
UNKNOWN_ACC_MM = 10 ** 9


def to_gnss(v):
    """messages.Vehicle GPS fields -> GnssGate.Gnss (unknown/non-finite -> invalid)."""
    def acc(x):
        return mm(x) if finite(x) and x >= 0 else UNKNOWN_ACC_MM
    fix = v.gps_fix if isinstance(v.gps_fix, int) and not isinstance(v.gps_fix, bool) else 0
    sats = v.satellites if isinstance(v.satellites, int) and not isinstance(v.satellites, bool) else 0
    return GnssGate.Gnss_Gnss(fix, sats, acc(v.gps_h_acc), acc(v.gps_v_acc), age_ms(v.gps_age))


def to_gnss_limits(g):
    """config.GnssLimits (SI) -> GnssGate.GnssLimits (ints)."""
    return GnssGate.GnssLimits_GnssLimits(bool(g.required), int(g.min_fix_type), int(g.min_satellites),
                                          mm(g.max_h_acc), mm(g.max_v_acc), mm(g.max_age))


def gnss_problems(g):
    return [type(p).__name__.split('_', 1)[1] for p in _G.GnssProblems(to_gnss_limits(g))]


def gnss_ok(v, g):
    return bool(_G.GnssOk(to_gnss(v), to_gnss_limits(g)))


def to_request(r):
    """messages.Request (NED only) -> Dafny Option<Request>."""
    if r is None:
        return SafetyCore.Option_None()
    alt = SafetyCore.Option_None() if r.alt is None else SafetyCore.Option_Some(mm(r.alt))
    return SafetyCore.Option_Some(SafetyCore.Request_Request(mm(r.stamp), mm(r.vx), mm(r.vy), alt))


def telemetry_valid(v, l):
    return bool(_C.TelemetryValid(to_vehicle(v), to_limits(l)))


# ---------------------------------------------------------------- step
def init():
    return _C.Init()


def step(state, now_s, v, req, core_limits, gnss_limits=None):
    """One supervisor cycle. Returns (new_state, out). core_limits from to_limits(),
    gnss_limits from to_gnss_limits() (None: no GNSS gate, same as required = false)."""
    if gnss_limits is None:
        return _C.Step(state, mm(now_s), to_vehicle(v), to_request(req), core_limits)
    return _G.StepG(state, mm(now_s), to_vehicle(v), to_gnss(v), to_request(req), core_limits,
                    gnss_limits)


def phase_name(phase):
    return type(phase).__name__.split('_', 1)[1].upper()


def reason_text(reason):
    name = type(reason).__name__.split('_', 1)[1]
    problem = getattr(reason, 'problem', None)
    return f'{name}({type(problem).__name__.split("_", 1)[1]})' if problem is not None else name


def command_si(opt_cmd):
    """Dafny Option<Command> -> dict in m/s, rad (or None)."""
    if not opt_cmd.is_Some:
        return None
    c = opt_cmd.value
    return {'vn': c.vn / 1000.0, 've': c.ve / 1000.0, 'vd': c.vd / 1000.0, 'yaw': c.yaw / 1000.0}
