"""Supervisor decision logic: pure, deterministic, no I/O (unit-tested).

Phases
  DISARMED  not armed. Silent. Latch is cleared here and only here (unless allow_reengage).
  STANDBY   armed. If in air and healthy, stream a zero-velocity "hold" setpoint so that the
            *pilot* can flip the RC switch to OFFBOARD. If unhealthy, stay silent -> PX4
            refuses OFFBOARD. Requests are evaluated as "shadow" commands (logged, not sent).
  ACTIVE    PX4 is in OFFBOARD. Requests are validated, clamped and forwarded.
  BRAKING   any fault while ACTIVE: send zero velocity for brake_time, then LATCHED.
  LATCHED   silent. PX4 notices the missing setpoints (COM_OF_LOSS_T) and runs its
            offboard-loss action; the pilot owns the aircraft for the rest of the flight.

Leaving OFFBOARD while ACTIVE/BRAKING (pilot switch, stick override, PX4 failsafe) latches
immediately, so the supervisor never fights the pilot or PX4.
The supervisor never arms, takes off, lands or changes modes.
"""
import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Optional

from pd_safety.messages import Request, Vehicle
from pd_safety.px4 import OFFBOARD


class Phase(str, Enum):
    DISARMED = 'DISARMED'
    STANDBY = 'STANDBY'
    ACTIVE = 'ACTIVE'
    BRAKING = 'BRAKING'
    LATCHED = 'LATCHED'


@dataclass
class Command:
    vn: float
    ve: float
    vd: float
    yaw: float

    @property
    def xy_speed(self):
        return math.hypot(self.vn, self.ve)


@dataclass
class Output:
    phase: Phase
    command: Optional[Command]          # None -> send nothing (silent)
    reason: str
    events: list = field(default_factory=list)
    shadow: Optional[Command] = None    # what ACTIVE would send (STANDBY only)


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


class Supervisor:
    def __init__(self, limits):
        self.l = limits
        self.phase = Phase.DISARMED
        self.reason = 'start'
        self.yaw_lock = 0.0
        self.last_vn = self.last_ve = 0.0
        self.last_t = None
        self.brake_until = 0.0
        self.latched_at = 0.0

    # ---- helpers -------------------------------------------------------------------
    def _go(self, phase, reason, events):
        if phase != self.phase or reason != self.reason:
            events.append(f'{self.phase.value} -> {phase.value}: {reason}')
        self.phase, self.reason = phase, reason

    def _latch(self, reason, now, events):
        self._go(Phase.LATCHED, reason, events)
        self.latched_at = now
        return Output(Phase.LATCHED, None, reason, events)

    def request_fresh(self, now, req):
        return (req is not None and -0.05 <= now - req.stamp <= self.l.request_timeout)

    def _health_problem(self, v):
        """Problems that forbid (or abort) OFFBOARD."""
        l = self.l
        if not v.pos_ok:
            return 'position estimate invalid / home unknown'
        if not v.in_air:
            return 'not in air'
        if v.battery_pct is not None and v.battery_pct < l.min_battery_pct:
            return f'battery {v.battery_pct:.0f}% < {l.min_battery_pct:.0f}%'
        if not (l.fence_north[0] <= v.pos_n <= l.fence_north[1]
                and l.fence_east[0] <= v.pos_e <= l.fence_east[1]):
            return f'outside fence (n={v.pos_n:.1f}, e={v.pos_e:.1f})'
        if not (l.alt_min - l.alt_margin <= v.alt <= l.alt_max + l.alt_margin):
            return f'altitude {v.alt:.1f} m outside hard band'
        return None

    def _fence_axis(self, pos, vel, lo, hi):
        """Limit outward velocity so the braking distance ends inside the soft fence."""
        a = self.l.max_xy_accel
        if vel > 0:
            room = hi - self.l.fence_margin - pos
            return min(vel, math.sqrt(2 * a * room) if room > 0 else 0.0)
        if vel < 0:
            room = pos - (lo + self.l.fence_margin)
            return max(vel, -math.sqrt(2 * a * room) if room > 0 else 0.0)
        return vel

    def compute(self, now, v, req, commit):
        l = self.l
        if req.frame == 'body':
            c, s = math.cos(v.yaw), math.sin(v.yaw)
            vn, ve = req.vx * c - req.vy * s, req.vx * s + req.vy * c
        else:
            vn, ve = req.vx, req.vy
        # 1. speed ceiling
        speed = math.hypot(vn, ve)
        if speed > l.max_xy_speed:
            vn, ve = vn * l.max_xy_speed / speed, ve * l.max_xy_speed / speed
        # 2. acceleration (command change) limit
        dt = 1.0 / l.rate_hz if self.last_t is None else _clamp(now - self.last_t, 0.0, 0.2)
        dvn, dve = vn - self.last_vn, ve - self.last_ve
        dv, dv_max = math.hypot(dvn, dve), l.max_xy_accel * max(dt, 1e-3)
        if dv > dv_max:
            vn, ve = self.last_vn + dvn * dv_max / dv, self.last_ve + dve * dv_max / dv
        # 3. fence wins over smoothness (PX4 itself smooths the braking)
        vn = self._fence_axis(v.pos_n, vn, *l.fence_north)
        ve = self._fence_axis(v.pos_e, ve, *l.fence_east)
        # 4. altitude: requests may only choose inside the soft band
        target = _clamp(l.alt_target if req.alt is None else req.alt, l.alt_min, l.alt_max)
        vd = _clamp(l.alt_kp * (v.alt - target), -l.max_z_speed, l.max_z_speed)
        if commit:
            self.last_vn, self.last_ve, self.last_t = vn, ve, now
        return Command(vn, ve, vd, self.yaw_lock if commit else v.yaw)

    # ---- main entry ----------------------------------------------------------------
    def step(self, now, v: Vehicle, req: Optional[Request]) -> Output:
        events = []
        if not v.link_ok:
            if self.phase in (Phase.ACTIVE, Phase.BRAKING):
                return self._latch('PX4 heartbeat lost', now, events)
            return Output(self.phase, None, 'PX4 heartbeat lost', events)

        if not v.armed:
            self._go(Phase.DISARMED, 'disarmed', events)
            self.last_t = None
            return Output(self.phase, None, self.reason, events)

        if self.phase == Phase.DISARMED:
            self._go(Phase.STANDBY, 'armed', events)

        if self.phase == Phase.LATCHED:
            if (self.l.allow_reengage and v.mode != OFFBOARD
                    and now - self.latched_at >= self.l.reengage_delay):
                self._go(Phase.STANDBY, 're-engage allowed (pilot has control)', events)
            else:
                return Output(Phase.LATCHED, None, self.reason, events)

        if self.phase == Phase.STANDBY:
            problem = self._health_problem(v)
            if v.mode != OFFBOARD:
                shadow = self.compute(now, v, req, commit=False) if (
                    problem is None and self.request_fresh(now, req)) else None
                if problem:
                    return Output(Phase.STANDBY, None, f'not ready: {problem}', events)
                return Output(Phase.STANDBY, Command(0.0, 0.0, 0.0, v.yaw),
                              'ready: pilot may engage OFFBOARD', events, shadow)
            if problem:   # OFFBOARD without our consent (another source?) -> stay out of it
                return self._latch(f'OFFBOARD entered while not ready: {problem}', now, events)
            self._go(Phase.ACTIVE, 'pilot engaged OFFBOARD', events)
            self.yaw_lock = v.yaw
            self.last_vn, self.last_ve, self.last_t = v.vel_n, v.vel_e, now

        if self.phase == Phase.ACTIVE:
            if v.mode != OFFBOARD:
                return self._latch(f'mode -> {v.mode} (pilot/PX4 took control)', now, events)
            fault = self._health_problem(v)
            if fault is None and not self.request_fresh(now, req):
                fault = 'request stale or missing (tracker unhealthy)'
            if fault is None:
                return Output(Phase.ACTIVE, self.compute(now, v, req, commit=True),
                              f'forwarding {req.source}', events)
            self._go(Phase.BRAKING, fault, events)
            self.brake_until = now + self.l.brake_time

        # BRAKING
        if v.mode != OFFBOARD:
            return self._latch(f'mode -> {v.mode} during braking', now, events)
        if now >= self.brake_until:
            return self._latch(f'{self.reason} -> silent, PX4 offboard-loss action', now, events)
        return Output(Phase.BRAKING, Command(0.0, 0.0, 0.0, self.yaw_lock), self.reason, events)
