include "MathUtil.dfy"
include "SafetyConfig.dfy"

// L3 safety supervisor: one pure step function and the proofs of its safety properties.
// The hand-written Python loop (safety_critical_dafny_NOT_supported/.../supervisor.py) only
// reads inputs, calls Step, and sends the returned command (or nothing).
module SafetyCore {
  import opened MathUtil
  import opened SafetyConfig

  // ---------------------------------------------------------------- data
  datatype Option<T> = None | Some(value: T)

  datatype Phase = Disarmed | Standby | Active | Braking | Latched

  datatype HealthProblem = PosInvalid | NotInAir | BatteryLow | OutsideFence | AltitudeOutOfBand

  datatype Reason =
    | Start | Armed | DisarmedNow | HeartbeatLost
    | NotReady(problem: HealthProblem) | Ready | NoConsent(problem: HealthProblem)
    | PilotEngaged | ModeChanged | Forwarding | Fault(problem: HealthProblem)
    | RequestStale | BrakeDone | Reengage

  // Raw telemetry as the I/O shell received it. Ages in ms (a huge age = never received).
  //  batteryPct  : PX4 battery_remaining, < 0 = unknown
  //  batteryAge  : ms since the last battery report (huge = never)
  //  batteryWarn : PX4 reports the battery LOW/CRITICAL/EMERGENCY/FAILED/UNHEALTHY
  datatype Vehicle = Vehicle(
    heartbeatAge: int, posAge: int, homeKnown: bool,
    armed: bool, inAir: bool, offboard: bool,
    posN: int, posE: int, alt: int, velN: int, velE: int, yaw: int,
    batteryPct: int, batteryAge: int, batteryWarn: bool)

  // A requester's wish in the local NED frame. stamp: requester clock (same host), ms.
  datatype Request = Request(stamp: int, vn: int, ve: int, alt: Option<int>)

  // Velocity setpoint: mm/s north, east, down; yaw in milliradians.
  datatype Command = Command(vn: int, ve: int, vd: int, yaw: int)

  datatype State = State(
    phase: Phase, reason: Reason, yawLock: int,
    lastVn: int, lastVe: int, lastT: int, hasLast: bool,
    brakeUntil: int, latchedAt: int)

  datatype Out = Out(phase: Phase, cmd: Option<Command>, reason: Reason, shadow: Option<Command>)

  function Init(): State { State(Disarmed, Start, 0, 0, 0, 0, false, 0, 0) }

  const MAX_POS_MM: int := 10_000_000
  const MAX_ALT_MM: int := 1_000_000
  const MAX_VEL_MMS: int := 100_000
  const FUTURE_TOLERANCE_MS: int := 50

  // ---------------------------------------------------------------- predicates
  predicate LinkFresh(v: Vehicle, L: Limits) { 0 <= v.heartbeatAge <= L.heartbeatTimeout }

  predicate TelemetryValid(v: Vehicle, L: Limits) {
    && LinkFresh(v, L)
    && 0 <= v.posAge <= L.telemetryTimeout && v.homeKnown
    && Abs(v.posN) <= MAX_POS_MM && Abs(v.posE) <= MAX_POS_MM
    && -MAX_ALT_MM <= v.alt <= MAX_ALT_MM
    && Abs(v.velN) <= MAX_VEL_MMS && Abs(v.velE) <= MAX_VEL_MMS
  }

  predicate Fresh(r: Request, now: int, L: Limits) {
    -FUTURE_TOLERANCE_MS <= now - r.stamp <= L.requestTimeout
  }

  predicate InsideHardFence(v: Vehicle, L: Limits) {
    L.fenceNLo <= v.posN <= L.fenceNHi && L.fenceELo <= v.posE <= L.fenceEHi
  }

  // Battery known (fresh report, value >= 0): must be above the threshold. Unknown or stale:
  // acceptable only when the stage does not require battery data. PX4's own warning always wins.
  predicate BatteryOk(v: Vehicle, L: Limits) {
    && !v.batteryWarn
    && if 0 <= v.batteryPct && 0 <= v.batteryAge <= L.batteryTimeout then v.batteryPct >= L.minBatteryPct
       else !L.requireBattery
  }

  function Health(v: Vehicle, L: Limits): Option<HealthProblem> {
    if !TelemetryValid(v, L) then Some(PosInvalid)
    else if !v.inAir then Some(NotInAir)
    else if !BatteryOk(v, L) then Some(BatteryLow)
    else if !InsideHardFence(v, L) then Some(OutsideFence)
    else if !(L.altMin - L.altMargin <= v.alt <= L.altMax + L.altMargin) then Some(AltitudeOutOfBand)
    else None
  }

  // Braking distance of an outward velocity ends inside the soft fence: v^2 <= 2 a room.
  predicate AxisFenceOk(pos: int, vel: int, lo: int, hi: int, m: int, a: int) {
    && (vel > 0 ==> vel * vel <= 2 * a * (hi - m - pos))
    && (vel < 0 ==> vel * vel <= 2 * a * (pos - (lo + m)))
  }

  // ---------------------------------------------------------------- safety properties
  predicate VelocityOk(c: Command, L: Limits) {
    c.vn * c.vn + c.ve * c.ve <= L.maxXySpeed * L.maxXySpeed && Abs(c.vd) <= L.maxZSpeed
  }

  predicate GeofenceOk(c: Command, v: Vehicle, L: Limits) {
    && AxisFenceOk(v.posN, c.vn, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel)
    && AxisFenceOk(v.posE, c.ve, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel)
  }

  // NED: vd > 0 descends. Never climb at/above alt_max, never descend at/below alt_min.
  predicate AltitudeOk(c: Command, v: Vehicle, L: Limits) {
    (v.alt >= L.altMax ==> c.vd >= 0) && (v.alt <= L.altMin ==> c.vd <= 0)
  }

  predicate IsZeroMotion(c: Command) { c.vn == 0 && c.ve == 0 && c.vd == 0 }

  // Active => Healthy, stated WITHOUT Health() so that a bug inside Health (a dropped check)
  // breaks the proof instead of silently weakening it: ACTIVE only with the pilot's OFFBOARD,
  // valid telemetry, in the air, battery acceptable, inside the hard fence and the altitude band.
  predicate ActiveHealthy(v: Vehicle, L: Limits) {
    && v.offboard
    && TelemetryValid(v, L)
    && v.inAir
    && !v.batteryWarn
    && (if 0 <= v.batteryPct && 0 <= v.batteryAge <= L.batteryTimeout then v.batteryPct >= L.minBatteryPct
        else !L.requireBattery)
    && L.fenceNLo <= v.posN <= L.fenceNHi && L.fenceELo <= v.posE <= L.fenceEHi
    && L.altMin - L.altMargin <= v.alt <= L.altMax + L.altMargin
  }

  predicate SafeOut(o: Out, v: Vehicle, L: Limits) {
    o.cmd.Some? ==>
      && VelocityOk(o.cmd.value, L) && GeofenceOk(o.cmd.value, v, L) && AltitudeOk(o.cmd.value, v, L)
      && LinkFresh(v, L)
      && ((o.phase == Active || o.phase == Standby) ==> TelemetryValid(v, L))
      && (o.phase == Braking ==> IsZeroMotion(o.cmd.value))
      && (o.phase == Standby ==> IsZeroMotion(o.cmd.value))
      && o.phase != Latched && o.phase != Disarmed
  }

  // Forbidden: Active->Standby, Braking->Active/Standby, Latched->Active/Braking,
  // Latched->Standby unless re-engaging is configured.
  predicate Allowed(p: Phase, q: Phase, L: Limits) {
    q == Disarmed ||
    match p
      case Disarmed => true
      case Standby => true
      case Active => q == Active || q == Braking || q == Latched
      case Braking => q == Braking || q == Latched
      case Latched => q == Latched || (q == Standby && L.allowReengage)
  }

  // ---------------------------------------------------------------- command computation
  function FenceAxis(pos: int, vel: int, lo: int, hi: int, m: int, a: int): int
    requires a > 0
  {
    if vel > 0 then
      var room := hi - m - pos;
      if room > 0 then (MulNonNeg(2 * a, room); Min(vel, IntSqrt(2 * a * room))) else 0
    else if vel < 0 then
      var room := pos - (lo + m);
      if room > 0 then (MulNonNeg(2 * a, room); Max(vel, -(IntSqrt(2 * a * room) as int))) else 0
    else 0
  }

  lemma FenceAxisOk(pos: int, vel: int, lo: int, hi: int, m: int, a: int)
    requires a > 0
    ensures AxisFenceOk(pos, FenceAxis(pos, vel, lo, hi, m, a), lo, hi, m, a)
    ensures SameSign(FenceAxis(pos, vel, lo, hi, m, a), vel)
    ensures Abs(FenceAxis(pos, vel, lo, hi, m, a)) <= Abs(vel)
  {
    var r := FenceAxis(pos, vel, lo, hi, m, a);
    if vel > 0 {
      var room := hi - m - pos;
      if room > 0 {
        MulNonNeg(2 * a, room);
        var s := IntSqrt(2 * a * room);
        if r > 0 { SquareMono(r, s); }
      }
    } else if vel < 0 {
      var room := pos - (lo + m);
      if room > 0 {
        MulNonNeg(2 * a, room);
        var s := IntSqrt(2 * a * room);
        if r < 0 { SquareMono(-r, s); assert r * r == (-r) * (-r); }
      }
    }
  }

  // Shrinking a velocity toward zero keeps it inside the fence.
  lemma AxisFenceMono(pos: int, v: int, w: int, lo: int, hi: int, m: int, a: int)
    requires AxisFenceOk(pos, v, lo, hi, m, a) && SameSign(w, v) && Abs(w) <= Abs(v)
    ensures AxisFenceOk(pos, w, lo, hi, m, a)
  {
    if w != 0 { SquareMonoAbs(w, v); }
  }

  function AltTarget(r: Request, L: Limits): int
    requires Valid(L)
  {
    Clamp(if r.alt.Some? then r.alt.value else L.altTarget, L.altMin, L.altMax)
  }

  // opaque: the step proofs only need ComputeCmdSafe, not the arithmetic inside. Keeping the
  // body hidden keeps them small, so a broken step rule fails fast instead of timing out.
  opaque function ComputeCmd(s: State, now: int, v: Vehicle, r: Request, L: Limits, yaw: int): Command
    requires Valid(L)
  {
    var t := LimitNorm(r.vn, r.ve, L.maxXySpeed);                       // 1. speed ceiling
    var dt := if s.hasLast then Clamp(now - s.lastT, 0, 200) else L.periodMs;
    MulNonNeg(L.maxXyAccel, dt);
    var dv := L.maxXyAccel * dt / 1000;                                   // 2. accel (best effort)
    var an := if s.hasLast then Clamp(t.0, s.lastVn - dv, s.lastVn + dv) else t.0;
    var ae := if s.hasLast then Clamp(t.1, s.lastVe - dv, s.lastVe + dv) else t.1;
    var fn := FenceAxis(v.posN, an, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel);  // 3. fence
    var fe := FenceAxis(v.posE, ae, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel);
    var c := LimitNorm(fn, fe, L.maxXySpeed);                             // 4. ceiling again
    var vd := Clamp(L.altKpMilli * (v.alt - AltTarget(r, L)) / 1000, -L.maxZSpeed, L.maxZSpeed);
    Command(c.0, c.1, vd, yaw)
  }

  lemma ComputeCmdSafe(s: State, now: int, v: Vehicle, r: Request, L: Limits, yaw: int)
    requires Valid(L)
    ensures var c := ComputeCmd(s, now, v, r, L, yaw);
      VelocityOk(c, L) && GeofenceOk(c, v, L) && AltitudeOk(c, v, L)
  {
    reveal ComputeCmd();
    var t := LimitNorm(r.vn, r.ve, L.maxXySpeed);
    var dt := if s.hasLast then Clamp(now - s.lastT, 0, 200) else L.periodMs;
    MulNonNeg(L.maxXyAccel, dt);
    var dv := L.maxXyAccel * dt / 1000;
    var an := if s.hasLast then Clamp(t.0, s.lastVn - dv, s.lastVn + dv) else t.0;
    var ae := if s.hasLast then Clamp(t.1, s.lastVe - dv, s.lastVe + dv) else t.1;
    var fn := FenceAxis(v.posN, an, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel);
    var fe := FenceAxis(v.posE, ae, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel);
    FenceAxisOk(v.posN, an, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel);
    FenceAxisOk(v.posE, ae, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel);
    var c := LimitNorm(fn, fe, L.maxXySpeed);
    AxisFenceMono(v.posN, fn, c.0, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel);
    AxisFenceMono(v.posE, fe, c.1, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel);
    var target := AltTarget(r, L);
    if v.alt >= L.altMax { MulNonNeg(L.altKpMilli, v.alt - target); }
    if v.alt <= L.altMin { MulNonPos(L.altKpMilli, v.alt - target); }
  }

  // ---------------------------------------------------------------- the step
  function Latch(s: State, now: int, why: Reason): (State, Out) {
    var s2 := s.(phase := Latched, reason := why, latchedAt := now);
    (s2, Out(Latched, None, why, None))
  }

  function StepBraking(s: State, now: int, v: Vehicle, L: Limits): (State, Out)
    requires s.phase == Braking
  {
    if !v.offboard then Latch(s, now, ModeChanged)
    else if now >= s.brakeUntil then Latch(s, now, BrakeDone)
    else (s, Out(Braking, Some(Command(0, 0, 0, s.yawLock)), s.reason, None))
  }

  function StepActive(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits): (State, Out)
    requires Valid(L) && s.phase == Active
  {
    if !v.offboard then Latch(s, now, ModeChanged)
    else
      var prob := Health(v, L);
      if prob.Some? then
        StepBraking(s.(phase := Braking, reason := Fault(prob.value), brakeUntil := now + L.brakeTime), now, v, L)
      else if req.None? || !Fresh(req.value, now, L) then
        StepBraking(s.(phase := Braking, reason := RequestStale, brakeUntil := now + L.brakeTime), now, v, L)
      else
        var c := ComputeCmd(s, now, v, req.value, L, s.yawLock);
        var s2 := s.(reason := Forwarding, lastVn := c.vn, lastVe := c.ve, lastT := now, hasLast := true);
        (s2, Out(Active, Some(c), Forwarding, None))
  }

  function StepStandby(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits): (State, Out)
    requires Valid(L) && s.phase == Standby
  {
    var prob := Health(v, L);
    if !v.offboard then
      if prob.Some? then
        (s.(reason := NotReady(prob.value)), Out(Standby, None, NotReady(prob.value), None))
      else
        var shadow := if req.Some? && Fresh(req.value, now, L)
                      then Some(ComputeCmd(s, now, v, req.value, L, v.yaw)) else None;
        (s.(reason := Ready), Out(Standby, Some(Command(0, 0, 0, v.yaw)), Ready, shadow))
    else if prob.Some? then
      Latch(s, now, NoConsent(prob.value))    // OFFBOARD without our consent: stay out of it
    else
      StepActive(s.(phase := Active, reason := PilotEngaged, yawLock := v.yaw,
                    lastVn := v.velN, lastVe := v.velE, lastT := now, hasLast := true), now, v, req, L)
  }

  function Step(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits): (State, Out)
    requires Valid(L)
  {
    if !LinkFresh(v, L) then
      if s.phase == Active || s.phase == Braking then Latch(s, now, HeartbeatLost)
      else (s.(reason := HeartbeatLost), Out(s.phase, None, HeartbeatLost, None))
    else if !v.armed then
      var s2 := s.(phase := Disarmed, reason := DisarmedNow, hasLast := false);
      (s2, Out(Disarmed, None, DisarmedNow, None))
    else
      var s1 := if s.phase == Disarmed then s.(phase := Standby, reason := Armed) else s;
      if s1.phase == Latched then
        if L.allowReengage && !v.offboard && now - s1.latchedAt >= L.reengageDelay then
          StepStandby(s1.(phase := Standby, reason := Reengage), now, v, req, L)
        else (s1, Out(Latched, None, s1.reason, None))
      else if s1.phase == Standby then StepStandby(s1, now, v, req, L)
      else if s1.phase == Active then StepActive(s1, now, v, req, L)
      else StepBraking(s1, now, v, L)
  }

  // ---------------------------------------------------------------- proofs
  // Health() finding no problem really means healthy (kept as its own small lemma so that a
  // check dropped from Health fails here at once instead of inside the big step proofs).
  lemma HealthyWhenNoProblem(v: Vehicle, L: Limits)
    requires v.offboard && Health(v, L).None?
    ensures ActiveHealthy(v, L)
  {}

  lemma StepActiveProps(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && s.phase == Active && LinkFresh(v, L)
    ensures var (s2, o) := StepActive(s, now, v, req, L);
      SafeOut(o, v, L) && o.phase == s2.phase && Allowed(Active, s2.phase, L)
      && (o.phase == Active && o.cmd.Some? ==> req.Some? && Fresh(req.value, now, L))
      && (o.phase == Active ==> ActiveHealthy(v, L))
  {
    if v.offboard && Health(v, L).None? {
      HealthyWhenNoProblem(v, L);
      if req.Some? && Fresh(req.value, now, L) {
        ComputeCmdSafe(s, now, v, req.value, L, s.yawLock);
      }
    }
  }

  lemma StepStandbyProps(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && s.phase == Standby && LinkFresh(v, L)
    ensures var (s2, o) := StepStandby(s, now, v, req, L);
      SafeOut(o, v, L) && o.phase == s2.phase && Allowed(Standby, s2.phase, L)
      && (o.phase == Active && o.cmd.Some? ==> req.Some? && Fresh(req.value, now, L))
      && (o.phase == Active ==> ActiveHealthy(v, L))
  {
    if v.offboard && Health(v, L).None? {
      StepActiveProps(s.(phase := Active, reason := PilotEngaged, yawLock := v.yaw,
                         lastVn := v.velN, lastVe := v.velE, lastT := now, hasLast := true), now, v, req, L);
    }
  }

  // Velocity Limit, Geofence, Altitude Limit, Telemetry Validation (every output),
  // State Transition (only allowed transitions), Command Freshness, Active => Healthy.
  lemma StepProps(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L)
    ensures var (s2, o) := Step(s, now, v, req, L);
      && SafeOut(o, v, L)
      && o.phase == s2.phase
      && Allowed(s.phase, s2.phase, L)
      && (o.phase == Active && o.cmd.Some? ==> req.Some? && Fresh(req.value, now, L))
      && (o.phase == Active ==> ActiveHealthy(v, L))
  {
    if LinkFresh(v, L) && v.armed {
      var s1 := if s.phase == Disarmed then s.(phase := Standby, reason := Armed) else s;
      if s1.phase == Latched {
        if L.allowReengage && !v.offboard && now - s1.latchedAt >= L.reengageDelay {
          StepStandbyProps(s1.(phase := Standby, reason := Reengage), now, v, req, L);
        }
      } else if s1.phase == Standby {
        StepStandbyProps(s1, now, v, req, L);
      } else if s1.phase == Active {
        StepActiveProps(s1, now, v, req, L);
      }
    }
  }

  // No consent: the pilot (or anything else) puts PX4 in OFFBOARD while the vehicle is not
  // healthy -> LATCHED at once, nothing sent (not even zero setpoints).
  lemma NoConsentLatches(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && s.phase == Standby && LinkFresh(v, L) && v.armed && v.offboard
    requires !ActiveHealthy(v, L)
    ensures Step(s, now, v, req, L).1.phase == Latched
    ensures Step(s, now, v, req, L).1.cmd.None?
  {
    if Health(v, L).None? { HealthyWhenNoProblem(v, L); }
  }

  // Emergency Latch: while armed and re-engaging is not configured, LATCHED is never left
  // and nothing is sent. (Disarming is the only way out.)
  lemma LatchIsSticky(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && s.phase == Latched && v.armed && !L.allowReengage
    ensures Step(s, now, v, req, L).0.phase == Latched
    ensures Step(s, now, v, req, L).1.cmd.None?
  {}

  // Even when re-engaging is configured, LATCHED never jumps straight to ACTIVE or BRAKING.
  lemma LatchNeverResumesDirectly(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && s.phase == Latched
    ensures Step(s, now, v, req, L).0.phase in {Latched, Standby, Disarmed}
  {
    StepProps(s, now, v, req, L);
  }

  // Command Arbitration: when a safety condition holds, the requester has no influence at all.
  predicate SafetyOverride(s: State, now: int, v: Vehicle, L: Limits) {
    || !LinkFresh(v, L) || !v.armed
    || s.phase == Braking
    || (s.phase == Latched && !(L.allowReengage && !v.offboard && now - s.latchedAt >= L.reengageDelay))
    || (s.phase == Active && (!v.offboard || Health(v, L).Some?))
  }

  lemma ArbitrationSafetyWins(s: State, now: int, v: Vehicle, r1: Option<Request>, r2: Option<Request>, L: Limits)
    requires Valid(L) && SafetyOverride(s, now, v, L)
    ensures Step(s, now, v, r1, L) == Step(s, now, v, r2, L)
  {}
}
