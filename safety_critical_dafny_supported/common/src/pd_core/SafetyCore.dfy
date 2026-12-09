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
                         | StickStale

  datatype Reason =
    | Start | Armed | DisarmedNow | HeartbeatLost
    | NotReady(problem: HealthProblem) | Ready | NoConsent(problem: HealthProblem)
    | PilotEngaged | ModeChanged | Forwarding | Fault(problem: HealthProblem)
    | RequestStale | BrakeDone | Reengage
    | EngagedBeforeReady | PilotSticks

  // Raw telemetry as the I/O shell received it. Ages in ms (a huge age = never received).
  //  batteryPct  : PX4 battery_remaining, < 0 = unknown
  //  batteryAge  : ms since the last battery report (huge = never)
  //  batteryWarn : PX4 reports the battery LOW/CRITICAL/EMERGENCY/FAILED/UNHEALTHY
  //  stickZ      : pilot's throttle stick, -1000 (down) .. 1000 (up), 0 = centre
  //  stickMove   : largest roll / pitch / yaw stick deflection, 0 .. 1000
  //  stickAge    : ms since the last stick report (huge = never)
  datatype Vehicle = Vehicle(
    heartbeatAge: int, posAge: int, homeKnown: bool,
    armed: bool, inAir: bool, offboard: bool,
    posN: int, posE: int, alt: int, velN: int, velE: int, yaw: int,
    batteryPct: int, batteryAge: int, batteryWarn: bool,
    stickZ: int, stickMove: int, stickAge: int)

  // A requester's wish in the local NED frame. stamp: requester clock (same host), ms.
  datatype Request = Request(stamp: int, vn: int, ve: int, alt: Option<int>)

  // Velocity setpoint: mm/s north, east, down; yaw in milliradians.
  datatype Command = Command(vn: int, ve: int, vd: int, yaw: int)

  datatype State = State(
    phase: Phase, reason: Reason, yawLock: int,
    lastVn: int, lastVe: int, lastT: int, hasLast: bool,
    brakeUntil: int, latchedAt: int,
    altLock: int)            // altitude held in ACTIVE (mm): the altitude at hand-over, then moved
                             // by the pilot's throttle stick

  datatype Out = Out(phase: Phase, cmd: Option<Command>, reason: Reason, shadow: Option<Command>)

  function Init(): State { State(Disarmed, Start, 0, 0, 0, 0, false, 0, 0, 0) }

  const MAX_POS_MM: int := 10_000_000
  const MAX_ALT_MM: int := 1_000_000
  const MAX_VEL_MMS: int := 100_000
  const FUTURE_TOLERANCE_MS: int := 50
  const STICK_DEAD: int := 200         // throttle within +-20 % of centre: hold the altitude
  const STICK_TAKEOVER: int := 300     // roll / pitch / yaw beyond 30 %: the pilot is steering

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

  predicate StickFresh(v: Vehicle, L: Limits) { 0 <= v.stickAge <= L.telemetryTimeout }

  // The pilot moves roll, pitch or yaw while we are flying: that is a take-over.
  predicate Steering(v: Vehicle, L: Limits) {
    L.requireSticks && StickFresh(v, L) && v.stickMove > STICK_TAKEOVER
  }

  function Health(v: Vehicle, L: Limits): Option<HealthProblem> {
    if !TelemetryValid(v, L) then Some(PosInvalid)
    else if !v.inAir then Some(NotInAir)
    else if !BatteryOk(v, L) then Some(BatteryLow)
    else if !InsideHardFence(v, L) then Some(OutsideFence)
    else if !(L.altMin - L.altMargin <= v.alt <= L.altMax + L.altMargin) then Some(AltitudeOutOfBand)
    else if L.requireSticks && !StickFresh(v, L) then Some(StickStale)
    else None
  }

  // Healthy apart from the pilot's OFFBOARD switch (what STANDBY waits for).
  predicate Healthy(v: Vehicle, L: Limits) { ActiveHealthy(v.(offboard := true), L) }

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
    && (L.requireSticks ==> 0 <= v.stickAge <= L.telemetryTimeout)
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
      case Disarmed => q == Standby || q == Latched    // never straight into ACTIVE / BRAKING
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

  // FenceAxisOk alone is also true for "always 0". These three say what FenceAxis really does:
  // (1) a velocity that already respects the braking distance passes UNCHANGED
  //     (inward motion is never touched, so a vehicle beyond the soft fence can come back);
  lemma FenceAxisExact(pos: int, vel: int, lo: int, hi: int, m: int, a: int)
    requires a > 0 && AxisFenceOk(pos, vel, lo, hi, m, a)
    ensures FenceAxis(pos, vel, lo, hi, m, a) == vel
  {
    if vel > 0 {
      var room := hi - m - pos;
      SquarePos(vel);
      if room <= 0 { MulNonPos(2 * a, room); }
      else { MulNonNeg(2 * a, room); IntSqrtMax(vel, 2 * a * room); }
    } else if vel < 0 {
      var room := pos - (lo + m);
      SquarePos(vel);
      if room <= 0 { MulNonPos(2 * a, room); }
      else { MulNonNeg(2 * a, room); assert (-vel) * (-vel) == vel * vel; IntSqrtMax(-vel, 2 * a * room); }
    }
  }

  // (2) otherwise the result is the FASTEST allowed speed in the requested direction;
  lemma FenceAxisMaximal(pos: int, vel: int, w: int, lo: int, hi: int, m: int, a: int)
    requires a > 0 && SameSign(w, vel) && Abs(w) <= Abs(vel) && AxisFenceOk(pos, w, lo, hi, m, a)
    ensures Abs(w) <= Abs(FenceAxis(pos, vel, lo, hi, m, a))
  {
    if w > 0 {
      var room := hi - m - pos;
      SquarePos(w);
      if room <= 0 { MulNonPos(2 * a, room); }
      else { MulNonNeg(2 * a, room); IntSqrtMax(w, 2 * a * room); }
    } else if w < 0 {
      var room := pos - (lo + m);
      SquarePos(w);
      if room <= 0 { MulNonPos(2 * a, room); }
      else { MulNonNeg(2 * a, room); assert (-w) * (-w) == w * w; IntSqrtMax(-w, 2 * a * room); }
    }
  }

  // (3) at or beyond the soft fence the outward component is exactly zero.
  lemma FenceAxisBlocksOutward(pos: int, vel: int, lo: int, hi: int, m: int, a: int)
    requires a > 0
    ensures vel > 0 && pos >= hi - m ==> FenceAxis(pos, vel, lo, hi, m, a) == 0
    ensures vel < 0 && pos <= lo + m ==> FenceAxis(pos, vel, lo, hi, m, a) == 0
  {}

  // What AxisFenceOk means physically: braking at a from this speed stops inside the soft fence.
  lemma FenceStopsInside(pos: int, vel: int, lo: int, hi: int, m: int, a: int)
    requires a > 0 && AxisFenceOk(pos, vel, lo, hi, m, a)
    ensures vel > 0 ==> pos + (vel * vel) / (2 * a) <= hi - m
    ensures vel < 0 ==> pos - (vel * vel) / (2 * a) >= lo + m
  {
    if vel > 0 { DivLe(vel * vel, 2 * a, hi - m - pos); }
    else if vel < 0 { DivLe(vel * vel, 2 * a, pos - (lo + m)); }
  }

  // Shrinking a velocity toward zero keeps it inside the fence.
  lemma AxisFenceMono(pos: int, v: int, w: int, lo: int, hi: int, m: int, a: int)
    requires AxisFenceOk(pos, v, lo, hi, m, a) && SameSign(w, v) && Abs(w) <= Abs(v)
    ensures AxisFenceOk(pos, w, lo, hi, m, a)
  {
    if w != 0 { SquareMonoAbs(w, v); }
  }

  // Altitude to hold: the requester's (missions), else the locked one; always inside the band.
  function AltTarget(r: Request, lock: int, L: Limits): int
    requires Valid(L)
  {
    Clamp(if r.alt.Some? then r.alt.value else lock, L.altMin, L.altMax)
  }

  // Pilot's vertical wish from the throttle stick, mm/s, + = up. Zero inside the dead zone,
  // then linear up to maxZSpeed at full stick. Zero when sticks are not used or stale.
  function PilotClimb(v: Vehicle, L: Limits): int
    requires Valid(L)
  {
    if !L.requireSticks || !StickFresh(v, L) then 0
    else
      var z := Clamp(v.stickZ, -1000, 1000);
      if z > STICK_DEAD then (z - STICK_DEAD) * L.maxZSpeed / (1000 - STICK_DEAD)
      else if z < -STICK_DEAD then -((-z - STICK_DEAD) * L.maxZSpeed / (1000 - STICK_DEAD))
      else 0
  }

  lemma PilotClimbProps(v: Vehicle, L: Limits)
    requires Valid(L)
    ensures var c := PilotClimb(v, L);
      && -L.maxZSpeed <= c <= L.maxZSpeed
      && (c > 0 ==> v.stickZ > STICK_DEAD) && (c < 0 ==> v.stickZ < -STICK_DEAD)
      && (c != 0 ==> L.requireSticks && StickFresh(v, L))
      && (L.requireSticks && StickFresh(v, L) && v.stickZ >= 1000 ==> c == L.maxZSpeed)
      && (L.requireSticks && StickFresh(v, L) && v.stickZ <= -1000 ==> c == -L.maxZSpeed)
  {
    var z := Clamp(v.stickZ, -1000, 1000);
    if z > STICK_DEAD {
      MulNonNeg(z - STICK_DEAD, L.maxZSpeed);
      MulLeftMono(L.maxZSpeed, z - STICK_DEAD, 800);
      DivLe((z - STICK_DEAD) * L.maxZSpeed, 800, L.maxZSpeed);
    } else if z < -STICK_DEAD {
      MulNonNeg(-z - STICK_DEAD, L.maxZSpeed);
      MulLeftMono(L.maxZSpeed, -z - STICK_DEAD, 800);
      DivLe((-z - STICK_DEAD) * L.maxZSpeed, 800, L.maxZSpeed);
    }
  }

  // The held altitude after this cycle: moved by the pilot's wish for the time since the last
  // cycle (at most 200 ms, so a stalled loop cannot jump), and kept inside the band.
  function LockStep(s: State, now: int, v: Vehicle, L: Limits): int
    requires Valid(L)
  {
    var dt := if s.hasLast then Clamp(now - s.lastT, 0, 200) else 0;
    Clamp(s.altLock + DivTrunc(PilotClimb(v, L) * dt, 1000), L.altMin, L.altMax)
  }

  // What the altitude lock does: stays inside the band; does not move while the throttle is
  // centred (or sticks are not used); moves only in the direction the stick points.
  lemma LockStepProps(s: State, now: int, v: Vehicle, L: Limits)
    requires Valid(L)
    ensures var k := LockStep(s, now, v, L); var k0 := Clamp(s.altLock, L.altMin, L.altMax);
      && L.altMin <= k <= L.altMax
      && (PilotClimb(v, L) == 0 || !s.hasLast || now <= s.lastT ==> k == k0)
      && (PilotClimb(v, L) > 0 ==> k >= k0)
      && (PilotClimb(v, L) < 0 ==> k <= k0)
  {
    var dt := if s.hasLast then Clamp(now - s.lastT, 0, 200) else 0;
    var c := PilotClimb(v, L);
    if c >= 0 { MulNonNeg(c, dt); } else { MulNonPos(dt, c); assert c * dt == dt * c; }
  }

  // Largest change of a commanded horizontal component in this cycle (mm/s).
  function AccelStep(s: State, now: int, L: Limits): (dv: int)
    requires Valid(L)
    ensures dv >= 0
  {
    var dt := if s.hasLast then Clamp(now - s.lastT, 0, 200) else L.periodMs;
    MulNonNeg(L.maxXyAccel, dt);
    L.maxXyAccel * dt / 1000                                              // 2. accel (best effort)
  }

  // opaque: the step proofs only need ComputeCmdSafe, not the arithmetic inside. Keeping the
  // body hidden keeps them small, so a broken step rule fails fast instead of timing out.
  opaque function ComputeCmd(s: State, now: int, v: Vehicle, r: Request, L: Limits, yaw: int): Command
    requires Valid(L)
  {
    var t := LimitNorm(r.vn, r.ve, L.maxXySpeed);                       // 1. speed ceiling
    var dv := AccelStep(s, now, L);
    var an := if s.hasLast then Clamp(t.0, s.lastVn - dv, s.lastVn + dv) else t.0;
    var ae := if s.hasLast then Clamp(t.1, s.lastVe - dv, s.lastVe + dv) else t.1;
    var fn := FenceAxis(v.posN, an, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel);  // 3. fence
    var fe := FenceAxis(v.posE, ae, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel);
    var c := LimitNorm(fn, fe, L.maxXySpeed);                             // 4. ceiling again
    var vd := Clamp(L.altKpMilli * (v.alt - AltTarget(r, s.altLock, L)) / 1000, -L.maxZSpeed, L.maxZSpeed);
    Command(c.0, c.1, vd, yaw)
  }

  lemma ComputeCmdSafe(s: State, now: int, v: Vehicle, r: Request, L: Limits, yaw: int)
    requires Valid(L)
    ensures var c := ComputeCmd(s, now, v, r, L, yaw);
      VelocityOk(c, L) && GeofenceOk(c, v, L) && AltitudeOk(c, v, L)
  {
    reveal ComputeCmd();
    var t := LimitNorm(r.vn, r.ve, L.maxXySpeed);
    var dv := AccelStep(s, now, L);
    var an := if s.hasLast then Clamp(t.0, s.lastVn - dv, s.lastVn + dv) else t.0;
    var ae := if s.hasLast then Clamp(t.1, s.lastVe - dv, s.lastVe + dv) else t.1;
    var fn := FenceAxis(v.posN, an, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel);
    var fe := FenceAxis(v.posE, ae, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel);
    FenceAxisOk(v.posN, an, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel);
    FenceAxisOk(v.posE, ae, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel);
    var c := LimitNorm(fn, fe, L.maxXySpeed);
    AxisFenceMono(v.posN, fn, c.0, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel);
    AxisFenceMono(v.posE, fe, c.1, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel);
    var target := AltTarget(r, s.altLock, L);
    if v.alt >= L.altMax { MulNonNeg(L.altKpMilli, v.alt - target); }
    if v.alt <= L.altMin { MulNonPos(L.altKpMilli, v.alt - target); }
  }

  // ComputeCmdSafe alone is also true for "always Command(0, 0, 0, 0)". The next three lemmas
  // tie the command to the request, so that a constant or destructive body cannot pass.
  //
  // Exact: a request that is already inside every limit (speed, accel step, braking distance to
  // the fence) is forwarded UNCHANGED.
  lemma ComputeCmdExact(s: State, now: int, v: Vehicle, r: Request, L: Limits, yaw: int)
    requires Valid(L)
    requires r.vn * r.vn + r.ve * r.ve <= L.maxXySpeed * L.maxXySpeed
    requires s.hasLast ==> Abs(r.vn - s.lastVn) <= AccelStep(s, now, L)
    requires s.hasLast ==> Abs(r.ve - s.lastVe) <= AccelStep(s, now, L)
    requires GeofenceOk(Command(r.vn, r.ve, 0, yaw), v, L)
    ensures ComputeCmd(s, now, v, r, L, yaw).vn == r.vn
    ensures ComputeCmd(s, now, v, r, L, yaw).ve == r.ve
  {
    reveal ComputeCmd();
    FenceAxisExact(v.posN, r.vn, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel);
    FenceAxisExact(v.posE, r.ve, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel);
  }

  // Shape: the yaw is the one asked for; a limited command never points away from the request
  // and is never larger; a component grows by at most one accel step per cycle; and a zero
  // request (hover) only ever slows the vehicle down, to exactly zero within reach.
  lemma ComputeCmdShape(s: State, now: int, v: Vehicle, r: Request, L: Limits, yaw: int)
    requires Valid(L)
    ensures var c := ComputeCmd(s, now, v, r, L, yaw);
      var dv := AccelStep(s, now, L);
      && c.yaw == yaw
      && (!s.hasLast ==> SameSign(c.vn, r.vn) && Abs(c.vn) <= Abs(r.vn))
      && (!s.hasLast ==> SameSign(c.ve, r.ve) && Abs(c.ve) <= Abs(r.ve))
      && (s.hasLast ==> Abs(c.vn) <= Abs(s.lastVn) + dv && Abs(c.ve) <= Abs(s.lastVe) + dv)
      && (s.hasLast && r.vn == 0 ==> SameSign(c.vn, s.lastVn) && Abs(c.vn) <= Max(0, Abs(s.lastVn) - dv))
      && (s.hasLast && r.ve == 0 ==> SameSign(c.ve, s.lastVe) && Abs(c.ve) <= Max(0, Abs(s.lastVe) - dv))
  {
    reveal ComputeCmd();
    var t := LimitNorm(r.vn, r.ve, L.maxXySpeed);
    var dv := AccelStep(s, now, L);
    var an := if s.hasLast then Clamp(t.0, s.lastVn - dv, s.lastVn + dv) else t.0;
    var ae := if s.hasLast then Clamp(t.1, s.lastVe - dv, s.lastVe + dv) else t.1;
    FenceAxisOk(v.posN, an, L.fenceNLo, L.fenceNHi, L.fenceMargin, L.maxXyAccel);
    FenceAxisOk(v.posE, ae, L.fenceELo, L.fenceEHi, L.fenceMargin, L.maxXyAccel);
  }

  // Altitude hold: the target is the request (or the stage default) clamped into the band, and
  // the vertical command always points at it (NED: vd < 0 climbs), zero exactly on target.
  lemma ComputeCmdAltitude(s: State, now: int, v: Vehicle, r: Request, L: Limits, yaw: int)
    requires Valid(L)
    ensures var c := ComputeCmd(s, now, v, r, L, yaw);
      var target := AltTarget(r, s.altLock, L);
      && L.altMin <= target <= L.altMax
      && (r.alt.None? ==> target == Clamp(s.altLock, L.altMin, L.altMax))
      && (r.alt.Some? && L.altMin <= r.alt.value <= L.altMax ==> target == r.alt.value)
      && (v.alt == target ==> c.vd == 0)
      && (v.alt < target ==> c.vd < 0)
      && (v.alt > target ==> c.vd >= 0)
      && (L.altKpMilli * (v.alt - target) >= 1000 ==> c.vd > 0)
  {
    reveal ComputeCmd();
    var e := v.alt - AltTarget(r, s.altLock, L);
    if e < 0 { MulLeftMono(L.altKpMilli, e, -1); }
    if e > 0 { MulNonNeg(L.altKpMilli, e); }
  }

  // ---------------------------------------------------------------- the step
  // Braking lasts from brakeUntil - brakeTime to brakeUntil. The lower bound makes the window
  // finite even if the clock jumps backwards (otherwise braking could last for ever).
  predicate BrakeWindow(s: State, now: int, L: Limits) {
    s.brakeUntil - L.brakeTime <= now < s.brakeUntil
  }

  predicate ReengageDue(s: State, now: int, v: Vehicle, L: Limits) {
    L.allowReengage && !v.offboard && now - s.latchedAt >= L.reengageDelay
  }

  function Latch(s: State, now: int, why: Reason): (State, Out) {
    var s2 := s.(phase := Latched, reason := why, latchedAt := now);
    (s2, Out(Latched, None, why, None))
  }

  function StepBraking(s: State, now: int, v: Vehicle, L: Limits): (State, Out)
    requires s.phase == Braking
  {
    if !v.offboard then Latch(s, now, ModeChanged)
    else if !BrakeWindow(s, now, L) then Latch(s, now, BrakeDone)
    else (s, Out(Braking, Some(Command(0, 0, 0, s.yawLock)), s.reason, None))
  }

  function StepActive(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits): (State, Out)
    requires Valid(L) && s.phase == Active
  {
    if !v.offboard then Latch(s, now, ModeChanged)
    else if Steering(v, L) then Latch(s, now, PilotSticks)   // the pilot steers: go silent at once
    else
      var prob := Health(v, L);
      if prob.Some? then
        StepBraking(s.(phase := Braking, reason := Fault(prob.value), brakeUntil := now + L.brakeTime), now, v, L)
      else if req.None? || !Fresh(req.value, now, L) then
        StepBraking(s.(phase := Braking, reason := RequestStale, brakeUntil := now + L.brakeTime), now, v, L)
      else
        var s1 := s.(altLock := LockStep(s, now, v, L));       // throttle stick moves the held altitude
        var c := ComputeCmd(s1, now, v, req.value, L, s.yawLock);
        var s2 := s1.(reason := Forwarding, lastVn := c.vn, lastVe := c.ve, lastT := now, hasLast := true);
        (s2, Out(Active, Some(c), Forwarding, None))
  }

  // The state in which ACTIVE starts: heading and altitude locked to where the vehicle is now
  // (the altitude inside the band), accel history = the measured velocity.
  function Engaged(s: State, now: int, v: Vehicle, L: Limits): State
    requires Valid(L)
  {
    s.(phase := Active, reason := PilotEngaged, yawLock := v.yaw,
       lastVn := v.velN, lastVe := v.velE, lastT := now, hasLast := true,
       altLock := Clamp(v.alt, L.altMin, L.altMax))
  }

  // What the shadow command is computed from: no accel history, altitude as at a hand-over now.
  function ShadowState(s: State, v: Vehicle, L: Limits): State
    requires Valid(L)
  {
    s.(hasLast := false, altLock := Clamp(v.alt, L.altMin, L.altMax))
  }

  function StepStandby(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits): (State, Out)
    requires Valid(L) && s.phase == Standby
  {
    var prob := Health(v, L);
    if !v.offboard then
      if prob.Some? then
        (s.(reason := NotReady(prob.value)), Out(Standby, None, NotReady(prob.value), None))
      else
        // shadow = the request after the speed and fence limits only (no accel history), so the
        // same picture always shows the same arrow
        var shadow := if req.Some? && Fresh(req.value, now, L)
                      then Some(ComputeCmd(ShadowState(s, v, L), now, v, req.value, L, v.yaw)) else None;
        (s.(reason := Ready), Out(Standby, Some(Command(0, 0, 0, v.yaw)), Ready, shadow))
    else if prob.Some? then
      Latch(s, now, NoConsent(prob.value))    // OFFBOARD without our consent: stay out of it
    else if s.reason != Ready then
      // OFFBOARD was already on before we ever offered zero setpoints in STANDBY (supervisor
      // started or restarted mid-flight, or the vehicle was not ready one cycle ago): the pilot
      // did not hand over to THIS supervisor, so stay out until disarm (or re-engage).
      Latch(s, now, EngagedBeforeReady)
    else
      StepActive(Engaged(s, now, v, L), now, v, req, L)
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
        if ReengageDue(s1, now, v, L) then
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

  // ... and the other way round, with the reported problem being the real one. Without this,
  // a Health that always answered Some(PosInvalid) would pass every safety proof.
  lemma HealthExact(v: Vehicle, L: Limits)
    ensures Health(v, L).None? <==> Healthy(v, L)
    ensures Health(v, L) == Some(PosInvalid) <==> !TelemetryValid(v, L)
    ensures Health(v, L) == Some(NotInAir) ==> !v.inAir
    ensures Health(v, L) == Some(BatteryLow) ==> !BatteryOk(v, L)
    ensures Health(v, L) == Some(OutsideFence) ==> !InsideHardFence(v, L)
    ensures Health(v, L) == Some(AltitudeOutOfBand) ==>
              v.alt < L.altMin - L.altMargin || v.alt > L.altMax + L.altMargin
    ensures Health(v, L) == Some(StickStale) ==> L.requireSticks && !StickFresh(v, L)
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
        ComputeCmdSafe(s.(altLock := LockStep(s, now, v, L)), now, v, req.value, L, s.yawLock);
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
    if v.offboard && Health(v, L).None? && s.reason == Ready {
      StepActiveProps(Engaged(s, now, v, L), now, v, req, L);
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
        if ReengageDue(s1, now, v, L) {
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

  // No engage without STANDBY: a step that enters ACTIVE started from "STANDBY, ready". In
  // particular the very first step (Init) and the step after a disarm can never be ACTIVE.
  lemma ActiveOnlyAfterReady(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && s.phase != Active
    ensures Step(s, now, v, req, L).1.phase == Active ==> WasReady(s)
    ensures Step(s, now, v, req, L).1.phase == Braking && s.phase != Braking ==> WasReady(s)
  {}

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
    || (s.phase == Latched && !ReengageDue(s, now, v, L))
    || (s.phase == Active && (!v.offboard || Steering(v, L) || Health(v, L).Some?))
  }

  lemma ArbitrationSafetyWins(s: State, now: int, v: Vehicle, r1: Option<Request>, r2: Option<Request>, L: Limits)
    requires Valid(L) && SafetyOverride(s, now, v, L)
    ensures Step(s, now, v, r1, L) == Step(s, now, v, r2, L)
  {}

  // ================================================================ outcome table
  // The lemmas above say what Step never does. A Step that never sent anything (or always
  // latched) would satisfy all of them. The table below says what Step DOES, for every
  // combination of phase and inputs: the output and the complete next state (so no field can
  // be changed on the quiet). OutcomeTableComplete shows that no case is missing.
  predicate Waiting(s: State) { s.phase == Disarmed || s.phase == Standby }

  // The previous cycle ended in STANDBY with zero setpoints going out (case 3).
  predicate WasReady(s: State) { s.phase == Standby && s.reason == Ready }

  predicate FreshReq(req: Option<Request>, now: int, L: Limits) {
    req.Some? && Fresh(req.value, now, L)
  }

  // 1. No heartbeat: silent. ACTIVE/BRAKING latch, the other phases just wait.
  lemma OutLinkLost(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && !LinkFresh(v, L)
    ensures var (s2, o) := Step(s, now, v, req, L);
      var flying := s.phase == Active || s.phase == Braking;
      && o == Out(if flying then Latched else s.phase, None, HeartbeatLost, None)
      && s2 == if flying then s.(phase := Latched, reason := HeartbeatLost, latchedAt := now)
               else s.(reason := HeartbeatLost)
  {}

  // 2. Disarmed: silent, and the accel history is forgotten.
  lemma OutDisarmed(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && !v.armed
    ensures Step(s, now, v, req, L)
         == (s.(phase := Disarmed, reason := DisarmedNow, hasLast := false),
             Out(Disarmed, None, DisarmedNow, None))
  {}

  // 3. Armed, pilot flying, healthy: zero setpoints at the current heading (so that PX4 accepts
  //    OFFBOARD later) and, with a fresh request, the shadow command. The shadow obeys the same
  //    limits and never points away from the request.
  lemma OutStandbyReady(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && Waiting(s) && !v.offboard && Healthy(v, L)
    ensures var (s2, o) := Step(s, now, v, req, L);
      && s2 == s.(phase := Standby, reason := Ready)
      && o.phase == Standby && o.reason == Ready && o.cmd == Some(Command(0, 0, 0, v.yaw))
      && (o.shadow.Some? <==> FreshReq(req, now, L))
      && (o.shadow.Some? ==>
            var c := o.shadow.value; var r := req.value;
            && VelocityOk(c, L) && GeofenceOk(c, v, L) && AltitudeOk(c, v, L) && c.yaw == v.yaw
            && SameSign(c.vn, r.vn) && Abs(c.vn) <= Abs(r.vn)
            && SameSign(c.ve, r.ve) && Abs(c.ve) <= Abs(r.ve))
  {
    HealthExact(v, L);
    if FreshReq(req, now, L) {
      var s1 := if s.phase == Disarmed then s.(phase := Standby, reason := Armed) else s;
      ComputeCmdSafe(ShadowState(s1, v, L), now, v, req.value, L, v.yaw);
      ComputeCmdShape(ShadowState(s1, v, L), now, v, req.value, L, v.yaw);
    }
  }

  // 4. Armed, pilot flying, not healthy: silent, and the reason names the real problem.
  lemma OutStandbyNotReady(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && Waiting(s) && !v.offboard && !Healthy(v, L)
    ensures Health(v, L).Some?
    ensures var why := NotReady(Health(v, L).value);
      Step(s, now, v, req, L) == (s.(phase := Standby, reason := why), Out(Standby, None, why, None))
  {
    HealthExact(v, L);
  }

  // 5. OFFBOARD while not healthy: no consent, latched, silent.
  lemma OutNoConsent(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && Waiting(s) && v.offboard && !Healthy(v, L)
    ensures Health(v, L).Some?
    ensures var why := NoConsent(Health(v, L).value);
      Step(s, now, v, req, L)
        == (s.(phase := Latched, reason := why, latchedAt := now), Out(Latched, None, why, None))
  {
    HealthExact(v, L);
  }

  // 5b. OFFBOARD and healthy, but the previous cycle was not "STANDBY, ready": latched, silent.
  //     ACTIVE can only be entered from a cycle in which the pilot was flying and we were ready.
  lemma OutEngagedBeforeReady(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && Waiting(s) && v.offboard && Healthy(v, L)
    requires !WasReady(s)
    ensures Step(s, now, v, req, L).1 == Out(Latched, None, EngagedBeforeReady, None)
    ensures Step(s, now, v, req, L).0
         == s.(phase := Latched, reason := EngagedBeforeReady, latchedAt := now)
  {
    HealthExact(v, L);
  }

  // 6. The pilot engages OFFBOARD, healthy, fresh request: ACTIVE and forwarding at once. The
  //    altitude held is the altitude at this moment (inside the band), not a configured one.
  lemma OutEngage(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && WasReady(s) && v.offboard && Healthy(v, L)
    requires !Steering(v, L) && FreshReq(req, now, L)
    ensures var e := Engaged(s, now, v, L);
      var c := ComputeCmd(e, now, v, req.value, L, v.yaw);
      && e.altLock == Clamp(v.alt, L.altMin, L.altMax)
      && Step(s, now, v, req, L)
        == (e.(reason := Forwarding, lastVn := c.vn, lastVe := c.ve), Out(Active, Some(c), Forwarding, None))
  {
    HealthExact(v, L);
    LockStepProps(Engaged(s, now, v, L), now, v, L);
  }

  // 7. The pilot engages but there is no fresh request: brake (hold still), never guess.
  lemma OutEngageNoRequest(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && WasReady(s) && v.offboard && Healthy(v, L)
    requires !Steering(v, L) && !FreshReq(req, now, L)
    ensures Step(s, now, v, req, L)
         == (Engaged(s, now, v, L).(phase := Braking, reason := RequestStale, brakeUntil := now + L.brakeTime),
             Out(Braking, Some(Command(0, 0, 0, v.yaw)), RequestStale, None))
  {
    HealthExact(v, L);
  }

  // 7b. OFFBOARD switched on with roll / pitch / yaw deflected: the pilot is steering, stay out.
  lemma OutEngageSteering(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && WasReady(s) && v.offboard && Healthy(v, L)
    requires Steering(v, L)
    ensures Step(s, now, v, req, L)
         == (Engaged(s, now, v, L).(phase := Latched, reason := PilotSticks, latchedAt := now),
             Out(Latched, None, PilotSticks, None))
  {
    HealthExact(v, L);
  }

  // 8. ACTIVE, everything fine: the limited request goes out, heading stays locked, and in the
  //    state only the accel history and the held altitude (throttle stick, LockStepProps) change.
  lemma OutForward(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && s.phase == Active && v.offboard && Healthy(v, L)
    requires !Steering(v, L) && FreshReq(req, now, L)
    ensures var s1 := s.(altLock := LockStep(s, now, v, L));
      var c := ComputeCmd(s1, now, v, req.value, L, s.yawLock);
      Step(s, now, v, req, L)
        == (s1.(reason := Forwarding, lastVn := c.vn, lastVe := c.ve, lastT := now, hasLast := true),
            Out(Active, Some(c), Forwarding, None))
  {
    HealthExact(v, L);
  }

  // 9. ACTIVE, a fault or a stale request: zero velocity at the locked heading for brakeTime.
  //    A health fault is reported in preference to a stale request.
  lemma OutBrake(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && s.phase == Active && v.offboard
    requires !Steering(v, L) && !(Healthy(v, L) && FreshReq(req, now, L))
    ensures var why := if Health(v, L).Some? then Fault(Health(v, L).value) else RequestStale;
      Step(s, now, v, req, L)
        == (s.(phase := Braking, reason := why, brakeUntil := now + L.brakeTime),
            Out(Braking, Some(Command(0, 0, 0, s.yawLock)), why, None))
  {
    HealthExact(v, L);
  }

  // 9b. ACTIVE and the pilot moves roll / pitch / yaw: latched, silent at once (no braking
  //     phase: nothing of ours may fight the pilot). Whatever else is wrong does not matter.
  lemma OutPilotSteers(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && s.phase == Active && v.offboard
    requires Steering(v, L)
    ensures Step(s, now, v, req, L)
         == (s.(phase := Latched, reason := PilotSticks, latchedAt := now),
             Out(Latched, None, PilotSticks, None))
  {}

  // 10. The pilot leaves OFFBOARD while ACTIVE or BRAKING: latched, silent at once.
  lemma OutPilotTookOver(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && !v.offboard
    requires s.phase == Active || s.phase == Braking
    ensures Step(s, now, v, req, L)
         == (s.(phase := Latched, reason := ModeChanged, latchedAt := now),
             Out(Latched, None, ModeChanged, None))
  {}

  // 11. BRAKING inside its window: zero velocity, state untouched (brakeUntil is NOT extended).
  lemma OutBrakingHolds(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && s.phase == Braking && v.offboard
    requires BrakeWindow(s, now, L)
    ensures Step(s, now, v, req, L)
         == (s, Out(Braking, Some(Command(0, 0, 0, s.yawLock)), s.reason, None))
  {}

  // 12. BRAKING outside its window: latched, silent.
  lemma OutBrakingEnds(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && s.phase == Braking && v.offboard
    requires !BrakeWindow(s, now, L)
    ensures Step(s, now, v, req, L)
         == (s.(phase := Latched, reason := BrakeDone, latchedAt := now),
             Out(Latched, None, BrakeDone, None))
  {}

  // 13. LATCHED: silent, state untouched (latchedAt is not refreshed).
  lemma OutLatchedHolds(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && s.phase == Latched && !ReengageDue(s, now, v, L)
    ensures Step(s, now, v, req, L) == (s, Out(Latched, None, s.reason, None))
  {}

  // 14. LATCHED with re-engaging configured, pilot back in control, delay over: exactly a
  //     STANDBY step (cases 3 and 4; never straight to ACTIVE because OFFBOARD is off).
  lemma OutReengage(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && LinkFresh(v, L) && v.armed && s.phase == Latched && ReengageDue(s, now, v, L)
    ensures Step(s, now, v, req, L) == Step(s.(phase := Standby, reason := Reengage), now, v, req, L)
  {}

  // Every input falls under one of the 14 cases.
  lemma OutcomeTableComplete(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    ensures
      || !LinkFresh(v, L)                                                               // 1
      || (LinkFresh(v, L) && !v.armed)                                                  // 2
      || (LinkFresh(v, L) && v.armed && Waiting(s) && !v.offboard && Healthy(v, L))     // 3
      || (LinkFresh(v, L) && v.armed && Waiting(s) && !v.offboard && !Healthy(v, L))    // 4
      || (LinkFresh(v, L) && v.armed && Waiting(s) && v.offboard && !Healthy(v, L))     // 5
      || (LinkFresh(v, L) && v.armed && Waiting(s) && v.offboard && Healthy(v, L) && !WasReady(s))            // 5b
      || (LinkFresh(v, L) && v.armed && WasReady(s) && v.offboard && Healthy(v, L) && !Steering(v, L) && FreshReq(req, now, L))   // 6
      || (LinkFresh(v, L) && v.armed && WasReady(s) && v.offboard && Healthy(v, L) && !Steering(v, L) && !FreshReq(req, now, L))  // 7
      || (LinkFresh(v, L) && v.armed && WasReady(s) && v.offboard && Healthy(v, L) && Steering(v, L))                             // 7b
      || (LinkFresh(v, L) && v.armed && s.phase == Active && v.offboard && !Steering(v, L) && Healthy(v, L) && FreshReq(req, now, L))      // 8
      || (LinkFresh(v, L) && v.armed && s.phase == Active && v.offboard && !Steering(v, L) && !(Healthy(v, L) && FreshReq(req, now, L)))   // 9
      || (LinkFresh(v, L) && v.armed && s.phase == Active && v.offboard && Steering(v, L))                                                 // 9b
      || (LinkFresh(v, L) && v.armed && !v.offboard && (s.phase == Active || s.phase == Braking))                       // 10
      || (LinkFresh(v, L) && v.armed && s.phase == Braking && v.offboard && BrakeWindow(s, now, L))                     // 11
      || (LinkFresh(v, L) && v.armed && s.phase == Braking && v.offboard && !BrakeWindow(s, now, L))                    // 12
      || (LinkFresh(v, L) && v.armed && s.phase == Latched && !ReengageDue(s, now, v, L))                               // 13
      || (LinkFresh(v, L) && v.armed && s.phase == Latched && ReengageDue(s, now, v, L))                                // 14
  {}

  // Sending or silent is decided by the vehicle and the state alone, never by the requester.
  predicate Commands(s: State, now: int, v: Vehicle, L: Limits) {
    LinkFresh(v, L) && v.armed &&
    match s.phase
      case Disarmed => Healthy(v, L) && !v.offboard
      case Standby => Healthy(v, L) && (!v.offboard || (s.reason == Ready && !Steering(v, L)))
      case Active => v.offboard && !Steering(v, L)
      case Braking => v.offboard && BrakeWindow(s, now, L)
      case Latched => ReengageDue(s, now, v, L) && Healthy(v, L)
  }

  lemma CommandsExactly(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L)
    ensures Step(s, now, v, req, L).1.cmd.Some? <==> Commands(s, now, v, L)
  {
    HealthExact(v, L);
  }

  // Only ACTIVE ever moves the vehicle; every other command is "stand still".
  lemma MotionOnlyWhenActive(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L)
    ensures var o := Step(s, now, v, req, L).1;
      o.cmd.Some? && !IsZeroMotion(o.cmd.value) ==> o.phase == Active
  {
    StepProps(s, now, v, req, L);
  }

  // A step that ends in BRAKING is inside the brake window, and a step from BRAKING to BRAKING
  // changes nothing: the window cannot be pushed back.
  lemma EndsBraking(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits)
    requires Valid(L) && Step(s, now, v, req, L).0.phase == Braking
    ensures var s2 := Step(s, now, v, req, L).0;
      BrakeWindow(s2, now, L) && (s.phase == Braking ==> s2 == s)
  {}
}
