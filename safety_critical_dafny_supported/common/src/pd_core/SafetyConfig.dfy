include "MathUtil.dfy"

// Supervisor limits and the proof that a configuration is free of contradictions.
module SafetyConfig {
  import opened MathUtil

  // Units: mm, mm/s, mm/s^2, ms, percent. requireBattery: unknown/stale battery data -> brake.
  // altKpMilli: altitude gain in 1/1000 s^-1.
  datatype Limits = Limits(
    maxXySpeed: int, maxXyAccel: int, maxZSpeed: int, altKpMilli: int,
    altTarget: int, altMin: int, altMax: int, altMargin: int,
    fenceNLo: int, fenceNHi: int, fenceELo: int, fenceEHi: int, fenceMargin: int,
    requestTimeout: int, telemetryTimeout: int, heartbeatTimeout: int, brakeTime: int,
    periodMs: int, minBatteryPct: int, allowReengage: bool, reengageDelay: int,
    requireBattery: bool, batteryTimeout: int,
    requireSticks: bool)     // the pilot's sticks are read: throttle moves the held altitude,
                             // roll/pitch/yaw hand the vehicle back; stale stick data = fault

  datatype Problem =
    | SpeedNotPositive | AccelNotPositive | ZSpeedNotPositive | GainNotPositive
    | AltitudeOrder | AltitudeFloorTooLow | MarginNegative
    | FenceNorthNoHome | FenceEastNoHome | FenceNorthTooNarrow | FenceEastTooNarrow
    | TimeoutNotPositive | RequestTimeoutNotBelowBrake | PeriodTooLong
    | BatteryOutOfRange | ReengageDelayNegative | BatteryTimeoutNotPositive

  const MIN_FLOOR_MM: int := 300   // alt_min - alt_margin must stay above 0.3 m

  predicate Valid(L: Limits) {
    && L.maxXySpeed > 0 && L.maxXyAccel > 0 && L.maxZSpeed > 0 && L.altKpMilli > 0
    && L.altMin < L.altTarget < L.altMax
    && L.altMargin >= 0 && L.fenceMargin >= 0
    && L.altMin - L.altMargin > MIN_FLOOR_MM
    && L.fenceNLo < 0 < L.fenceNHi && L.fenceELo < 0 < L.fenceEHi
    && Min(-L.fenceNLo, L.fenceNHi) > L.fenceMargin
    && Min(-L.fenceELo, L.fenceEHi) > L.fenceMargin
    && L.requestTimeout > 0 && L.telemetryTimeout > 0 && L.heartbeatTimeout > 0
    && L.brakeTime > 0 && L.periodMs > 0
    && L.requestTimeout < L.brakeTime
    && 2 * L.periodMs <= L.requestTimeout
    && 0 <= L.minBatteryPct <= 100
    && L.reengageDelay >= 0
    && L.batteryTimeout > 0
  }

  function Check(ok: bool, p: Problem): seq<Problem> { if ok then [] else [p] }

  // Every violated rule, in a fixed order (empty exactly when Valid).
  function Problems(L: Limits): seq<Problem> {
    Check(L.maxXySpeed > 0, SpeedNotPositive)
    + Check(L.maxXyAccel > 0, AccelNotPositive)
    + Check(L.maxZSpeed > 0, ZSpeedNotPositive)
    + Check(L.altKpMilli > 0, GainNotPositive)
    + Check(L.altMin < L.altTarget < L.altMax, AltitudeOrder)
    + Check(L.altMargin >= 0 && L.fenceMargin >= 0, MarginNegative)
    + Check(L.altMin - L.altMargin > MIN_FLOOR_MM, AltitudeFloorTooLow)
    + Check(L.fenceNLo < 0 < L.fenceNHi, FenceNorthNoHome)
    + Check(L.fenceELo < 0 < L.fenceEHi, FenceEastNoHome)
    + Check(Min(-L.fenceNLo, L.fenceNHi) > L.fenceMargin, FenceNorthTooNarrow)
    + Check(Min(-L.fenceELo, L.fenceEHi) > L.fenceMargin, FenceEastTooNarrow)
    + Check(L.requestTimeout > 0 && L.telemetryTimeout > 0 && L.heartbeatTimeout > 0
            && L.brakeTime > 0 && L.periodMs > 0, TimeoutNotPositive)
    + Check(L.requestTimeout < L.brakeTime, RequestTimeoutNotBelowBrake)
    + Check(2 * L.periodMs <= L.requestTimeout, PeriodTooLong)
    + Check(0 <= L.minBatteryPct <= 100, BatteryOutOfRange)
    + Check(L.reengageDelay >= 0, ReengageDelayNegative)
    + Check(L.batteryTimeout > 0, BatteryTimeoutNotPositive)
  }

  lemma ProblemsEmptyIffValid(L: Limits)
    ensures |Problems(L)| == 0 <==> Valid(L)
  {}

  // The rule behind each name, written out a second time (independent of Problems).
  predicate Broken(L: Limits, p: Problem) {
    match p
      case SpeedNotPositive => L.maxXySpeed <= 0
      case AccelNotPositive => L.maxXyAccel <= 0
      case ZSpeedNotPositive => L.maxZSpeed <= 0
      case GainNotPositive => L.altKpMilli <= 0
      case AltitudeOrder => !(L.altMin < L.altTarget < L.altMax)
      case MarginNegative => L.altMargin < 0 || L.fenceMargin < 0
      case AltitudeFloorTooLow => L.altMin - L.altMargin <= MIN_FLOOR_MM
      case FenceNorthNoHome => !(L.fenceNLo < 0 < L.fenceNHi)
      case FenceEastNoHome => !(L.fenceELo < 0 < L.fenceEHi)
      case FenceNorthTooNarrow => Min(-L.fenceNLo, L.fenceNHi) <= L.fenceMargin
      case FenceEastTooNarrow => Min(-L.fenceELo, L.fenceEHi) <= L.fenceMargin
      case TimeoutNotPositive => L.requestTimeout <= 0 || L.telemetryTimeout <= 0
                                 || L.heartbeatTimeout <= 0 || L.brakeTime <= 0 || L.periodMs <= 0
      case RequestTimeoutNotBelowBrake => L.requestTimeout >= L.brakeTime
      case PeriodTooLong => 2 * L.periodMs > L.requestTimeout
      case BatteryOutOfRange => !(0 <= L.minBatteryPct <= 100)
      case ReengageDelayNegative => L.reengageDelay < 0
      case BatteryTimeoutNotPositive => L.batteryTimeout <= 0
  }

  lemma InCheck(ok: bool, p: Problem, q: Problem)
    ensures q in Check(ok, p) <==> !ok && q == p
  {}

  // Each name is reported exactly when its own rule is broken (not just "something is wrong",
  // and never under another rule's name).
  lemma ProblemsExact(L: Limits, q: Problem)
    ensures q in Problems(L) <==> Broken(L, q)
  {
    InCheck(L.maxXySpeed > 0, SpeedNotPositive, q);
    InCheck(L.maxXyAccel > 0, AccelNotPositive, q);
    InCheck(L.maxZSpeed > 0, ZSpeedNotPositive, q);
    InCheck(L.altKpMilli > 0, GainNotPositive, q);
    InCheck(L.altMin < L.altTarget < L.altMax, AltitudeOrder, q);
    InCheck(L.altMargin >= 0 && L.fenceMargin >= 0, MarginNegative, q);
    InCheck(L.altMin - L.altMargin > MIN_FLOOR_MM, AltitudeFloorTooLow, q);
    InCheck(L.fenceNLo < 0 < L.fenceNHi, FenceNorthNoHome, q);
    InCheck(L.fenceELo < 0 < L.fenceEHi, FenceEastNoHome, q);
    InCheck(Min(-L.fenceNLo, L.fenceNHi) > L.fenceMargin, FenceNorthTooNarrow, q);
    InCheck(Min(-L.fenceELo, L.fenceEHi) > L.fenceMargin, FenceEastTooNarrow, q);
    InCheck(L.requestTimeout > 0 && L.telemetryTimeout > 0 && L.heartbeatTimeout > 0
            && L.brakeTime > 0 && L.periodMs > 0, TimeoutNotPositive, q);
    InCheck(L.requestTimeout < L.brakeTime, RequestTimeoutNotBelowBrake, q);
    InCheck(2 * L.periodMs <= L.requestTimeout, PeriodTooLong, q);
    InCheck(0 <= L.minBatteryPct <= 100, BatteryOutOfRange, q);
    InCheck(L.reengageDelay >= 0, ReengageDelayNegative, q);
    InCheck(L.batteryTimeout > 0, BatteryTimeoutNotPositive, q);
  }

  // What a valid configuration guarantees (used by the supervisor proofs).
  lemma ValidFacts(L: Limits)
    requires Valid(L)
    ensures L.fenceNLo + L.fenceMargin < 0 < L.fenceNHi - L.fenceMargin
    ensures L.fenceELo + L.fenceMargin < 0 < L.fenceEHi - L.fenceMargin
    ensures 0 < L.altMin - L.altMargin && L.altMin <= L.altMax
  {}

  // Supervisor envelope strictly inside PX4's own limits (outer shell).
  // gfHor / gfVer: GF_MAX_HOR_DIST / GF_MAX_VER_DIST in mm (<= 0: PX4 fence disabled).
  // px4MaxXy: MPC_XY_VEL_MAX in mm/s.
  predicate NestedInPx4(L: Limits, gfHor: int, gfVer: int, px4MaxXy: int) {
    var cn := Max(-L.fenceNLo, L.fenceNHi);
    var ce := Max(-L.fenceELo, L.fenceEHi);
    && gfHor > 0 && cn * cn + ce * ce < gfHor * gfHor
    && gfVer > 0 && L.altMax + L.altMargin < gfVer
    && L.maxXySpeed < px4MaxXy
  }

  // If nested, every point of the supervisor's hard fence lies inside PX4's circle.
  lemma NestedFenceInsideCircle(L: Limits, gfHor: int, gfVer: int, px4MaxXy: int, n: int, e: int)
    requires Valid(L) && NestedInPx4(L, gfHor, gfVer, px4MaxXy)
    requires L.fenceNLo <= n <= L.fenceNHi && L.fenceELo <= e <= L.fenceEHi
    ensures n * n + e * e < gfHor * gfHor
  {
    var cn := Max(-L.fenceNLo, L.fenceNHi);
    var ce := Max(-L.fenceELo, L.fenceEHi);
    SquareMonoAbs(n, cn);
    SquareMonoAbs(e, ce);
  }
}
