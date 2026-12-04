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
    requireBattery: bool, batteryTimeout: int)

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
