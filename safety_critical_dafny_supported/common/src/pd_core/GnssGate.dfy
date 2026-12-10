include "MathUtil.dfy"
include "SafetyConfig.dfy"
include "SafetyCore.dfy"
include "SafetyTrace.dfy"

// GNSS quality gate in front of SafetyCore.Step (outdoor stages).
//
// PX4's EKF keeps publishing LOCAL_POSITION_NED for a while after GPS degrades (dead
// reckoning), so "position is fresh" alone does not mean "position is good". This module adds,
// independently of the EKF, the raw receiver quality of the latest GPS_RAW_INT: when GNSS is
// required, ACTIVE is impossible unless the latest fix is a fresh 3D (or better) fix with
// enough satellites and small enough reported accuracies.
//
// StepG only WEAKENS the vehicle's "position usable" flag (homeKnown) and calls the unchanged
// Step, so every SafetyCore property (speed, fence, altitude, latch, transitions, Active =>
// healthy) still holds, now with respect to the raw vehicle as well.
module GnssGate {
  import opened MathUtil
  import opened SafetyConfig
  import opened SafetyCore
  import opened SafetyTrace

  // Latest receiver solution as the shell decoded it from GPS_RAW_INT.
  // fixType: 0 no GPS, 1 no fix, 2 2D, 3 3D, 4 DGPS, 5 RTK float, 6 RTK fixed, 7 static, 8 PPP.
  // hAcc / vAcc: reported accuracy in mm (huge = unknown). age: ms since the message.
  datatype Gnss = Gnss(fixType: int, numSv: int, hAcc: int, vAcc: int, age: int)

  datatype GnssLimits = GnssLimits(
    required: bool,          // false: GNSS not used (indoor: optical flow)
    minFixType: int,         // 3 = 3D
    minSv: int,
    maxHAcc: int,            // mm
    maxVAcc: int,            // mm
    maxAge: int)             // ms

  // No receiver data: everything invalid. The shell sends this when nothing was decoded.
  function NoFix(): Gnss { Gnss(0, 0, 1_000_000_000, 1_000_000_000, 1_000_000_000) }

  datatype GnssProblem = FixTypeRange | TooFewSatellites | AccuracyNotPositive | AgeNotPositive

  function CheckG(ok: bool, p: GnssProblem): seq<GnssProblem> { if ok then [] else [p] }

  function GnssProblems(G: GnssLimits): seq<GnssProblem> {
    CheckG(3 <= G.minFixType <= 6, FixTypeRange)
    + CheckG(G.minSv >= 4, TooFewSatellites)
    + CheckG(G.maxHAcc > 0 && G.maxVAcc > 0, AccuracyNotPositive)
    + CheckG(G.maxAge > 0, AgeNotPositive)
  }

  predicate GnssValid(G: GnssLimits) {
    3 <= G.minFixType <= 6 && G.minSv >= 4 && G.maxHAcc > 0 && G.maxVAcc > 0 && G.maxAge > 0
  }

  lemma GnssProblemsEmptyIffValid(G: GnssLimits)
    ensures |GnssProblems(G)| == 0 <==> GnssValid(G)
  {}

  // fixType 7 (static) is not a navigation solution; 8 (PPP) is excluded to keep the rule simple.
  predicate GnssOk(g: Gnss, G: GnssLimits) {
    && G.minFixType <= g.fixType <= 6
    && g.numSv >= G.minSv
    && 0 <= g.hAcc <= G.maxHAcc
    && 0 <= g.vAcc <= G.maxVAcc
    && 0 <= g.age <= G.maxAge
  }

  // The same rule written out again for the proofs (independent of GnssOk, so a check dropped
  // from GnssOk breaks the proof instead of silently weakening it).
  predicate GoodFix(g: Gnss, G: GnssLimits) {
    && 3 <= G.minFixType <= g.fixType && g.fixType <= 6
    && g.numSv >= G.minSv
    && g.hAcc <= G.maxHAcc && g.vAcc <= G.maxVAcc
    && 0 <= g.age <= G.maxAge
  }

  lemma OkIsGood(g: Gnss, G: GnssLimits)
    requires GnssValid(G) && GnssOk(g, G)
    ensures GoodFix(g, G)
  {}

  // ... and the other way round: every good fix is accepted. Without this a GnssOk that always
  // said "no" would pass (it would only ground the aircraft for ever).
  lemma GoodIsOk(g: Gnss, G: GnssLimits)
    requires GoodFix(g, G) && g.hAcc >= 0 && g.vAcc >= 0
    ensures GnssOk(g, G)
  {}

  lemma NoFixIsBad(G: GnssLimits)
    requires GnssValid(G)
    ensures !GnssOk(NoFix(), G)
  {}

  predicate GnssBroken(G: GnssLimits, p: GnssProblem) {
    match p
      case FixTypeRange => !(3 <= G.minFixType <= 6)
      case TooFewSatellites => G.minSv < 4
      case AccuracyNotPositive => G.maxHAcc <= 0 || G.maxVAcc <= 0
      case AgeNotPositive => G.maxAge <= 0
  }

  lemma GnssProblemsExact(G: GnssLimits, q: GnssProblem)
    ensures q in GnssProblems(G) <==> GnssBroken(G, q)
  {}

  function Gated(v: Vehicle, g: Gnss, G: GnssLimits): Vehicle {
    if G.required then v.(homeKnown := v.homeKnown && GnssOk(g, G)) else v
  }

  function StepG(s: State, now: int, v: Vehicle, g: Gnss, req: Option<Request>, L: Limits, G: GnssLimits): (State, Out)
    requires Valid(L)
  {
    Step(s, now, Gated(v, g, G), req, L)
  }

  // ---------------------------------------------------------------- proofs
  lemma GatedOnlyWeakens(v: Vehicle, g: Gnss, G: GnssLimits, L: Limits)
    ensures var w := Gated(v, g, G);
      && w == v.(homeKnown := w.homeKnown) && (w.homeKnown ==> v.homeKnown)   // nothing else changes
      && (TelemetryValid(w, L) ==> TelemetryValid(v, L))
      && (ActiveHealthy(w, L) ==> ActiveHealthy(v, L))
  {}

  // What holds for the gated vehicle holds for the real one.
  lemma SafeOutGated(o: Out, v: Vehicle, g: Gnss, G: GnssLimits, L: Limits)
    requires SafeOut(o, Gated(v, g, G), L)
    ensures SafeOut(o, v, L)
  {
    GatedOnlyWeakens(v, g, G, L);
  }

  lemma StepGProps(s: State, now: int, v: Vehicle, g: Gnss, req: Option<Request>, L: Limits, G: GnssLimits)
    requires Valid(L) && GnssValid(G)
    ensures var (s2, o) := StepG(s, now, v, g, req, L, G);
      && SafeOut(o, v, L)
      && o.phase == s2.phase
      && Allowed(s.phase, s2.phase, L)
      && (o.phase == Active && o.cmd.Some? ==> req.Some? && Fresh(req.value, now, L))
      && (o.phase == Active ==> ActiveHealthy(v, L))
      && (G.required && o.phase == Active ==> GoodFix(g, G))
  {
    var w := Gated(v, g, G);
    if G.required && GnssOk(g, G) { OkIsGood(g, G); }
    StepProps(s, now, w, req, L);
    var o := Step(s, now, w, req, L).1;
    SafeOutGated(o, v, g, G, L);
    GatedOnlyWeakens(v, g, G, L);
  }

  // A degraded fix while ACTIVE brakes (never keeps forwarding).
  lemma FixLossLeavesActive(s: State, now: int, v: Vehicle, g: Gnss, req: Option<Request>, L: Limits, G: GnssLimits)
    requires Valid(L) && GnssValid(G) && G.required && !GnssOk(g, G) && s.phase == Active
    ensures StepG(s, now, v, g, req, L, G).1.phase != Active
  {
    StepGProps(s, now, v, g, req, L, G);
  }

  lemma NoFixNeverActive(s: State, now: int, v: Vehicle, req: Option<Request>, L: Limits, G: GnssLimits)
    requires Valid(L) && GnssValid(G) && G.required
    ensures StepG(s, now, v, NoFix(), req, L, G).1.phase != Active
  {
    StepGProps(s, now, v, NoFix(), req, L, G);
  }

  // The gate is transparent for a good fix: it never blocks or changes a healthy flight.
  lemma GoodFixIsStep(s: State, now: int, v: Vehicle, g: Gnss, req: Option<Request>, L: Limits, G: GnssLimits)
    requires Valid(L) && GnssOk(g, G)
    ensures StepG(s, now, v, g, req, L, G) == Step(s, now, v, req, L)
  {
    assert Gated(v, g, G) == v;
  }

  // A bad fix makes the vehicle not healthy, so every row of the outcome table that needs
  // Healthy (ready, engage, forward) is out of reach.
  lemma BadFixNotHealthy(v: Vehicle, g: Gnss, G: GnssLimits, L: Limits)
    requires G.required && !GnssOk(g, G)
    ensures !Healthy(Gated(v, g, G), L)
  {}

  lemma NotRequiredIsStep(s: State, now: int, v: Vehicle, g: Gnss, req: Option<Request>, L: Limits, G: GnssLimits)
    requires Valid(L) && !G.required
    ensures StepG(s, now, v, g, req, L, G) == Step(s, now, v, req, L)
  {}

  // ---------------------------------------------------------------- loop invariant
  // The supervisor loop with the gate is SafetyTrace.Run over the gated inputs; the lemma below
  // states the per-cycle guarantees with respect to the RAW inputs.
  datatype InputG = InputG(now: int, v: Vehicle, g: Gnss, req: Option<Request>)

  function Lift(ins: seq<InputG>, G: GnssLimits): seq<Input>
    ensures |Lift(ins, G)| == |ins|
    decreases |ins|
  {
    if |ins| == 0 then []
    else [Input(ins[0].now, Gated(ins[0].v, ins[0].g, G), ins[0].req)] + Lift(ins[1..], G)
  }

  lemma LiftAt(ins: seq<InputG>, G: GnssLimits, k: nat)
    requires k < |ins|
    ensures Lift(ins, G)[k] == Input(ins[k].now, Gated(ins[k].v, ins[k].g, G), ins[k].req)
    decreases k
  {
    if k > 0 { LiftAt(ins[1..], G, k - 1); }
  }

  lemma RunGSafe(s: State, ins: seq<InputG>, L: Limits, G: GnssLimits, k: nat)
    requires Valid(L) && GnssValid(G) && k < |ins|
    ensures var (s2, o) := Run(s, Lift(ins, G), L)[k];
      && SafeOut(o, ins[k].v, L)
      && (o.phase == Active ==> ActiveHealthy(ins[k].v, L))
      && (G.required && o.phase == Active ==> GoodFix(ins[k].g, G))
  {
    LiftAt(ins, G, k);
    if G.required && GnssOk(ins[k].g, G) { OkIsGood(ins[k].g, G); }
    RunSafe(s, Lift(ins, G), L, k);
    var o := Run(s, Lift(ins, G), L)[k].1;
    SafeOutGated(o, ins[k].v, ins[k].g, G, L);
    GatedOnlyWeakens(ins[k].v, ins[k].g, G, L);
  }
}
