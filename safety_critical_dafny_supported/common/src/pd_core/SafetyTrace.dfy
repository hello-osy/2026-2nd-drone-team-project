include "SafetyConfig.dfy"
include "SafetyCore.dfy"

// Loop invariant: the supervisor loop is "read inputs, Step, send". Run models that loop over
// ANY sequence of inputs (any timing, any telemetry, any requests) and the lemmas below hold
// for every cycle of every possible run.
module SafetyTrace {
  import opened SafetyConfig
  import opened SafetyCore

  datatype Input = Input(now: int, v: Vehicle, req: Option<Request>)

  // States and outputs after each cycle, starting from state s.
  function Run(s: State, ins: seq<Input>, L: Limits): seq<(State, Out)>
    requires Valid(L)
    ensures |Run(s, ins, L)| == |ins|
    decreases |ins|
  {
    if |ins| == 0 then []
    else
      var r := Step(s, ins[0].now, ins[0].v, ins[0].req, L);
      [r] + Run(r.0, ins[1..], L)
  }

  // State before cycle k.
  function Before(s: State, ins: seq<Input>, L: Limits, k: nat): State
    requires Valid(L) && k < |ins|
  {
    if k == 0 then s else Run(s, ins, L)[k - 1].0
  }

  lemma RunStep(s: State, ins: seq<Input>, L: Limits, k: nat)
    requires Valid(L) && k < |ins|
    ensures Run(s, ins, L)[k] == Step(Before(s, ins, L, k), ins[k].now, ins[k].v, ins[k].req, L)
    decreases k
  {
    if k > 0 {
      var r := Step(s, ins[0].now, ins[0].v, ins[0].req, L);
      RunStep(r.0, ins[1..], L, k - 1);
      if k - 1 > 0 { assert Run(s, ins, L)[k - 1] == Run(r.0, ins[1..], L)[k - 2]; }
    }
  }

  // Every cycle: velocity/geofence/altitude/telemetry/freshness hold, ACTIVE only while
  // healthy, and only allowed phase transitions happen.
  lemma RunSafe(s: State, ins: seq<Input>, L: Limits, k: nat)
    requires Valid(L) && k < |ins|
    ensures var (s2, o) := Run(s, ins, L)[k];
      && SafeOut(o, ins[k].v, L)
      && Allowed(Before(s, ins, L, k).phase, s2.phase, L)
      && (o.phase == Active && o.cmd.Some? ==> ins[k].req.Some? && Fresh(ins[k].req.value, ins[k].now, L))
      && (o.phase == Active ==> ActiveHealthy(ins[k].v, L))
  {
    RunStep(s, ins, L, k);
    StepProps(Before(s, ins, L, k), ins[k].now, ins[k].v, ins[k].req, L);
  }

  // Emergency latch over a whole run: once LATCHED (re-engage not configured), every later
  // cycle stays LATCHED and sends nothing as long as the vehicle stays armed.
  lemma RunLatchHolds(s: State, ins: seq<Input>, L: Limits, i: nat, j: nat)
    requires Valid(L) && !L.allowReengage && i < j < |ins|
    requires Run(s, ins, L)[i].0.phase == Latched
    requires forall k :: i < k <= j ==> ins[k].v.armed
    ensures Run(s, ins, L)[j].0.phase == Latched && Run(s, ins, L)[j].1.cmd.None?
    decreases j - i
  {
    if j > i + 1 { RunLatchHolds(s, ins, L, i, j - 1); }
    RunStep(s, ins, L, j);
    LatchIsSticky(Before(s, ins, L, j), ins[j].now, ins[j].v, ins[j].req, L);
  }

  // Braking ends. However long a run stays in BRAKING (cycles i..j), brakeUntil is the one set
  // on entry and every one of those cycles lies inside the same brakeTime-wide window, so the
  // clock cannot advance by brakeTime (or jump back by it) without leaving BRAKING.
  lemma RunBrakingBounded(s: State, ins: seq<Input>, L: Limits, i: nat, j: nat)
    requires Valid(L) && i <= j < |ins|
    requires forall k :: i <= k <= j ==> Run(s, ins, L)[k].0.phase == Braking
    ensures Run(s, ins, L)[j].0.brakeUntil == Run(s, ins, L)[i].0.brakeUntil
    ensures BrakeWindow(Run(s, ins, L)[j].0, ins[j].now, L)
    ensures -L.brakeTime < ins[j].now - ins[i].now < L.brakeTime
    decreases j - i
  {
    RunStep(s, ins, L, i);
    EndsBraking(Before(s, ins, L, i), ins[i].now, ins[i].v, ins[i].req, L);
    if j > i {
      RunBrakingBounded(s, ins, L, i, j - 1);
      RunStep(s, ins, L, j);
      EndsBraking(Before(s, ins, L, j), ins[j].now, ins[j].v, ins[j].req, L);
    }
  }

  // The same over a whole run for the requester: while a safety condition holds in every
  // cycle, two runs that differ only in the requests are identical.
  lemma RunArbitration(s: State, a: seq<Input>, b: seq<Input>, L: Limits)
    requires Valid(L) && |a| == |b|
    requires forall k :: 0 <= k < |a| ==> a[k].now == b[k].now && a[k].v == b[k].v
    requires forall k: nat :: k < |a| ==> SafetyOverride(Before(s, a, L, k), a[k].now, a[k].v, L)
    ensures Run(s, a, L) == Run(s, b, L)
    decreases |a|
  {
    if |a| > 0 {
      assert SafetyOverride(Before(s, a, L, 0), a[0].now, a[0].v, L);
      ArbitrationSafetyWins(s, a[0].now, a[0].v, a[0].req, b[0].req, L);
      var r := Step(s, a[0].now, a[0].v, a[0].req, L);
      forall k: nat | k < |a[1..]|
        ensures SafetyOverride(Before(r.0, a[1..], L, k), a[1..][k].now, a[1..][k].v, L)
      {
        assert SafetyOverride(Before(s, a, L, k + 1), a[k + 1].now, a[k + 1].v, L);
        if k > 0 { assert Run(s, a, L)[k] == Run(r.0, a[1..], L)[k - 1]; }
      }
      RunArbitration(r.0, a[1..], b[1..], L);
    }
  }
}
