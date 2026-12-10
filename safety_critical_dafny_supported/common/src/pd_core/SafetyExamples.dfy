include "MathUtil.dfy"
include "SafetyConfig.dfy"
include "SafetyCore.dfy"
include "GnssGate.dfy"
include "Guidance.dfy"

// Tests written as proofs. Every assert below is derived from the SPECIFICATIONS (the lemmas),
// not from running the code: ComputeCmd is opaque here. If one of these stopped verifying, a
// specification would have become too weak to pin down what the code does on a concrete case
// (the "call Abs(3), assert v == 3" check). They also show that the preconditions used
// everywhere (Valid, GnssValid, ...) can be satisfied at all, so no proof is vacuous.
module SafetyExamples {
  import opened MathUtil
  import opened SafetyConfig
  import opened SafetyCore
  import opened GnssGate
  import opened Guidance

  // The indoor stage (flight_indoor/configs/stage.toml) in core units.
  ghost function Indoor(): Limits {
    Limits(300, 500, 300, 600, 1500, 1000, 2000, 400, -2500, 2500, -2500, 2500, 700,
           300, 500, 1500, 1500, 50, 50, false, 3000, true, 5000, false)
  }

  lemma IndoorIsValid()
    ensures Valid(Indoor()) && Problems(Indoor()) == []
  {
    ProblemsEmptyIffValid(Indoor());
  }

  lemma BadConfigIsNamed()
    ensures RequestTimeoutNotBelowBrake in Problems(Indoor().(brakeTime := 200))
    ensures FenceNorthTooNarrow in Problems(Indoor().(fenceMargin := 2500))
    ensures AltitudeFloorTooLow in Problems(Indoor().(altMin := 600))
  {
    ProblemsExact(Indoor().(brakeTime := 200), RequestTimeoutNotBelowBrake);
    ProblemsExact(Indoor().(fenceMargin := 2500), FenceNorthTooNarrow);
    ProblemsExact(Indoor().(altMin := 600), AltitudeFloorTooLow);
  }

  // Hovering at home, 1.5 m, heading 1571 mrad, battery 80 %.
  ghost function Hover(offboard: bool): Vehicle {
    Vehicle(100, 20, true, true, true, offboard, 0, 0, 1500, 0, 0, 1571, 80, 100, false, 0, 0, 100)
  }

  // ------------------------------------------------------------ the FSM, one whole flight
  lemma FlightScenario()
  {
    var L := Indoor();
    var pilot, auto := Hover(false), Hover(true);

    // 1. Armed, pilot flying: zero setpoints at the current heading, STANDBY.
    var (s1, o1) := Step(Init(), 1000, pilot, None, L);
    OutStandbyReady(Init(), 1000, pilot, None, L);
    assert o1 == Out(Standby, Some(Command(0, 0, 0, 1571)), Ready, None);

    // 2. Pilot switches to OFFBOARD, tracker asks for "stay": ACTIVE, exact hover command.
    var stay := Request(1040, 0, 0, None);
    var (s2, o2) := Step(s1, 1050, auto, Some(stay), L);
    OutEngage(s1, 1050, auto, Some(stay), L);
    var e := Engaged(s1, 1050, auto, L);
    ComputeCmdExact(e, 1050, auto, stay, L, 1571);
    ComputeCmdShape(e, 1050, auto, stay, L, 1571);
    ComputeCmdAltitude(e, 1050, auto, stay, L, 1571);
    assert o2 == Out(Active, Some(Command(0, 0, 0, 1571)), Forwarding, None);
    assert s2.yawLock == 1571 && s2.lastVn == 0 && s2.lastVe == 0 && s2.lastT == 1050 && s2.hasLast;
    assert s2.altLock == 1500;

    // 3. Ball to the north-west: a small request inside every limit goes out UNCHANGED.
    var go := Request(1090, 20, -10, None);
    var (s3, o3) := Step(s2, 1100, auto, Some(go), L);
    OutForward(s2, 1100, auto, Some(go), L);
    LockStepProps(s2, 1100, auto, L);
    var s2k := s2.(altLock := LockStep(s2, 1100, auto, L));
    assert s2k == s2;
    assert AccelStep(s2, 1100, L) == 25;
    ComputeCmdExact(s2, 1100, auto, go, L, 1571);
    ComputeCmdShape(s2, 1100, auto, go, L, 1571);
    ComputeCmdAltitude(s2, 1100, auto, go, L, 1571);
    assert o3 == Out(Active, Some(Command(20, -10, 0, 1571)), Forwarding, None);

    // 4. The tracker dies (last request now 400 ms old): zero velocity, BRAKING for 1.5 s.
    var (s4, o4) := Step(s3, 1490, auto, Some(go), L);
    OutBrake(s3, 1490, auto, Some(go), L);
    HealthExact(auto, L);
    assert o4 == Out(Braking, Some(Command(0, 0, 0, 1571)), RequestStale, None);
    assert s4.brakeUntil == 2990;

    // 5. The tracker comes back with a big request: ignored, still braking, state untouched.
    var back := Request(1990, 300, 0, None);
    var (s5, o5) := Step(s4, 2000, auto, Some(back), L);
    OutBrakingHolds(s4, 2000, auto, Some(back), L);
    assert o5.cmd == Some(Command(0, 0, 0, 1571)) && s5 == s4;

    // 6. Brake time over: LATCHED, silent.
    var (s6, o6) := Step(s5, 2990, auto, Some(back), L);
    OutBrakingEnds(s5, 2990, auto, Some(back), L);
    assert o6 == Out(Latched, None, BrakeDone, None) && s6.latchedAt == 2990;

    // 7. Much later, fresh requests, still OFFBOARD: stays LATCHED and silent.
    var (s7, o7) := Step(s6, 9000, auto, Some(Request(8990, 300, 0, None)), L);
    OutLatchedHolds(s6, 9000, auto, Some(Request(8990, 300, 0, None)), L);
    assert o7.cmd.None? && s7 == s6;

    // 8. Landed and disarmed: back to the start, accel history forgotten.
    var (s8, o8) := Step(s7, 20000, auto.(armed := false, inAir := false), None, L);
    OutDisarmed(s7, 20000, auto.(armed := false, inAir := false), None, L);
    assert o8 == Out(Disarmed, None, DisarmedNow, None) && !s8.hasLast;
  }

  // ------------------------------------------------------------ altitude: lock and throttle
  // Sticks in use (outdoor). Hand-over at 1.8 m: the vehicle stays at 1.8 m, it does not go to
  // a configured altitude. Throttle up moves the held altitude; roll/pitch/yaw hand back.
  lemma AltitudeScenario()
  {
    var L := Indoor().(requireSticks := true);
    var pilot := Hover(false).(alt := 1800);
    var auto := Hover(true).(alt := 1800);
    var stay := Request(1040, 0, 0, None);

    var (s1, o1) := Step(Init(), 1000, pilot, None, L);
    OutStandbyReady(Init(), 1000, pilot, None, L);

    // hand-over: altitude locked at 1.8 m, vertical command exactly zero
    var (s2, o2) := Step(s1, 1050, auto, Some(stay), L);
    OutEngage(s1, 1050, auto, Some(stay), L);
    var e := Engaged(s1, 1050, auto, L);
    assert e.altLock == 1800;
    ComputeCmdAltitude(e, 1050, auto, stay, L, 1571);
    assert o2.cmd.Some? && o2.cmd.value.vd == 0 && s2.altLock == 1800;

    // throttle centred (within the dead zone): the lock does not move
    var idle := auto.(stickZ := 150);
    LockStepProps(s2, 1100, idle, L);
    assert PilotClimb(idle, L) == 0 && LockStep(s2, 1100, idle, L) == 1800;

    // full throttle up for one 50 ms cycle: 300 mm/s * 50 ms = 15 mm higher, and a climb command
    var up := auto.(stickZ := 1000);
    PilotClimbProps(up, L);
    assert PilotClimb(up, L) == 300;
    assert LockStep(s2, 1100, up, L) == 1815;
    var (s3, o3) := Step(s2, 1100, up, Some(Request(1090, 0, 0, None)), L);
    OutForward(s2, 1100, up, Some(Request(1090, 0, 0, None)), L);
    ComputeCmdAltitude(s2.(altLock := 1815), 1100, up, Request(1090, 0, 0, None), L, 1571);
    assert s3.altLock == 1815 && o3.cmd.value.vd < 0;          // NED: negative = up

    // the lock never leaves the band, however long the stick is held
    var top := s3.(altLock := 2000, lastT := 1100);
    assert LockStep(top, 1150, up, L) == 2000;

    // roll stick moved 40 %: latched and silent in the same cycle
    var steer := auto.(stickMove := 400);
    OutPilotSteers(s3, 1150, steer, Some(Request(1140, 100, 0, None)), L);
    assert Step(s3, 1150, steer, Some(Request(1140, 100, 0, None)), L).1 == Out(Latched, None, PilotSticks, None);

    // stick reports stop arriving: a fault like any other (brake)
    var deaf := auto.(stickAge := 2000);
    HealthExact(deaf, L);
    assert Health(deaf, L) == Some(StickStale);
    OutBrake(s3, 1150, deaf, Some(Request(1140, 0, 0, None)), L);
    assert Step(s3, 1150, deaf, Some(Request(1140, 0, 0, None)), L).1.phase == Braking;
  }

  // ------------------------------------------------------------ what is refused
  lemma RefusalScenario()
  {
    var L := Indoor();
    var req := Some(Request(990, 100, 0, None));

    // OFFBOARD while outside the hard fence: no consent, latched, nothing sent.
    var out := Hover(true).(posN := 2600);
    OutNoConsent(Init(), 1000, out, req, L);
    assert Health(out, L) == Some(OutsideFence);
    assert Step(Init(), 1000, out, req, L).1 == Out(Latched, None, NoConsent(OutsideFence), None);

    // Supervisor (re)started while OFFBOARD is already on, everything healthy: it was never in
    // STANDBY with the pilot flying, so it stays out. Same right after arming in OFFBOARD.
    OutEngagedBeforeReady(Init(), 1000, Hover(true), req, L);
    assert Step(Init(), 1000, Hover(true), req, L).1 == Out(Latched, None, EngagedBeforeReady, None);
    // One cycle not ready (battery), next cycle healthy AND OFFBOARD: also refused.
    var nr := Step(Init(), 1000, Hover(false).(batteryPct := 40), req, L).0;
    OutStandbyNotReady(Init(), 1000, Hover(false).(batteryPct := 40), req, L);
    OutEngagedBeforeReady(nr, 1050, Hover(true), req, L);
    assert Step(nr, 1050, Hover(true), req, L).1.phase == Latched;

    // Pilot flying, battery at 40 % (limit 50 %): STANDBY, silent, reason says why.
    var low := Hover(false).(batteryPct := 40);
    OutStandbyNotReady(Init(), 1000, low, req, L);
    assert Step(Init(), 1000, low, req, L).1 == Out(Standby, None, NotReady(BatteryLow), None);

    // Indoors without a position estimate (manual-only): never ready, never a setpoint.
    var blind := Hover(false).(posAge := 1_000_000_000);
    OutStandbyNotReady(Init(), 1000, blind, req, L);
    HealthExact(blind, L);
    assert Step(Init(), 1000, blind, req, L).1 == Out(Standby, None, NotReady(PosInvalid), None);

    // Heartbeat 2 s old: silent whatever the phase.
    OutLinkLost(Init(), 1000, Hover(true).(heartbeatAge := 2000), req, L);
    assert Step(Init(), 1000, Hover(true).(heartbeatAge := 2000), req, L).1.cmd.None?;
  }

  // ------------------------------------------------------------ the geofence, in numbers
  // Hard fence +-2.5 m, margin 0.7 m -> soft fence at 1.8 m; braking at 0.5 m/s^2.
  lemma FenceExamples()
  {
    // 1 m from home, 0.3 m/s outward: 0.8 m of room, 0.09 m needed -> unchanged.
    FenceAxisExact(1000, 300, -2500, 2500, 700, 500);
    assert FenceAxis(1000, 300, -2500, 2500, 700, 500) == 300;
    // 50 mm before the soft fence: v^2 <= 2 * 500 * 50 -> 223 mm/s at most.
    IntSqrtIs(50000, 223);
    assert FenceAxis(1750, 300, -2500, 2500, 700, 500) == 223;
    // On or beyond the soft fence: outward is zero, inward is free.
    assert FenceAxis(1800, 300, -2500, 2500, 700, 500) == 0;
    assert FenceAxis(1900, 300, -2500, 2500, 700, 500) == 0;
    FenceAxisExact(1900, -300, -2500, 2500, 700, 500);
    assert FenceAxis(1900, -300, -2500, 2500, 700, 500) == -300;
    // Same on the low side.
    IntSqrtIs(50000, 223);
    assert FenceAxis(-1750, -300, -2500, 2500, 700, 500) == -223;
    // And 223 mm/s really stops before the soft fence: 1750 + 223^2 / 1000 = 1799.
    FenceStopsInside(1750, 223, -2500, 2500, 700, 500);
  }

  // ------------------------------------------------------------ YOLO centre -> direction
  // Rotated frame 480 x 640, hfov 0.85 rad -> focal 530 px; gain 0.5, max 0.3 m/s, keep zone 15 %.
  lemma GuideExamples()
  {
    var cam := Camera(480, 640, 530);
    var tun := Tuning(500, 300, 150);

    assert Guide(NoBall, 1500, cam, tun) == Move(0, 0);                 // no detection
    assert Guide(Ball(240, 320), 1500, cam, tun) == Move(0, 0);         // exact centre
    assert Guide(Ball(300, 380), 1500, cam, tun) == Move(0, 0);         // inside the keep zone
    assert Guide(Ball(900, 320), 1500, cam, tun) == Move(0, 0);         // outside the picture
    assert Guide(Ball(340, 320), 0, cam, tun) == Move(0, 0);            // no altitude

    // 100 px right of centre at 1.5 m: 0.283 m on the ground, x 0.5 -> 141 mm/s to the right.
    var right := Ball(340, 320);
    assert Axis(OffX2(right, cam), 1500, cam, tun) == 141;
    assert Axis(-OffY2(right, cam), 1500, cam, tun) == 0;
    GuideExact(right, 1500, cam, tun);
    assert Guide(right, 1500, cam, tun) == Move(0, 141);

    // 100 px left: the mirror image.
    var left := Ball(140, 320);
    assert Axis(OffX2(left, cam), 1500, cam, tun) == -141;
    assert Axis(-OffY2(left, cam), 1500, cam, tun) == 0;
    GuideExact(left, 1500, cam, tun);
    assert Guide(left, 1500, cam, tun) == Move(0, -141);

    // 150 px above the centre (towards the nose): forward.
    var ahead := Ball(240, 170);
    assert Axis(-OffY2(ahead, cam), 1500, cam, tun) == 212;
    assert Axis(OffX2(ahead, cam), 1500, cam, tun) == 0;
    GuideExact(ahead, 1500, cam, tun);
    assert Guide(ahead, 1500, cam, tun) == Move(212, 0);

    // Far corner: limited to 0.3 m/s, still towards the ball (forward and left), not zero.
    var corner := Ball(0, 0);
    GuideDirection(corner, 1500, cam, tun);
    assert Visible(OffX2(corner, cam), 1500, cam, tun);
    GuideMoves(corner, 1500, cam, tun);
    var m := Guide(corner, 1500, cam, tun);
    assert m.forward >= 0 && m.right <= 0 && m != Move(0, 0);
    assert m.forward * m.forward + m.right * m.right <= 90000;
  }

  // ------------------------------------------------------------ GNSS gate
  lemma GnssExamples()
  {
    var G := GnssLimits(true, 3, 8, 2000, 4000, 1000);
    assert GnssValid(G) && GnssProblems(G) == [];
    assert GnssOk(Gnss(3, 12, 800, 1200, 100), G);         // normal 3D fix
    assert !GnssOk(Gnss(3, 6, 800, 1200, 100), G);         // too few satellites
    assert !GnssOk(Gnss(2, 12, 800, 1200, 100), G);        // 2D only
    assert !GnssOk(Gnss(3, 12, 800, 1200, 5000), G);       // stale
    assert !GnssOk(NoFix(), G);
  }
}
