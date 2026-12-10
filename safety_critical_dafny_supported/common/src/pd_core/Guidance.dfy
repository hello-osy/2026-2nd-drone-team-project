include "MathUtil.dfy"

// Ball position in the down-camera image -> horizontal velocity request in the body frame.
//
// Convention (after the tracker rotated the frame, [tracker].rotation_deg): image top = nose,
// image right = right side. So a ball right of the centre asks for "right", a ball above the
// centre asks for "forward". The supervisor (SafetyCore) still limits whatever comes out of
// here; this module is about asking for the RIGHT thing: correct direction, zero when there is
// nothing trustworthy to follow, never more than the tuned speed.
//
// Units: pixels, mm, mm/s. The hand-written shell (pd_tracker/control.py) only converts units
// and computes focalPx = width / (2 tan(hfov / 2)).
module Guidance {
  import opened MathUtil

  datatype Camera = Camera(width: int, height: int, focalPx: int)

  // gainMilli: 1/1000 s^-1 (speed per metre of ground error).
  // deadZoneMilli: half-size of the central keep zone in 1/1000 of the frame (150 = central 30 %).
  datatype Tuning = Tuning(gainMilli: int, maxSpeed: int, deadZoneMilli: int)

  datatype Detection = NoBall | Ball(cx: int, cy: int)

  datatype Move = Move(forward: int, right: int)

  predicate CameraValid(c: Camera) { c.width > 0 && c.height > 0 && c.focalPx > 0 }

  predicate TuningValid(t: Tuning) { t.gainMilli > 0 && t.maxSpeed > 0 && 0 <= t.deadZoneMilli < 500 }

  predicate InFrame(d: Detection, c: Camera) {
    d.Ball? && 0 <= d.cx <= c.width && 0 <= d.cy <= c.height
  }

  // Twice the offset from the image centre (twice: no halves). + = right of centre.
  function OffX2(d: Detection, c: Camera): int requires d.Ball? { 2 * d.cx - c.width }
  // + = below the centre = behind the vehicle.
  function OffY2(d: Detection, c: Camera): int requires d.Ball? { 2 * d.cy - c.height }

  predicate InDeadZone(d: Detection, c: Camera, t: Tuning)
    requires d.Ball?
  {
    && Abs(OffX2(d, c)) * 1000 < 2 * t.deadZoneMilli * c.width
    && Abs(OffY2(d, c)) * 1000 < 2 * t.deadZoneMilli * c.height
  }

  // One pixel covers alt / focalPx on the ground:  v = gain * (off2 / 2) px * alt / focalPx.
  function Axis(off2: int, alt: int, c: Camera, t: Tuning): int
    requires c.focalPx > 0
  {
    DivTrunc(t.gainMilli * off2 * alt, 2000 * c.focalPx)
  }

  // The offset is worth at least 1 mm/s.
  predicate Visible(off2: int, alt: int, c: Camera, t: Tuning) {
    Abs(t.gainMilli * off2 * alt) >= 2000 * c.focalPx
  }

  function Guide(d: Detection, alt: int, c: Camera, t: Tuning): Move {
    if !CameraValid(c) || !TuningValid(t) || alt <= 0 || !InFrame(d, c) then Move(0, 0)
    else if InDeadZone(d, c, t) then Move(0, 0)
    else
      var r := LimitNorm(Axis(-OffY2(d, c), alt, c, t), Axis(OffX2(d, c), alt, c, t), t.maxSpeed);
      Move(r.0, r.1)
  }

  // ---------------------------------------------------------------- proofs
  lemma AxisProps(off2: int, alt: int, c: Camera, t: Tuning)
    requires c.focalPx > 0 && t.gainMilli > 0 && alt > 0
    ensures SameSign(Axis(off2, alt, c, t), off2)
    ensures Axis(-off2, alt, c, t) == -Axis(off2, alt, c, t)
    ensures Visible(off2, alt, c, t) ==> Axis(off2, alt, c, t) != 0
  {
    var n := t.gainMilli * off2 * alt;
    if off2 >= 0 { MulNonNeg(t.gainMilli, off2); MulNonNeg(t.gainMilli * off2, alt); }
    if off2 <= 0 { MulNonPos(t.gainMilli, off2); MulNonPos(alt, t.gainMilli * off2); }
    assert t.gainMilli * (-off2) * alt == -n;
    DivTruncOdd(n, 2000 * c.focalPx);
    if Visible(off2, alt, c, t) { DivGe1(Abs(n), 2000 * c.focalPx); }
  }

  // Outcome 1: nothing detected -> stand still.
  lemma GuideNoBall(alt: int, c: Camera, t: Tuning)
    ensures Guide(NoBall, alt, c, t) == Move(0, 0)
  {}

  // Outcome 2: anything that cannot be trusted (broken camera data, bad tuning, no altitude,
  // a detection outside the picture) -> stand still.
  lemma GuideRejects(d: Detection, alt: int, c: Camera, t: Tuning)
    requires !CameraValid(c) || !TuningValid(t) || alt <= 0 || !InFrame(d, c)
    ensures Guide(d, alt, c, t) == Move(0, 0)
  {}

  // Outcome 3: ball inside the keep zone -> stand still. The exact centre always is.
  lemma GuideDeadZone(d: Detection, alt: int, c: Camera, t: Tuning)
    requires d.Ball? && (InDeadZone(d, c, t) || (OffX2(d, c) == 0 && OffY2(d, c) == 0))
    ensures Guide(d, alt, c, t) == Move(0, 0)
  {
    if CameraValid(c) && TuningValid(t) && alt > 0 && InFrame(d, c) && !InDeadZone(d, c, t) {
      AxisProps(0, alt, c, t);
    }
  }

  // Outcome 4, direction: the request points at the ball on each axis (never away from it),
  // an axis without offset stays zero, and the speed never exceeds maxSpeed.
  lemma GuideDirection(d: Detection, alt: int, c: Camera, t: Tuning)
    requires TuningValid(t)
    ensures var m := Guide(d, alt, c, t);
      && m.forward * m.forward + m.right * m.right <= t.maxSpeed * t.maxSpeed
      && (d.Ball? ==> SameSign(m.right, OffX2(d, c)) && SameSign(m.forward, -OffY2(d, c)))
  {
    MulNonNeg(t.maxSpeed, t.maxSpeed);
    if CameraValid(c) && alt > 0 && InFrame(d, c) && !InDeadZone(d, c, t) {
      AxisProps(OffX2(d, c), alt, c, t);
      AxisProps(-OffY2(d, c), alt, c, t);
    }
  }

  // Outcome 4, size: below the speed limit the request is exactly gain * ground offset.
  lemma GuideExact(d: Detection, alt: int, c: Camera, t: Tuning)
    requires CameraValid(c) && TuningValid(t) && alt > 0 && InFrame(d, c) && !InDeadZone(d, c, t)
    requires var f := Axis(-OffY2(d, c), alt, c, t); var r := Axis(OffX2(d, c), alt, c, t);
      f * f + r * r <= t.maxSpeed * t.maxSpeed
    ensures Guide(d, alt, c, t) == Move(Axis(-OffY2(d, c), alt, c, t), Axis(OffX2(d, c), alt, c, t))
  {}

  // Outcome 4, it really moves: a ball outside the keep zone whose offset is worth 1 mm/s or
  // more always produces a non-zero request ("always zero" is not a valid Guide).
  lemma GuideMoves(d: Detection, alt: int, c: Camera, t: Tuning)
    requires CameraValid(c) && TuningValid(t) && alt > 0 && InFrame(d, c) && !InDeadZone(d, c, t)
    requires t.maxSpeed >= 2
    requires Visible(OffX2(d, c), alt, c, t) || Visible(-OffY2(d, c), alt, c, t)
    ensures Guide(d, alt, c, t) != Move(0, 0)
  {
    AxisProps(OffX2(d, c), alt, c, t);
    AxisProps(-OffY2(d, c), alt, c, t);
    LimitNormKeepsMoving(Axis(-OffY2(d, c), alt, c, t), Axis(OffX2(d, c), alt, c, t), t.maxSpeed);
  }

  // Mirror the picture left-right and the sideways request changes sign; forward keeps its sign.
  lemma GuideMirrorSigns(d: Detection, alt: int, c: Camera, t: Tuning)
    requires TuningValid(t) && d.Ball?
    ensures var m := Guide(d, alt, c, t); var n := Guide(Ball(c.width - d.cx, d.cy), alt, c, t);
      SameSign(n.right, -OffX2(d, c)) && SameSign(n.forward, -OffY2(d, c))
  {
    GuideDirection(Ball(c.width - d.cx, d.cy), alt, c, t);
  }
}
