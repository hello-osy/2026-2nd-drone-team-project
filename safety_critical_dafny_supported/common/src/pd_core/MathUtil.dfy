// Integer helpers for the safety core. All physical quantities in the core are integers:
// millimetres, mm/s, mm/s^2, milliseconds, milliradians, percent.
module MathUtil {

  function Abs(x: int): nat { if x < 0 then -x else x }
  function Min(a: int, b: int): int { if a <= b then a else b }
  function Max(a: int, b: int): int { if a >= b then a else b }

  function Clamp(x: int, lo: int, hi: int): (r: int)
    requires lo <= hi
    ensures lo <= r <= hi
    ensures lo <= x <= hi ==> r == x
    ensures x <= lo ==> r == lo
    ensures x >= hi ==> r == hi
  {
    if x < lo then lo else if x > hi then hi else x
  }

  // w points the same way as v (or is zero)
  predicate SameSign(w: int, v: int) {
    (v >= 0 ==> w >= 0) && (v <= 0 ==> w <= 0)
  }

  lemma MulLeftMono(k: int, x: int, y: int)
    requires k >= 0 && x <= y
    ensures k * x <= k * y
  {
    if k > 0 { MulLeftMono(k - 1, x, y); }
  }

  lemma SquareMono(a: int, b: int)
    requires 0 <= a <= b
    ensures a * a <= b * b
  {
    MulLeftMono(a, a, b);
    MulLeftMono(b, a, b);
    assert a * b == b * a;
  }

  lemma AbsSquare(x: int)
    ensures Abs(x) * Abs(x) == x * x
  {}

  // |w| <= |v|  ==>  w*w <= v*v
  lemma SquareMonoAbs(w: int, v: int)
    requires Abs(w) <= Abs(v)
    ensures w * w <= v * v
  {
    SquareMono(Abs(w), Abs(v));
    AbsSquare(w);
    AbsSquare(v);
  }

  lemma MulNonNeg(a: int, b: int)
    requires a >= 0 && b >= 0
    ensures a * b >= 0
  {
    MulLeftMono(a, 0, b);
  }

  lemma MulNonPos(a: int, b: int)
    requires a >= 0 && b <= 0
    ensures a * b <= 0
  {
    MulLeftMono(a, b, 0);
  }

  lemma SuccSquareGt(n: nat)
    ensures n < (n + 1) * (n + 1)
  {
    MulNonNeg(n, n);
    assert (n + 1) * (n + 1) == n * n + 2 * n + 1;
  }

  // Binary search for the integer square root.
  function SqrtSearch(n: nat, lo: nat, hi: nat): (r: nat)
    requires lo < hi && lo * lo <= n < hi * hi
    ensures r * r <= n < (r + 1) * (r + 1)
    decreases hi - lo
  {
    if lo + 1 == hi then lo
    else
      var mid := (lo + hi) / 2;
      if mid * mid <= n then SqrtSearch(n, mid, hi) else SqrtSearch(n, lo, mid)
  }

  // floor(sqrt(n))
  function IntSqrt(n: nat): (r: nat)
    ensures r * r <= n < (r + 1) * (r + 1)
  {
    SuccSquareGt(n);
    SqrtSearch(n, 0, n + 1)
  }

  // Move x toward zero by 1/16 (at least 1 when x != 0), keeping its sign.
  function Shrink(x: int): int {
    if x >= 0 then (x * 15) / 16 else -(((-x) * 15) / 16)
  }

  lemma ShrinkProps(x: int)
    ensures Abs(Shrink(x)) <= Abs(x)
    ensures x != 0 ==> Abs(Shrink(x)) < Abs(x)
    ensures SameSign(Shrink(x), x)
  {}

  // Scale (a, b) toward zero until its length is at most m.
  // Never flips a component's sign and never makes a component larger.
  function LimitNorm(a: int, b: int, m: nat): (r: (int, int))
    ensures r.0 * r.0 + r.1 * r.1 <= m * m
    ensures Abs(r.0) <= Abs(a) && Abs(r.1) <= Abs(b)
    ensures SameSign(r.0, a) && SameSign(r.1, b)
    decreases Abs(a) + Abs(b)
  {
    if a * a + b * b <= m * m then (a, b)
    else
      MulNonNeg(m, m);
      ShrinkProps(a);
      ShrinkProps(b);
      LimitNorm(Shrink(a), Shrink(b), m)
  }
}
