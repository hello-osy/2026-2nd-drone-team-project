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

  // IntSqrt is the LARGEST such number: a function that returned 0 would satisfy r * r <= n too.
  lemma IntSqrtMax(x: nat, n: nat)
    requires x * x <= n
    ensures x <= IntSqrt(n)
  {
    var s := IntSqrt(n);
    if x > s { SquareMono(s + 1, x); }
  }

  // The specification of IntSqrt pins down exactly one value.
  lemma IntSqrtIs(n: nat, k: nat)
    requires k * k <= n < (k + 1) * (k + 1)
    ensures IntSqrt(n) == k
  {
    IntSqrtMax(k, n);
    if IntSqrt(n) > k { SquareMono(k + 1, IntSqrt(n)); }
  }

  lemma SquarePos(x: int)
    requires x != 0
    ensures x * x > 0
  {
    if x > 0 { MulLeftMono(x, 1, x); } else { MulLeftMono(-x, 1, -x); assert x * x == (-x) * (-x); }
  }

  // x <= k * y  ==>  x / k <= y
  lemma DivLe(x: int, k: int, y: int)
    requires k > 0 && x <= k * y
    ensures x / k <= y
  {
    if x / k > y {
      MulLeftMono(k, y + 1, x / k);
      assert x == k * (x / k) + x % k;
    }
  }

  lemma DivGe1(n: int, d: int)
    requires n >= d > 0
    ensures n / d >= 1
  {
    if n / d <= 0 {
      MulNonPos(d, n / d);
      assert n == d * (n / d) + n % d;
    }
  }

  // Division that rounds toward zero, so that DivTrunc(-n, d) == -DivTrunc(n, d).
  // (Dafny's own / rounds down: -1 / 1000 == -1.)
  function DivTrunc(n: int, d: int): (q: int)
    requires d > 0
    ensures SameSign(q, n)
    ensures Abs(q) == Abs(n) / d
  {
    if n >= 0 then n / d else -((-n) / d)
  }

  lemma DivTruncOdd(n: int, d: int)
    requires d > 0
    ensures DivTrunc(-n, d) == -DivTrunc(n, d)
  {}

  // Move x toward zero by 1/16 (at least 1 when x != 0), keeping its sign.
  function Shrink(x: int): int {
    if x >= 0 then (x * 15) / 16 else -(((-x) * 15) / 16)
  }

  lemma ShrinkProps(x: int)
    ensures Abs(Shrink(x)) <= Abs(x)
    ensures x != 0 ==> Abs(Shrink(x)) < Abs(x)
    ensures SameSign(Shrink(x), x)
  {}

  // Shrink removes at most 1/16 (plus rounding): it cannot throw the value away.
  lemma ShrinkLower(x: int)
    ensures 15 * Abs(x) <= 16 * Abs(Shrink(x)) + 15
  {}

  // Scale (a, b) toward zero until its length is at most m.
  // Never flips a component's sign and never makes a component larger.
  // A vector that is already short enough comes back UNCHANGED (so "always (0, 0)" is not a
  // valid implementation); how much a longer one may lose is bounded by LimitNormTight.
  function LimitNorm(a: int, b: int, m: nat): (r: (int, int))
    ensures r.0 * r.0 + r.1 * r.1 <= m * m
    ensures a * a + b * b <= m * m ==> r == (a, b)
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

  // A vector that had to be shortened is not shortened more than one Shrink step too far:
  // its length stays above 15/16 of the limit (minus integer rounding).
  lemma LimitNormTight(a: int, b: int, m: nat)
    requires a * a + b * b > m * m
    ensures var r := LimitNorm(a, b, m);
      var u := 16 * Abs(r.0) + 16;
      var w := 16 * Abs(r.1) + 16;
      u * u + w * w > 225 * (m * m)
    decreases Abs(a) + Abs(b)
  {
    var p, q := Shrink(a), Shrink(b);
    ShrinkProps(a);
    ShrinkProps(b);
    MulNonNeg(m, m);
    if p * p + q * q <= m * m {
      ShrinkLower(a);
      ShrinkLower(b);
      var u := 16 * Abs(p) + 16;
      var w := 16 * Abs(q) + 16;
      SquareMono(15 * Abs(a), u);
      SquareMono(15 * Abs(b), w);
      AbsSquare(a);
      AbsSquare(b);
      assert (15 * Abs(a)) * (15 * Abs(a)) == 225 * (a * a);
      assert (15 * Abs(b)) * (15 * Abs(b)) == 225 * (b * b);
      assert 225 * (a * a) + 225 * (b * b) == 225 * (a * a + b * b);
    } else {
      LimitNormTight(p, q, m);
    }
  }

  // Consequence: with a limit of at least 2, a too-long vector never becomes (0, 0).
  lemma LimitNormKeepsMoving(a: int, b: int, m: nat)
    requires m >= 2 && (a != 0 || b != 0)
    ensures LimitNorm(a, b, m) != (0, 0)
  {
    if a * a + b * b > m * m {
      LimitNormTight(a, b, m);
      SquareMono(2, m);
    }
  }
}
