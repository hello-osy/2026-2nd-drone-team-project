"""Specification mutation test: are the Dafny proofs strong enough to catch real bugs?

Each mutant breaks the verified core in one specific, plausible way (a forgotten clamp, a
skipped check, a wrong transition). Dafny must then FAIL to verify it ("killed").
A mutant that still verifies ("survived") shows a behaviour the specification does not rule
out: either a harmless/equivalent change (listed as expected) or a gap in the spec.
"timeout" means Dafny gave up within the time limit: inconclusive, neither killed nor survived.

  python tests/long/dafny_mutation.py [--out DIR]
"""
import argparse
import json
import os
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
CORE = REPO / 'safety_critical_dafny_supported' / 'common' / 'src' / 'pd_core'
DAFNY = os.environ.get('DAFNY', str(Path.home() / '.local/dafny-4.11.0/dafny/dafny'))

# (id, file, old, new, what it simulates, expected: 'killed' or 'survived' (equivalent/gap known))
MUTANTS = [
    ('final-limitnorm-removed', 'SafetyCore.dfy',
     'var c := LimitNorm(fn, fe, L.maxXySpeed);                             // 4. ceiling again',
     'var c := (fn, fe);',
     'forgot the last speed ceiling after accel/fence', 'killed'),
    ('first-limitnorm-removed', 'SafetyCore.dfy',
     'var t := LimitNorm(r.vn, r.ve, L.maxXySpeed);                       // 1. speed ceiling',
     'var t := (r.vn, r.ve);',
     'drop the first ceiling (the last one still applies: defence in depth)', 'survived'),
    ('fence-min-removed', 'SafetyCore.dfy',
     'Min(vel, IntSqrt(2 * a * room))', 'vel',
     'outward speed not limited by braking distance', 'killed'),
    ('fence-margin-ignored', 'SafetyCore.dfy',
     'var room := hi - m - pos;\n      if room > 0 then (MulNonNeg(2 * a, room); Min',
     'var room := hi - pos;\n      if room > 0 then (MulNonNeg(2 * a, room); Min',
     'braking distance measured to the hard fence instead of the soft fence', 'killed'),
    ('fence-wrong-room-sign', 'SafetyCore.dfy',
     'var room := pos - (lo + m);\n      if room > 0 then (MulNonNeg',
     'var room := (lo + m) - pos;\n      if room > 0 then (MulNonNeg',
     'south/west room computed with the wrong sign', 'killed'),
    ('alt-target-unclamped', 'SafetyCore.dfy',
     '    Clamp(if r.alt.Some? then r.alt.value else lock, L.altMin, L.altMax)',
     '    if r.alt.Some? then r.alt.value else lock',
     'requested altitude not clamped into the band', 'killed'),
    ('vd-ceiling-doubled', 'SafetyCore.dfy',
     '/ 1000, -L.maxZSpeed, L.maxZSpeed)', '/ 1000, -2 * L.maxZSpeed, 2 * L.maxZSpeed)',
     'vertical speed ceiling twice too high', 'killed'),
    ('freshness-skipped', 'SafetyCore.dfy',
     'else if req.None? || !Fresh(req.value, now, L) then',
     'else if req.None? then',
     'stale requests are forwarded', 'killed'),
    ('health-skipped-in-active', 'SafetyCore.dfy',
     '      var prob := Health(v, L);\n      if prob.Some? then\n        StepBraking',
     '      var prob: Option<HealthProblem> := None;\n      if prob.Some? then\n        StepBraking',
     'ACTIVE forwards without checking telemetry/fence/battery', 'killed'),
    ('braking-not-zero', 'SafetyCore.dfy',
     'else (s, Out(Braking, Some(Command(0, 0, 0, s.yawLock)), s.reason, None))',
     'else (s, Out(Braking, Some(Command(s.lastVn, s.lastVe, 0, s.yawLock)), s.reason, None))',
     'braking keeps the last velocity instead of zero', 'killed'),
    ('latched-resumes-active', 'SafetyCore.dfy',
     '        else (s1, Out(Latched, None, s1.reason, None))',
     '        else if v.offboard then StepActive(s1.(phase := Active), now, v, req, L)\n        else (s1, Out(Latched, None, s1.reason, None))',
     'LATCHED jumps back to ACTIVE when OFFBOARD is seen again', 'killed'),
    ('reengage-ignores-config', 'SafetyCore.dfy',
     '    L.allowReengage && !v.offboard && now - s.latchedAt >= L.reengageDelay',
     '    !v.offboard && now - s.latchedAt >= L.reengageDelay',
     're-engaging allowed even when the config forbids it', 'killed'),
    ('braking-uses-request', 'SafetyCore.dfy',
     'else (s, Out(Braking, Some(Command(0, 0, 0, s.yawLock)), s.reason, None))',
     'else (s, Out(Braking, Some(Command(0, 0, 0, s.yawLock + s.lastVn)), s.reason, None))',
     'braking output depends on state it should not (yaw drift)', 'killed'),      # since OutBrakingHolds
    ('heartbeat-loss-no-latch', 'SafetyCore.dfy',
     'if s.phase == Active || s.phase == Braking then Latch(s, now, HeartbeatLost)',
     'if false then Latch(s, now, HeartbeatLost)',
     'heartbeat lost in ACTIVE: stays ACTIVE (silent) instead of latching', 'killed'),
    ('mode-change-brakes-instead-of-latch', 'SafetyCore.dfy',
     '    if !v.offboard then Latch(s, now, ModeChanged)\n    else if Steering(v, L)',
     '    if !v.offboard then StepBraking(s.(phase := Braking, brakeUntil := now + L.brakeTime), now, v, L)\n    else if Steering(v, L)',
     'pilot took over: keeps sending zero setpoints instead of going silent', 'killed'),   # since OutPilotTookOver
    ('consent-without-health', 'SafetyCore.dfy',
     '    else if prob.Some? then\n      Latch(s, now, NoConsent(prob.value))',
     '    else if false then\n      Latch(s, now, NoConsent(prob.value))',
     'enters ACTIVE although unhealthy (then brakes)', 'killed'),
    ('battery-check-removed', 'SafetyCore.dfy',
     'else if !BatteryOk(v, L) then Some(BatteryLow)',
     'else if false then Some(BatteryLow)',
     'low battery no longer brakes', 'killed'),
    ('battery-unknown-accepted', 'SafetyCore.dfy',
     '       else !L.requireBattery\n  }',
     '       else true\n  }',
     'unknown / stale battery data accepted although the stage requires it', 'killed'),
    ('battery-warning-ignored', 'SafetyCore.dfy',
     '    && !v.batteryWarn\n    && if 0',
     '    && if 0',
     "PX4's battery warning ignored", 'killed'),
    ('hard-fence-check-removed', 'SafetyCore.dfy',
     'else if !InsideHardFence(v, L) then Some(OutsideFence)',
     'else if false then Some(OutsideFence)',
     'outside the hard fence no longer brakes (outward motion still blocked)', 'killed'),
    ('altitude-band-check-removed', 'SafetyCore.dfy',
     'else if !(L.altMin - L.altMargin <= v.alt <= L.altMax + L.altMargin) then Some(AltitudeOutOfBand)',
     'else if false then Some(AltitudeOutOfBand)',
     'outside the hard altitude band no longer brakes', 'killed'),
    ('gnss-gate-ignored', 'GnssGate.dfy',
     'if G.required then v.(homeKnown := v.homeKnown && GnssOk(g, G)) else v',
     'v',
     'GNSS quality ignored although required', 'killed'),
    ('gnss-sat-check-dropped', 'GnssGate.dfy',
     '    && G.minFixType <= g.fixType <= 6\n    && g.numSv >= G.minSv\n',
     '    && G.minFixType <= g.fixType <= 6\n',
     'satellite count not checked', 'killed'),
    ('config-brake-rule-dropped', 'SafetyConfig.dfy',
     '    && L.requestTimeout < L.brakeTime\n', '',
     'config rule request_timeout < brake_time removed', 'killed'),
    ('shrink-grows', 'MathUtil.dfy',
     'if x >= 0 then (x * 15) / 16 else -(((-x) * 15) / 16)',
     'if x >= 0 then (x * 17) / 16 else -(((-x) * 17) / 16)',
     'speed limiter scales up instead of down (never terminates)', 'killed'),
    ('sqrt-wrong', 'MathUtil.dfy',
     'SqrtSearch(n, 0, n + 1)', 'n',
     'integer square root returns n', 'killed'),
    # ---- "a no-op, constant or destructive body": safe, but useless or wrong. Only the
    # functional specifications (outcome table, *Exact, *Tight, examples) rule these out.
    ('limitnorm-always-zero', 'MathUtil.dfy',
     '      LimitNorm(Shrink(a), Shrink(b), m)\n  }', '      (0, 0)\n  }',
     'speed limiter stops the vehicle instead of slowing it', 'killed'),
    ('fence-always-zero', 'SafetyCore.dfy',
     'if room > 0 then (MulNonNeg(2 * a, room); Min(vel, IntSqrt(2 * a * room))) else 0',
     '0',
     'no northward/eastward motion at all (safe but cannot follow)', 'killed'),
    ('fence-blocks-inward', 'SafetyCore.dfy',
     'if room > 0 then (MulNonNeg(2 * a, room); Max(vel, -(IntSqrt(2 * a * room) as int))) else 0',
     'if room > 0 && pos < hi - m then (MulNonNeg(2 * a, room); Max(vel, -(IntSqrt(2 * a * room) as int))) else 0',
     'beyond the soft fence the way back in is blocked too', 'killed'),
    ('command-always-zero', 'SafetyCore.dfy',
     '    Command(c.0, c.1, vd, yaw)\n', '    Command(0, 0, 0, yaw)\n',
     'ComputeCmd ignores the request (hover only)', 'killed'),
    ('command-wrong-yaw', 'SafetyCore.dfy',
     '    Command(c.0, c.1, vd, yaw)\n', '    Command(c.0, c.1, vd, 0)\n',
     'ComputeCmd turns the vehicle north instead of holding the locked heading', 'killed'),
    ('altitude-gain-sign', 'SafetyCore.dfy',
     'L.altKpMilli * (v.alt - AltTarget(r, s.altLock, L)) / 1000', 'L.altKpMilli * (AltTarget(r, s.altLock, L) - v.alt) / 1000',
     'altitude controller pushes away from the target', 'killed'),
    ('altitude-hold-off', 'SafetyCore.dfy',
     'var vd := Clamp(L.altKpMilli * (v.alt - AltTarget(r, s.altLock, L)) / 1000, -L.maxZSpeed, L.maxZSpeed);',
     'var vd := 0;',
     'no altitude correction at all (inside the band this is "safe")', 'killed'),
    ('never-engages', 'SafetyCore.dfy',
     '    else\n      StepActive(Engaged(s, now, v, L), now, v, req, L)',
     '    else if true then Latch(s, now, ModeChanged) else\n      StepActive(Engaged(s, now, v, L), now, v, req, L)',
     'supervisor never goes ACTIVE (always "safe")', 'killed'),
    ('engage-without-standby', 'SafetyCore.dfy',
     '    else if s.reason != Ready then\n', '    else if false then\n',
     'ACTIVE entered although the supervisor was never ready in STANDBY (restart mid-OFFBOARD)', 'killed'),
    ('altitude-lock-ignored', 'SafetyCore.dfy',
     '    Clamp(if r.alt.Some? then r.alt.value else lock, L.altMin, L.altMax)',
     '    Clamp(if r.alt.Some? then r.alt.value else L.altTarget, L.altMin, L.altMax)',
     'OFFBOARD flies to the configured altitude instead of holding the hand-over altitude', 'killed'),
    ('engage-keeps-old-lock', 'SafetyCore.dfy',
     '       lastVn := v.velN, lastVe := v.velE, lastT := now, hasLast := true,\n       altLock := Clamp(v.alt, L.altMin, L.altMax))',
     '       lastVn := v.velN, lastVe := v.velE, lastT := now, hasLast := true)',
     'altitude not locked at hand-over (a stale lock from the previous flight is used)', 'killed'),
    ('throttle-ignored', 'SafetyCore.dfy',
     '    Clamp(s.altLock + DivTrunc(PilotClimb(v, L) * dt, 1000), L.altMin, L.altMax)',
     '    Clamp(s.altLock, L.altMin, L.altMax)',
     'throttle stick does not move the held altitude', 'killed'),
    ('throttle-reversed', 'SafetyCore.dfy',
     '    Clamp(s.altLock + DivTrunc(PilotClimb(v, L) * dt, 1000), L.altMin, L.altMax)',
     '    Clamp(s.altLock - DivTrunc(PilotClimb(v, L) * dt, 1000), L.altMin, L.altMax)',
     'throttle up lowers the held altitude', 'killed'),
    ('throttle-lock-unclamped', 'SafetyCore.dfy',
     '    Clamp(s.altLock + DivTrunc(PilotClimb(v, L) * dt, 1000), L.altMin, L.altMax)',
     '    s.altLock + DivTrunc(PilotClimb(v, L) * dt, 1000)',
     'the pilot can push the held altitude out of the band', 'killed'),
    ('throttle-no-dead-zone', 'SafetyCore.dfy',
     '      if z > STICK_DEAD then (z - STICK_DEAD) * L.maxZSpeed / (1000 - STICK_DEAD)',
     '      if z > 0 then z * L.maxZSpeed / 1000',
     'no dead zone: a throttle stick slightly off centre makes the vehicle climb', 'killed'),
    ('steering-ignored', 'SafetyCore.dfy',
     '    else if Steering(v, L) then Latch(s, now, PilotSticks)', '    else if false then Latch(s, now, PilotSticks)',
     'roll/pitch/yaw stick does not hand the vehicle back', 'killed'),
    ('steering-brakes', 'SafetyCore.dfy',
     '    else if Steering(v, L) then Latch(s, now, PilotSticks)',
     '    else if Steering(v, L) then StepBraking(s.(phase := Braking, reason := RequestStale, brakeUntil := now + L.brakeTime), now, v, L)',
     'pilot steers but zero setpoints keep going out for brake_time', 'killed'),
    ('stick-stale-accepted', 'SafetyCore.dfy',
     '    else if L.requireSticks && !StickFresh(v, L) then Some(StickStale)', '    else if false then Some(StickStale)',
     'flying on although the stick reports stopped', 'killed'),
    ('standby-silent', 'SafetyCore.dfy',
     '(s.(reason := Ready), Out(Standby, Some(Command(0, 0, 0, v.yaw)), Ready, shadow))',
     '(s.(reason := Ready), Out(Standby, None, Ready, shadow))',
     'no zero setpoints in STANDBY: PX4 would never accept OFFBOARD', 'killed'),
    ('engage-keeps-old-yaw', 'SafetyCore.dfy',
     's.(phase := Active, reason := PilotEngaged, yawLock := v.yaw,',
     's.(phase := Active, reason := PilotEngaged,',
     'heading not locked on engage (vehicle turns to a stale heading)', 'killed'),
    ('brake-window-extends', 'SafetyCore.dfy',
     'else (s, Out(Braking, Some(Command(0, 0, 0, s.yawLock)), s.reason, None))',
     'else (s.(brakeUntil := now + L.brakeTime), Out(Braking, Some(Command(0, 0, 0, s.yawLock)), s.reason, None))',
     'braking restarts its timer every cycle and never ends', 'killed'),
    ('brake-no-lower-bound', 'SafetyCore.dfy',
     '    s.brakeUntil - L.brakeTime <= now < s.brakeUntil', '    now < s.brakeUntil',
     'a clock jumping backwards keeps BRAKING for ever', 'killed'),
    ('latch-refreshes-time', 'SafetyCore.dfy',
     '        else (s1, Out(Latched, None, s1.reason, None))',
     '        else (s1.(latchedAt := now), Out(Latched, None, s1.reason, None))',
     'latchedAt refreshed every cycle: re-engaging could never become due', 'killed'),
    ('disarm-keeps-history', 'SafetyCore.dfy',
     'var s2 := s.(phase := Disarmed, reason := DisarmedNow, hasLast := false);',
     'var s2 := s.(phase := Disarmed, reason := DisarmedNow);',
     'accel history survives a disarm', 'killed'),
    ('health-always-bad', 'SafetyCore.dfy',
     '    if !TelemetryValid(v, L) then Some(PosInvalid)\n', '    if true then Some(PosInvalid)\n',
     'Health never reports healthy (the vehicle could never be followed)', 'killed'),
    ('health-wrong-reason', 'SafetyCore.dfy',
     'else if !InsideHardFence(v, L) then Some(OutsideFence)',
     'else if !InsideHardFence(v, L) then Some(BatteryLow)',
     'fence breach reported as a battery problem', 'killed'),
    ('shadow-uses-history', 'SafetyCore.dfy',
     's.(hasLast := false, altLock := Clamp(v.alt, L.altMin, L.altMax))',
     's.(altLock := Clamp(v.alt, L.altMin, L.altMax))',
     'shadow command depends on a stale accel history', 'killed'),
    ('gnss-always-bad', 'GnssGate.dfy',
     '    && G.minFixType <= g.fixType <= 6\n    && g.numSv >= G.minSv\n',
     '    && false && G.minFixType <= g.fixType <= 6\n    && g.numSv >= G.minSv\n',
     'GNSS gate rejects every fix', 'killed'),
    ('config-wrong-name', 'SafetyConfig.dfy',
     'Check(L.requestTimeout < L.brakeTime, RequestTimeoutNotBelowBrake)',
     'Check(L.requestTimeout < L.brakeTime, TimeoutNotPositive)',
     'a config problem is reported under the wrong name', 'killed'),
    ('guide-right-sign', 'Guidance.dfy',
     'function OffX2(d: Detection, c: Camera): int requires d.Ball? { 2 * d.cx - c.width }',
     'function OffX2(d: Detection, c: Camera): int requires d.Ball? { c.width - 2 * d.cx }',
     'ball on the right asks for "left" (caught by the worked examples only)', 'killed'),
    ('guide-forward-sign', 'Guidance.dfy',
     'LimitNorm(Axis(-OffY2(d, c), alt, c, t), Axis(OffX2(d, c), alt, c, t), t.maxSpeed)',
     'LimitNorm(Axis(OffY2(d, c), alt, c, t), Axis(OffX2(d, c), alt, c, t), t.maxSpeed)',
     'ball ahead asks for "backward"', 'killed'),
    ('guide-axes-swapped', 'Guidance.dfy',
     'LimitNorm(Axis(-OffY2(d, c), alt, c, t), Axis(OffX2(d, c), alt, c, t), t.maxSpeed)',
     'LimitNorm(Axis(OffX2(d, c), alt, c, t), Axis(-OffY2(d, c), alt, c, t), t.maxSpeed)',
     'forward and right swapped (frame rotated 90 degrees)', 'killed'),
    ('guide-always-zero', 'Guidance.dfy',
     '    else if InDeadZone(d, c, t) then Move(0, 0)', '    else if true then Move(0, 0)',
     'tracker never asks for anything', 'killed'),
    ('guide-no-dead-zone', 'Guidance.dfy',
     '    else if InDeadZone(d, c, t) then Move(0, 0)', '    else if false then Move(0, 0)',
     'keep zone ignored: the vehicle twitches around the ball', 'killed'),
    ('guide-ignores-altitude', 'Guidance.dfy',
     'DivTrunc(t.gainMilli * off2 * alt, 2000 * c.focalPx)',
     'DivTrunc(t.gainMilli * off2 * 1000, 2000 * c.focalPx)',
     'pixel error not scaled by altitude', 'killed'),
    ('guide-no-speed-limit', 'Guidance.dfy',
     'var r := LimitNorm(Axis(-OffY2(d, c), alt, c, t), Axis(OffX2(d, c), alt, c, t), t.maxSpeed);',
     'var r := (Axis(-OffY2(d, c), alt, c, t), Axis(OffX2(d, c), alt, c, t));',
     'tracker request not limited to max_speed', 'killed'),
    ('guide-accepts-out-of-frame', 'Guidance.dfy',
     '    d.Ball? && 0 <= d.cx <= c.width && 0 <= d.cy <= c.height', '    d.Ball?',
     'a detection outside the picture is followed', 'killed'),
]


TIME_LIMIT = 30     # s per verification condition (--verification-time-limit), set by --vc-limit


def verify(workdir, timeout):
    t0 = time.monotonic()
    try:
        r = subprocess.run([DAFNY, 'verify', '--verification-time-limit', str(TIME_LIMIT),
                            *sorted(p.name for p in workdir.glob('*.dfy'))],
                           cwd=workdir, capture_output=True, text=True, timeout=timeout)
        out = r.stdout + r.stderr
        # A time-out is NOT a counterexample: Dafny could not decide. Reported separately.
        if r.returncode == 0:
            verdict = 'survived'
        elif 'timed out' in out and 'Error: a ' not in out and 'could not be proved' not in out:
            verdict = 'timeout'
        else:
            verdict = 'killed'
    except subprocess.TimeoutExpired:
        out, verdict = 'timeout', 'timeout'
    lines = [l for l in out.splitlines() if 'Error' in l or 'verifier finished' in l]
    return verdict, round(time.monotonic() - t0, 1), lines[:6]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=str(REPO / 'logs' / 'experiments' / 'dafny_mutation'))
    ap.add_argument('--timeout', type=int, default=600)
    ap.add_argument('--only', nargs='*', help='rerun only these mutant ids, keep the other results')
    ap.add_argument('--vc-limit', type=int, default=30,
                    help='Dafny time limit per verification condition (s); raise it to resolve timeouts')
    args = ap.parse_args()
    global TIME_LIMIT
    TIME_LIMIT = args.vc_limit
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    results = []
    old_results = []
    if args.only and (out / 'results.json').exists():
        old_results = [r for r in json.loads((out / 'results.json').read_text())
                       if r['id'] not in args.only]
    with tempfile.TemporaryDirectory() as tmp:
        base = Path(tmp) / 'base'
        shutil.copytree(CORE, base)
        verdict, secs, _ = verify(base, args.timeout)
        print(f'[baseline] {verdict} in {secs}s', flush=True)
        if verdict != 'survived':
            raise SystemExit('baseline does not verify: fix the core first')
        for mid, fname, old, new, what, expected in MUTANTS:
            if args.only and mid not in args.only:
                continue
            work = Path(tmp) / mid
            shutil.copytree(CORE, work)
            src = (work / fname).read_text()
            if src.count(old) != 1:
                results.append({'id': mid, 'verdict': 'not-applied', 'what': what,
                                'expected': expected, 'note': f'pattern found {src.count(old)}x'})
                print(f'[{mid}] NOT APPLIED (pattern found {src.count(old)}x)', flush=True)
                continue
            (work / fname).write_text(src.replace(old, new))
            verdict, secs, lines = verify(work, args.timeout)
            ok = verdict == expected
            results.append({'id': mid, 'file': fname, 'what': what, 'verdict': verdict,
                            'expected': expected, 'as_expected': ok, 'seconds': secs,
                            'dafny': lines})
            print(f'[{mid}] {verdict} (expected {expected}) {secs}s - {what}', flush=True)
            shutil.rmtree(work)
    order = [m[0] for m in MUTANTS]
    results = sorted(old_results + results, key=lambda r: order.index(r['id']))
    (out / 'results.json').write_text(json.dumps(results, indent=1, ensure_ascii=False))
    killed = sum(r['verdict'] == 'killed' for r in results)
    surv = [r for r in results if r['verdict'] == 'survived']
    lines = ['# Dafny specification mutation test', '',
             f'{len(results)} mutants: {killed} killed, {len(surv)} survived, '
             f'{sum(r["verdict"] not in ("killed", "survived") for r in results)} other', '',
             '| mutant | simulates | result | expected |', '|---|---|---|---|']
    lines += [f'| `{r["id"]}` | {r["what"]} | {r["verdict"]} | {r["expected"]} |' for r in results]
    (out / 'summary.md').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines), flush=True)


if __name__ == '__main__':
    main()
