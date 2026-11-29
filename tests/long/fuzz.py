"""Fuzzing the code that touches untrusted input, for hours.

Targets (all run against generated/, the code that actually flies):
  parse   - UDP request bytes -> messages.Request.parse. The supervisor only catches
            ValueError/KeyError/TypeError; any other exception would kill the supervisor.
            Accepted requests must be finite NED and go through core.step safely.
  bridge  - arbitrary float/None telemetry -> core.to_vehicle -> core.step. Must never crash,
            and every command sent must satisfy the proven properties (re-checked here).
  config  - random [limits] tables -> config.load_limits. Must accept only configs the core
            calls valid, and refuse others with ValueError/TypeError (not a random crash).

  python tests/long/fuzz.py --hours 3 [--seed 1]
Findings (deduplicated by target + exception + code line) go to logs/experiments/fuzz/.
"""
import argparse
import json
import math
import random
import sys
import time
import traceback
from dataclasses import fields
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'generated' / 'common' / 'src'))

from pd_safety import core                               # noqa: E402
from pd_safety.config import Limits, load_limits, load_stage  # noqa: E402
from pd_safety.messages import Request, Vehicle          # noqa: E402
import SafetyCore                                        # noqa: E402

CAUGHT_BY_SUPERVISOR = (ValueError, KeyError, TypeError)
WEIRD = [0, -0.0, 1, -1, 0.5, 1e-9, 1e9, -1e9, 1e300, -1e300, 2 ** 63, -2 ** 63, 2 ** 200,
         math.nan, math.inf, -math.inf, None, True, False, '', '1', 'nan', 'inf', [], {}, [1], 'ned']
VALID = Request(1, 100.0, 'fuzz', 'ned', 0.3, -0.2, 4.0).to_bytes()


class PropertyViolation(AssertionError):
    pass


def check_out(v, o, L):
    """The proven per-cycle properties, re-checked on the compiled code."""
    if not o.cmd.is_Some:
        return
    c = o.cmd.value
    def need(cond, what):
        if not cond:
            raise PropertyViolation(f'{what}: cmd={c} vehicle={v}')
    need(c.vn ** 2 + c.ve ** 2 <= L.maxXySpeed ** 2, 'xy speed')
    need(abs(c.vd) <= L.maxZSpeed, 'z speed')
    for pos, vel, lo, hi in ((v.posN, c.vn, L.fenceNLo, L.fenceNHi), (v.posE, c.ve, L.fenceELo, L.fenceEHi)):
        if vel > 0:
            need(vel * vel <= 2 * L.maxXyAccel * (hi - L.fenceMargin - pos), 'fence braking')
        if vel < 0:
            need(vel * vel <= 2 * L.maxXyAccel * (pos - (lo + L.fenceMargin)), 'fence braking')
    need(not (v.alt >= L.altMax and c.vd < 0), 'climb above alt max')
    need(not (v.alt <= L.altMin and c.vd > 0), 'descend below alt min')
    need(SafetyCore.default__.LinkFresh(v, L), 'command sent without a fresh link')


def rnum(rng):
    r = rng.random()
    if r < 0.3:
        return rng.choice(WEIRD)
    if r < 0.6:
        return rng.uniform(-50, 50)
    if r < 0.8:
        return rng.randint(-10 ** 6, 10 ** 6)
    return rng.uniform(-1e12, 1e12)


# ------------------------------------------------------------------ parse
def gen_packet(rng):
    r = rng.random()
    if r < 0.15:
        return bytes(rng.getrandbits(8) for _ in range(rng.randint(0, 200)))
    if r < 0.35:                                   # byte-level mutation of a valid packet
        b = bytearray(VALID)
        for _ in range(rng.randint(1, 8)):
            op = rng.random()
            i = rng.randrange(len(b) + 1)
            if op < 0.4 and b:
                b[min(i, len(b) - 1)] = rng.getrandbits(8)
            elif op < 0.7:
                b[i:i] = bytes([rng.choice(b'{}[]",:0123456789.eE-+ntrufalsINaf')])
            elif b:
                del b[min(i, len(b) - 1)]
        return bytes(b)
    if r < 0.40:                                   # deep nesting / huge numbers / special tokens
        return rng.choice([b'[' * rng.randint(100, 100000), b'{"seq":' + b'9' * rng.randint(10, 5000) + b'}',
                           b'{"seq":1,"stamp":Infinity,"source":"s","frame":"ned","vx":0,"vy":0}',
                           b'{"seq":Infinity,"stamp":1,"source":"s","frame":"ned","vx":0,"vy":0}',
                           b'{"seq":NaN,"stamp":1,"source":"s","frame":"ned","vx":0,"vy":0}',
                           b'{"seq":1e400,"stamp":1,"source":"s","frame":"ned","vx":0,"vy":0}'])
    d = {'seq': rnum(rng), 'stamp': rnum(rng), 'source': rng.choice(['s', '', 'x' * 500, 3, None]),
         'frame': rng.choice(['ned', 'ned', 'NED', 'body', '', None, 1]), 'vx': rnum(rng),
         'vy': rnum(rng)}
    if rng.random() < 0.5:
        d['alt'] = rnum(rng)
    for k in list(d):
        if rng.random() < 0.05:
            del d[k]
    if rng.random() < 0.05:
        d = rng.choice([[d], 'str', 1, None])
    try:
        return json.dumps(d).encode()
    except (TypeError, ValueError):
        return b'{}'


def fuzz_parse(rng, ctx):
    data = gen_packet(rng)
    try:
        req = Request.parse(data)
    except CAUGHT_BY_SUPERVISOR:
        ctx['parse_rejected'] += 1
        return None
    except BaseException as exc:                       # noqa: BLE001 - this is what we hunt
        raise RuntimeError(f'uncaught {type(exc).__name__} for packet {data[:120]!r}') from exc
    ctx['parse_accepted'] += 1
    assert req.frame == 'ned' and all(math.isfinite(x) for x in (req.stamp, req.vx, req.vy))
    # feed accepted request through the core with a fresh stamp and a healthy vehicle
    req.stamp = ctx['now']
    v = healthy_vehicle(rng)
    ctx['state'], o = core.step(ctx['state'], ctx['now'], v, req, ctx['L'])
    check_out(core.to_vehicle(v), o, ctx['L'])
    return req


# ------------------------------------------------------------------ bridge
def healthy_vehicle(rng):
    return Vehicle(heartbeat_age=0.05, pos_age=0.02, home_known=True, armed=True, in_air=True,
                   mode='OFFBOARD', pos_n=rng.uniform(-9, 9), pos_e=rng.uniform(-13, 13),
                   alt=rng.uniform(0, 8), vel_n=0.0, vel_e=0.0, yaw=0.0, battery_pct=80,
                   battery_age=0.1, gps_fix=3, satellites=12, gps_h_acc=0.8, gps_v_acc=1.2, gps_age=0.2)


def fuzz_bridge(rng, ctx):
    v = healthy_vehicle(rng)
    for name in ('heartbeat_age', 'pos_age', 'pos_n', 'pos_e', 'alt', 'vel_n', 'vel_e', 'yaw',
                 'battery_pct', 'mode', 'armed', 'in_air', 'home_known', 'battery_age',
                 'battery_warn', 'gps_fix', 'satellites', 'gps_h_acc', 'gps_v_acc', 'gps_age'):
        if rng.random() < 0.15:
            setattr(v, name, rnum(rng) if name != 'mode' else rng.choice(['OFFBOARD', 'POSCTL', '', None, 5]))
    req = None
    if rng.random() < 0.9:
        req = Request(1, ctx['now'] - rng.choice([0, 0, 0.05, 0.5, -0.1]), 'f', 'ned',
                      rng.uniform(-30, 30), rng.uniform(-30, 30),
                      rng.choice([None, rng.uniform(-100, 100)]))
    ctx['now'] += rng.choice([0.05, 0.05, 0.01, 0.3, 2.0])
    if rng.random() < 0.01:
        ctx['state'] = core.init()
    cv = core.to_vehicle(v)
    cg = core.to_gnss(v)
    for x in (cv.heartbeatAge, cv.posAge, cv.posN, cv.posE, cv.alt, cv.batteryPct, cv.batteryAge,
              cg.fixType, cg.numSv, cg.hAcc, cg.vAcc, cg.age):
        assert isinstance(x, int) and not isinstance(x, bool), f'non-int {x!r} from {v}'
    assert isinstance(cv.batteryWarn, bool)
    ctx['state'], o = core.step(ctx['state'], ctx['now'], v, req, ctx['L'], ctx.get('G'))
    check_out(cv, o, ctx['L'])
    ctx['phases'][core.phase_name(o.phase)] = ctx['phases'].get(core.phase_name(o.phase), 0) + 1


# ------------------------------------------------------------------ config
LIMIT_FIELDS = [f.name for f in fields(Limits)]


def fuzz_config(rng, ctx):
    data = {}
    for name in rng.sample(LIMIT_FIELDS, rng.randint(0, len(LIMIT_FIELDS))):
        default = getattr(Limits(), name)
        if isinstance(default, tuple):
            lo, hi = sorted([rng.uniform(-30, 5), rng.uniform(-5, 30)])
            data[name] = rng.choice([[lo, hi], [hi, lo], [rnum(rng), rnum(rng)], [1.0]])
        elif isinstance(default, bool):
            data[name] = rng.choice([True, False])
        else:
            data[name] = rng.choice([default * rng.uniform(0.1, 3), default, rnum(rng),
                                     default * rng.uniform(0.9, 1.1)])
    try:
        limits = load_limits(data)
    except (ValueError, TypeError):
        ctx['config_rejected'] += 1
        return
    ctx['config_accepted'] += 1
    L = core.to_limits(limits)
    assert not core.config_problems(limits)
    s, now = core.init(), 1000.0
    for _ in range(200):                               # short flight with the accepted limits
        now += 0.05
        v = healthy_vehicle(rng)
        req = Request(1, now, 'f', 'ned', rng.uniform(-5, 5), rng.uniform(-5, 5))
        s, o = core.step(s, now, v, req, L)
        check_out(core.to_vehicle(v), o, L)


def where(exc):
    tb = traceback.extract_tb(exc.__traceback__)
    cause = exc.__cause__ or exc.__context__
    if cause is not None:
        tb = traceback.extract_tb(cause.__traceback__) or tb
        exc = cause
    last = tb[-1] if tb else None
    return type(exc).__name__, f'{Path(last.filename).name}:{last.lineno}' if last else '?'


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--hours', type=float, default=3.0)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--out', default=str(REPO / 'logs' / 'experiments' / 'fuzz'))
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    sys.setrecursionlimit(3000)
    stage = load_stage(REPO / 'generated' / 'SITL' / 'configs' / 'stage.toml')
    ctx = {'L': core.to_limits(stage.limits), 'G': core.to_gnss_limits(stage.gnss),
           'state': core.init(), 'now': 1000.0, 'phases': {},
           'parse_rejected': 0, 'parse_accepted': 0, 'config_rejected': 0, 'config_accepted': 0}
    rng = random.Random(args.seed)
    targets = [('parse', fuzz_parse, 4), ('bridge', fuzz_bridge, 5), ('config', fuzz_config, 1)]
    weights = [w for *_, w in targets]
    runs = {t: 0 for t, *_ in targets}
    findings = {}
    end = time.monotonic() + args.hours * 3600
    last_report = time.monotonic()
    while time.monotonic() < end:
        name, fn, _ = rng.choices(targets, weights)[0]
        runs[name] += 1
        try:
            fn(rng, ctx)
        except BaseException as exc:                   # noqa: BLE001
            if isinstance(exc, KeyboardInterrupt):
                break
            kind, loc = where(exc)
            key = f'{name}|{kind}|{loc}'
            sev = ('HIGH: kills the supervisor' if name == 'parse' else
                   'HIGH: proven property broken' if isinstance(exc, PropertyViolation) else
                   'LOW: bad config refused, but with an unclear error' if name == 'config' else 'MEDIUM')
            f = findings.setdefault(key, {'target': name, 'severity': sev, 'exception': kind, 'at': loc, 'count': 0,
                                          'property_violation': isinstance(exc, PropertyViolation),
                                          'example': str(exc)[:400]})
            f['count'] += 1
            if f['count'] == 1:
                print(f'NEW FINDING {key}: {str(exc)[:200]}', flush=True)
            ctx['state'] = core.init()
        if time.monotonic() - last_report > 300:
            last_report = time.monotonic()
            print(f'{time.strftime("%H:%M:%S")} runs={runs} findings={len(findings)}', flush=True)
            dump(out, args, runs, ctx, findings)
    dump(out, args, runs, ctx, findings)


def dump(out, args, runs, ctx, findings):
    stats = {k: ctx[k] for k in ('parse_rejected', 'parse_accepted', 'config_rejected', 'config_accepted', 'phases')}
    (out / 'results.json').write_text(json.dumps({'seed': args.seed, 'hours': args.hours, 'runs': runs,
                                                  'stats': stats, 'findings': list(findings.values())}, indent=1))
    md = ['# Fuzzing', '', f'seed {args.seed}, budget {args.hours} h', '',
          f'- inputs: {sum(runs.values()):,} ({", ".join(f"{k} {v:,}" for k, v in runs.items())})',
          f'- requests accepted / rejected: {stats["parse_accepted"]:,} / {stats["parse_rejected"]:,}',
          f'- configs accepted / rejected: {stats["config_accepted"]:,} / {stats["config_rejected"]:,}',
          f'- phases seen (bridge): {stats["phases"]}',
          f'- distinct findings: {len(findings)} '
          f'(property violations: {sum(f["property_violation"] for f in findings.values())})', '']
    if findings:
        md += ['| target | severity | exception | at | count | example |', '|---|---|---|---|---|---|']
        md += [f'| {f["target"]} | {f["severity"]} | {f["exception"]} | {f["at"]} | {f["count"]} | '
               f'{f["example"][:150].replace("|", "/")} |' for f in findings.values()]
    (out / 'summary.md').write_text('\n'.join(md) + '\n')


if __name__ == '__main__':
    main()
