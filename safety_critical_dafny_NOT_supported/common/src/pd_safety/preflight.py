"""Go / No-Go check before every flight.

1. Stage config is valid.
2. PX4 parameters match configs/<params file> (single source of truth, versioned in git).
3. Fences are nested: supervisor fence < PX4 geofence, supervisor speed < PX4 speed limit
   (decided by the Dafny-verified SafetyConfig.NestedInPx4).
4. Vehicle state: disarmed, battery, position estimate, home, GPS, RC (per stage).
GO writes logs/preflight-ok.json, which supervisor.py requires when [preflight].required.

Params file syntax (one per line):  NAME  EXPECTED  # comment
  EXPECTED: number (exact) | >N | >=N | <N | <=N | !=N | TODO (always fails: fill it in)
"""
import argparse
import json
import math
import operator
import sys
import time
from pathlib import Path

from pd_safety import core
from pd_safety.config import load_stage
from pd_safety.link import open_link
from pd_safety.supervisor import PREFLIGHT_FILE

OPS = {'>=': operator.ge, '<=': operator.le, '!=': operator.ne, '>': operator.gt,
       '<': operator.lt}


def parse_params(path):
    rules = []
    for n, line in enumerate(Path(path).read_text().splitlines(), 1):
        line = line.split('#', 1)[0].strip()
        if not line:
            continue
        parts = line.split()
        if len(parts) != 2:
            raise ValueError(f'{path}:{n}: expected "NAME EXPECTED"')
        rules.append((parts[0], parts[1]))
    return rules


def check_value(actual, expected):
    """Returns (ok, explanation)."""
    if expected.upper() == 'TODO':
        return False, 'TODO: decide this value in the params file'
    if actual is None:
        return False, 'no answer from PX4 (name typo or older firmware?)'
    for sym, fn in OPS.items():
        if expected.startswith(sym):
            target = float(expected[len(sym):])
            return fn(actual, target), f'{actual} {sym} {target}'
    target = float(expected)
    return math.isclose(float(actual), target, rel_tol=1e-4, abs_tol=1e-4), f'{actual} == {target}'


def apply_env_values(path):
    """PX4_PARAM_* exports for SITL (only exact numeric expectations)."""
    out = []
    for name, expected in parse_params(path):
        try:
            float(expected)
        except ValueError:
            continue
        out.append(f'PX4_PARAM_{name}={expected}')
    return out


class Report:
    def __init__(self):
        self.rows = []

    def add(self, ok, item, detail):
        self.rows.append((ok, item, detail))
        print(f'  {"OK  " if ok else "FAIL"}  {item:<28} {detail}', flush=True)

    @property
    def go(self):
        return all(ok for ok, _, _ in self.rows)


PILOT_INPUTS = {                      # pilot_input -> rules its params file must contain
    'rc': {'RC_MAP_KILL_SW': '>0'},     # an RC kill switch
    'joystick': {'COM_RC_IN_MODE': '1'},  # QGC gamepad only; the kill is a QGC button
}


def pilot_input_check(pf, rules):
    """(ok, item, detail): the params file matches the stage's pilot input. With a gamepad there
    is no RC kill switch, so RC_MAP_KILL_SW must not be required; with RC it must be. A mismatch
    means someone switched one file and forgot the other."""
    if not pf.get('require_rc', True):
        return True, 'pilot input', 'not required (require_rc = false)'
    kind = pf.get('pilot_input', 'rc')
    if kind not in PILOT_INPUTS:
        return False, 'pilot input', f'unknown pilot_input {kind!r} (rc | joystick)'
    rules = dict(rules)
    missing = [f'{n} {v}' for n, v in PILOT_INPUTS[kind].items() if rules.get(n) != v]
    if kind == 'joystick' and 'RC_MAP_KILL_SW' in rules:
        missing.append('no RC_MAP_KILL_SW rule (there is no RC)')
    if missing:
        return False, f'pilot input ({kind})', 'params file needs: ' + ', '.join(missing)
    return True, f'pilot input ({kind})', 'params file matches'


def position_check(pf, pos_ok):
    """(ok, item, detail) for the position row. A manual_only stage (indoor without a flow
    sensor) needs the position to be INVALID: then core.telemetry_valid keeps the supervisor
    from ever consenting to OFFBOARD. A valid position there means the stage config no longer
    matches the hardware (e.g. a flow sensor was added) and must be reviewed first."""
    if pf.get('manual_only', False):
        return (not pos_ok, 'position (manual-only)',
                'valid: hardware changed? review limits, then set manual_only = false' if pos_ok
                else 'invalid, as required: no OFFBOARD possible (shadow mode only)')
    return (pos_ok, 'telemetry valid (verified)',
            'valid' if pos_ok else 'invalid (EKF not converged / no home / flow sensor?)')


def nesting_checks(stage, params, report):
    """Supervisor envelope strictly inside PX4's limits: decided by SafetyConfig.NestedInPx4."""
    l = stage.limits
    gf_h, gf_v = params.get('GF_MAX_HOR_DIST'), params.get('GF_MAX_VER_DIST')
    vmax = params.get('MPC_XY_VEL_MAX')
    if None in (gf_h, gf_v, vmax):
        report.add(False, 'nested in PX4 limits', 'GF_MAX_HOR_DIST / GF_MAX_VER_DIST / '
                   'MPC_XY_VEL_MAX must be in the params file')
        return
    corner = math.hypot(max(map(abs, l.fence_north)), max(map(abs, l.fence_east)))
    ok = core.nested_in_px4(l, float(gf_h), float(gf_v), float(vmax))
    report.add(ok, 'nested in PX4 limits (verified)',
               f'fence corner {corner:.1f} m < GF_MAX_HOR_DIST {gf_h}; top '
               f'{l.alt_max + l.alt_margin:.1f} m < GF_MAX_VER_DIST {gf_v}; '
               f'{l.max_xy_speed} m/s < MPC_XY_VEL_MAX {vmax}')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True)
    ap.add_argument('--connection')
    ap.add_argument('--print-env', action='store_true',
                    help='print PX4_PARAM_* lines for SITL and exit')
    args = ap.parse_args()
    stage = load_stage(args.config)          # raises on invalid limits
    pf = stage.preflight
    params_file = stage.path.parent / pf.get('params_file', 'px4.params')
    if args.print_env:
        print('\n'.join(apply_env_values(params_file)))
        return 0

    ok_file = stage.logs_dir / PREFLIGHT_FILE
    ok_file.unlink(missing_ok=True)
    report = Report()
    print(f'Preflight: stage={stage.name} params={params_file.name}')
    report.add(True, 'stage config', f'{stage.path.name} valid')

    link = open_link(stage, args.connection)
    if not link.wait_heartbeat(15):
        report.add(False, 'PX4 heartbeat', 'none within 15 s (cable, port, baud, MAV_1_*?)')
        print('\nNO-GO')
        return 1
    report.add(True, 'PX4 heartbeat', f'system {link.target_system}, mode {link.mode}')
    end = time.monotonic() + 3.0               # collect telemetry
    while time.monotonic() < end:
        link.poll()
        link.maintain()
        time.sleep(0.05)

    report.add(*pilot_input_check(pf, parse_params(params_file)))
    params = {}
    for name, expected in parse_params(params_file):
        actual = link.get_param(name)
        params[name] = actual
        ok, detail = check_value(actual, expected)
        report.add(ok, name, detail)
    nesting_checks(stage, params, report)

    v = link.vehicle()
    report.add(not v.armed, 'disarmed', 'armed!' if v.armed else 'yes')
    min_bat = float(pf.get('min_battery_pct', 80))
    if v.battery_pct is None:
        report.add(not pf.get('require_battery', True), 'battery', 'no battery data')
    else:
        report.add(v.battery_pct >= min_bat, 'battery', f'{v.battery_pct:.0f}% (min {min_bat:.0f}%)')
    report.add(*position_check(pf, core.telemetry_valid(v, stage.limits)))
    if pf.get('require_gps', False):
        min_sat = int(pf.get('min_satellites', 10))
        report.add(v.gps_fix >= 3 and v.satellites >= min_sat, 'GPS',
                   f'fix {v.gps_fix}, {v.satellites} sats (min 3D, {min_sat})')
    if pf.get('require_rc', True):
        joystick = pf.get('pilot_input', 'rc') == 'joystick'
        report.add(v.rc_ok is True, 'pilot input live' if joystick else 'RC receiver',
                   {True: 'healthy', False: 'unhealthy',
                    None: 'not reported (QGC joystick on and sending?)' if joystick
                    else 'not reported'}[v.rc_ok])

    if stage.limits.require_sticks:
        # The core reads the sticks in ACTIVE (altitude nudge, take-over) and refuses to be
        # ready without them: check here that PX4 really sends them to us.
        fresh = v.stick_age <= stage.limits.telemetry_timeout
        report.add(fresh, 'pilot sticks (MANUAL_CONTROL)',
                   f'throttle {v.stick_z:+.2f}, roll/pitch/yaw {v.stick_move:.2f}' if fresh
                   else 'no stick report from PX4 (transmitter on? RC calibrated?)')

    if report.go:
        ok_file.write_text(json.dumps({'time': time.time(), 'config': str(stage.path),
                                       'rows': [r[1] for r in report.rows]}))
        print(f'\nGO  ({ok_file.name} valid {pf.get("max_age_s", 900)} s)')
        return 0
    print('\nNO-GO: fix every FAIL line above. Do not fly.')
    return 1


if __name__ == '__main__':
    sys.exit(main())
