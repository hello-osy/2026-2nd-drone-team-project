"""Write a stage's PX4 params file into the flight controller, then read every value back.

  bash generated/<stage>/scripts/params.sh            # show what would change (dry run)
  bash generated/<stage>/scripts/params.sh --write    # write, verify, back up old values
  bash generated/<stage>/scripts/params.sh --write --reboot

Only exact numeric lines are written. Rules such as ">0" or "TODO" are listed for you to set
in QGroundControl (e.g. RC_MAP_KILL_SW needs your RC channel, BAT1_V_DIV needs calibration).
Refuses while armed. Previous values go to <logs>/params-backup-<time>.csv.
"""
import argparse
import math
import sys
import time

from pd_safety.config import load_stage
from pd_safety.link import open_link
from pd_safety.preflight import parse_params

# Changes to these only take effect after a reboot.
REBOOT_PREFIXES = ('SYS_', 'MAV_', 'SER_', 'UXRCE_', 'EKF2_', 'SDLOG_', 'BAT1_N_CELLS', 'CA_')


def same(a, b):
    return math.isclose(float(a), float(b), rel_tol=1e-4, abs_tol=1e-4)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True)
    ap.add_argument('--connection')
    ap.add_argument('--write', action='store_true', help='actually write (default: dry run)')
    ap.add_argument('--reboot', action='store_true', help='reboot PX4 after writing')
    args = ap.parse_args()
    stage = load_stage(args.config)
    params_file = stage.path.parent / stage.preflight.get('params_file', 'px4.params')
    link = open_link(stage, args.connection)
    if not link.wait_heartbeat(15):
        sys.exit('no PX4 heartbeat')
    end = time.monotonic() + 2
    while time.monotonic() < end:
        link.poll()
        link.maintain()
        time.sleep(0.05)
    if link.vehicle().armed:
        sys.exit('refused: vehicle is ARMED. Disarm first.')

    changes, manual, missing, failed = [], [], [], []
    for name, expected in parse_params(params_file):
        try:
            target = float(expected)
        except ValueError:
            manual.append((name, expected))
            continue
        current, ptype = link.get_param_typed(name)
        if current is None:
            missing.append(name)
        elif not same(current, target):
            changes.append((name, current, target, ptype))

    print(f'{params_file.name}: {len(changes)} to change, {len(manual)} to set by hand, '
          f'{len(missing)} unknown to this firmware')
    for name, cur, tgt, _ in changes:
        print(f'  {name:<18} {cur} -> {tgt:g}')
    if not args.write:
        print('\nDry run. Add --write to apply.')
    else:
        backup = stage.logs_dir / f'params-backup-{time.strftime("%Y%m%d-%H%M%S")}.csv'
        backup.write_text('name,old,new\n' + ''.join(f'{n},{c},{t:g}\n' for n, c, t, _ in changes))
        for name, cur, tgt, ptype in changes:
            got = link.set_param(name, tgt, ptype)
            ok = got is not None and same(got, tgt)
            print(f'  {"OK  " if ok else "FAIL"} {name:<18} now {got}')
            if not ok:
                failed.append(name)
        print(f'\nold values saved to {backup}')
        if failed:
            print(f'FAILED to set: {failed}')
        needs_reboot = [n for n, *_ in changes if n.startswith(REBOOT_PREFIXES)]
        if needs_reboot:
            print(f'reboot needed for: {", ".join(needs_reboot)}')
            if args.reboot and not link.vehicle().armed:
                link.command_long(246, 1)       # MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN: reboot autopilot
                print('reboot command sent')
    if manual:
        print('\nset by hand (QGroundControl > Parameters):')
        for name, rule in manual:
            print(f'  {name:<18} {rule}')
    if missing:
        print(f'\nnot in this firmware: {", ".join(missing)}')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
