"""Local waypoint mission (a requester, like the tracker).

Waypoints are [north, east, alt] in metres relative to home, so the same mission works
indoors (optical flow, no GPS) and outdoors. Progress only advances while the supervisor is
ACTIVE, i.e. after the pilot engaged OFFBOARD. After the last waypoint it hovers until
Ctrl+C; then requests stop and the supervisor brakes and hands control back.
"""
import argparse
import math
import signal
import sys
import time

from pd_safety.blackbox import Blackbox, write_pid
from pd_safety.client import RequestSender, StatusReader
from pd_safety.config import load_stage


def validate(stage, waypoints):
    l = stage.limits
    problems = []
    for i, (n, e, a) in enumerate(waypoints):
        if not (l.fence_north[0] + l.fence_margin <= n <= l.fence_north[1] - l.fence_margin
                and l.fence_east[0] + l.fence_margin <= e <= l.fence_east[1] - l.fence_margin):
            problems.append(f'waypoint {i} {n, e} outside the soft fence')
        if not l.alt_min <= a <= l.alt_max:
            problems.append(f'waypoint {i} altitude {a} outside [{l.alt_min}, {l.alt_max}]')
    return problems


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--config', required=True)
    args = ap.parse_args()
    stage = load_stage(args.config)
    cfg = stage.mission
    waypoints = [tuple(float(x) for x in wp) for wp in cfg.get('waypoints', [])]
    if not waypoints:
        sys.exit('no [mission].waypoints in config')
    problems = validate(stage, waypoints)
    if problems:
        sys.exit('mission refused: ' + '; '.join(problems))
    speed = min(float(cfg.get('speed', 0.3)), stage.limits.max_xy_speed)
    radius = float(cfg.get('accept_radius', 0.3))
    hold_s = float(cfg.get('hold_s', 3.0))
    kp = float(cfg.get('kp', 0.8))

    sender = RequestSender(stage.udp['request_port'], 'mission')
    status = StatusReader(stage.udp['status_ports'][0])
    bb = Blackbox(stage.logs_dir, 'mission')
    write_pid(stage.logs_dir, 'requester')
    bb.write('mission', waypoints=waypoints, speed=speed)
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))

    i, arrived_at, was_active = 0, None, False
    print(f'[mission] {len(waypoints)} waypoints, {speed} m/s. Engage OFFBOARD to start.')
    while not stop:
        s = status.poll()
        time.sleep(0.05)
        if s is None:
            continue                       # supervisor silent/dead: send nothing
        phase, v = s['phase'], s['vehicle']
        if phase == 'LATCHED' and was_active:
            print(f'[mission] supervisor latched: {s["reason"]}. Pilot has control. Exiting.')
            bb.write('latched', reason=s['reason'])
            break
        n, e, a = waypoints[min(i, len(waypoints) - 1)]
        dn, de = n - v['pos_n'], e - v['pos_e']
        dist = math.hypot(dn, de)
        if i >= len(waypoints):
            sender.send('ned', 0.0, 0.0, a, note='done: hovering')
            continue
        scale = min(1.0, speed / max(kp * dist, 1e-6))
        sender.send('ned', kp * dn * scale, kp * de * scale, a, note=f'wp {i} d={dist:.2f}')
        if phase != 'ACTIVE':
            continue                       # shadow: requests logged by supervisor, no progress
        was_active = True
        if dist < radius and abs(v['alt'] - a) < 0.3:
            arrived_at = arrived_at or time.monotonic()
            if time.monotonic() - arrived_at >= hold_s:
                print(f'[mission] waypoint {i} reached')
                bb.write('waypoint', index=i, vehicle=v)
                i, arrived_at = i + 1, None
                if i == len(waypoints):
                    print('[mission] done: hovering. Ctrl+C or take control with RC.')
        else:
            arrived_at = None
    bb.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
