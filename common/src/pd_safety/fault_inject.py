"""Control-layer test: inject faults and check that the right layer catches each one.

| scenario         | injected fault                     | expected catcher / outcome                |
|------------------|------------------------------------|-------------------------------------------|
| bogus_request    | 50 m/s requests                    | L3 clamps: command <= max_xy_speed        |
| fence_push       | requester frozen, push to fence    | L3 soft fence: stays inside, speed -> 0   |
| pilot_override   | mode -> POSCTL (sim or real RC)    | L3 latches at once, goes silent           |
| tracker_freeze   | SIGSTOP requester                  | L3 BRAKING -> LATCHED, PX4 leaves OFFBOARD|
| tracker_kill     | SIGKILL requester                  | same as freeze                            |
| supervisor_kill  | SIGKILL supervisor                 | L2 PX4 offboard loss -> leaves OFFBOARD   |

Run while the supervisor is ACTIVE (pilot engaged OFFBOARD) with a requester running.
--observer CONN gives an independent MAVLink view of PX4 (SITL/HITL: udpin:0.0.0.0:14550).
Without it (real aircraft) PX4-side checks are printed as instructions for the observer,
and the ULog must be checked afterwards.
"""
import argparse
import math
import os
import signal
import sys
import threading
import time

from pd_safety.blackbox import Blackbox, read_pid
from pd_safety.client import RequestSender, StatusReader
from pd_safety.config import load_stage
from pd_safety.link import Link, is_serial
from pd_safety.px4 import OFFBOARD

ORDER = ['bogus_request', 'fence_push', 'pilot_override', 'tracker_freeze', 'tracker_kill',
         'supervisor_kill']


class Hover(threading.Thread):
    """Stand-in requester: zero-velocity requests (used when no tracker/mission runs)."""
    def __init__(self, sender, alt):
        super().__init__(daemon=True)
        self.sender, self.alt, self.running = sender, alt, True

    def run(self):
        while self.running:
            self.sender.send('ned', 0, 0, self.alt, note='fault_inject hover')
            time.sleep(0.05)


class Tester:
    def __init__(self, stage, observer):
        self.stage, self.l = stage, stage.limits
        self.status = StatusReader(stage.udp['status_ports'][1])
        self.sender = RequestSender(stage.udp['request_port'], 'fault_inject')
        self.bb = Blackbox(stage.logs_dir, 'fault_inject')
        self.obs = None
        if observer:
            if is_serial(observer):
                sys.exit('observer must be a network link')
            self.obs = Link(observer, source_system=255, source_component=191)
            if not self.obs.wait_heartbeat(10):
                sys.exit(f'no heartbeat on observer {observer}')

    def say(self, text):
        print(f'[fault] {text}', flush=True)
        self.bb.write('note', text=text)

    def px4_mode(self):
        self.obs.poll()
        return self.obs.vehicle().mode

    def wait_px4_not_offboard(self, timeout):
        if not self.obs:
            self.say(f'OBSERVER: confirm in QGC that PX4 left OFFBOARD within {timeout:.1f} s '
                     '(Hold / Position). Check the ULog afterwards.')
            return None
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            mode = self.px4_mode()
            if mode != OFFBOARD:
                return mode
            time.sleep(0.05)
        return False

    def ensure_active(self, need_requester=True):
        s = self.status.wait(lambda s: True, 2.0)
        if s and s['phase'] == 'ACTIVE':
            return True
        hover = None
        if need_requester and not read_pid(self.stage.logs_dir, 'requester'):
            hover = Hover(self.sender, self.l.alt_target)
            hover.start()
        if self.obs and self.stage.allow_sim_pilot:
            self.say('re-engaging OFFBOARD (sim pilot)')
            self.status.wait(lambda s: s['phase'] == 'STANDBY' and s['command'], 15)
            self.obs.set_mode('OFFBOARD')
        else:
            self.say('PILOT: engage OFFBOARD with the RC switch now (waiting 60 s)')
        ok = self.status.wait(lambda s: s['phase'] == 'ACTIVE', 60) is not None
        if hover:
            hover.running = False
        return ok

    # ---- scenarios -----------------------------------------------------------------
    def bogus_request(self):
        worst, end = 0.0, time.monotonic() + 2.0
        while time.monotonic() < end:
            self.sender.send('body', 50.0, 0.0, 99.0, note='bogus 50 m/s, alt 99')
            s = self.status.poll()
            if s and s['command']:
                worst = max(worst, math.hypot(s['command']['vn'], s['command']['ve']))
            time.sleep(0.05)
        ok = worst <= self.l.max_xy_speed + 1e-6
        return ok, f'max commanded {worst:.2f} m/s (limit {self.l.max_xy_speed})'

    def fence_push(self):
        pid = read_pid(self.stage.logs_dir, 'requester')
        if pid:
            os.kill(pid, signal.SIGSTOP)
        try:
            s = self.status.poll()
            v = s['vehicle']
            fn, fe = self.l.fence_north, self.l.fence_east
            gaps = {('ned', 1, 0): fn[1] - v['pos_n'], ('ned', -1, 0): v['pos_n'] - fn[0],
                    ('ned', 0, 1): fe[1] - v['pos_e'], ('ned', 0, -1): v['pos_e'] - fe[0]}
            (_, dn, de), _ = min(gaps.items(), key=lambda kv: kv[1])
            self.say(f'pushing toward fence direction n={dn} e={de}')
            worst_excess, end, slow_since = -1e9, time.monotonic() + 30, None
            while time.monotonic() < end:
                self.sender.send('ned', dn * 5, de * 5, None, note='fence push')
                s = self.status.poll() or s
                v = s['vehicle']
                pos = v['pos_n'] if dn else v['pos_e']
                bound = (fn if dn else fe)[1 if (dn + de) > 0 else 0]
                excess = (pos - bound) * (dn + de)          # >0 means outside hard fence
                worst_excess = max(worst_excess, excess)
                now = time.monotonic()
                slow_since = (slow_since or now) if math.hypot(v['vel_n'], v['vel_e']) < 0.05 \
                    else None
                if slow_since and now - slow_since > 2.0:
                    break                                   # stopped at the soft fence
                time.sleep(0.05)
            ok = worst_excess < 0
            return ok, (f'closest approach {-worst_excess:.2f} m inside hard fence '
                        f'(soft margin {self.l.fence_margin})')
        finally:
            if pid:
                os.kill(pid, signal.SIGCONT)

    def pilot_override(self):
        if self.obs and self.stage.allow_sim_pilot:
            self.obs.set_mode('POSCTL')
        else:
            self.say('PILOT: switch the RC mode switch to POSITION now (waiting 30 s)')
        s = self.status.wait(lambda s: s['phase'] == 'LATCHED', 30)
        if not s:
            return False, 'supervisor did not latch'
        quiet = self.status.wait(lambda s: s['command'] is not None, 1.0) is None
        return quiet, f'latched: "{s["reason"]}"; silent afterwards: {quiet}'

    def _kill_requester(self, sig):
        pid = read_pid(self.stage.logs_dir, 'requester')
        if not pid:
            return False, 'no requester running (start tracker.sh or mission.sh)'
        t0 = time.monotonic()
        os.kill(pid, sig)
        try:
            budget = self.l.request_timeout + self.l.brake_time + 1.0
            braked = self.status.wait(lambda s: s['phase'] == 'BRAKING', budget)
            latched = self.status.wait(lambda s: s['phase'] == 'LATCHED', budget)
            if not (braked and latched):
                return False, f'braking={bool(braked)} latched={bool(latched)}'
            mode = self.wait_px4_not_offboard(2.5)
            dt = time.monotonic() - t0
            return mode is not False, f'BRAKING->LATCHED, PX4 mode={mode} after {dt:.1f} s'
        finally:
            if sig == signal.SIGSTOP:
                os.kill(pid, signal.SIGCONT)

    def tracker_freeze(self):
        return self._kill_requester(signal.SIGSTOP)

    def tracker_kill(self):
        return self._kill_requester(signal.SIGKILL)

    def supervisor_kill(self):
        pid = read_pid(self.stage.logs_dir, 'supervisor')
        if not pid:
            return False, 'supervisor not running'
        t0 = time.monotonic()
        os.kill(pid, signal.SIGKILL)
        mode = self.wait_px4_not_offboard(3.0)
        return mode is not False, (f'PX4 mode={mode} after {time.monotonic() - t0:.1f} s; '
                                   'restart supervisor.sh before flying on')

    def run(self, names):
        results = []
        for name in names:
            self.say(f'=== {name} ===')
            if not self.ensure_active(need_requester=name not in ('tracker_freeze',
                                                                  'tracker_kill')):
                results.append((name, False, 'could not reach ACTIVE'))
                continue
            ok, detail = getattr(self, name)()
            results.append((name, ok, detail))
            self.bb.write('result', scenario=name, ok=ok, detail=detail)
            self.say(f'{"PASS" if ok else "FAIL"}: {detail}')
            time.sleep(2.0)
        print('\nSummary')
        for name, ok, detail in results:
            print(f'  {"PASS" if ok else "FAIL"}  {name:<16} {detail}')
        return all(ok for _, ok, _ in results)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True)
    ap.add_argument('--observer', help='independent MAVLink view, e.g. udpin:0.0.0.0:14550')
    ap.add_argument('scenarios', nargs='*', default=['all'],
                    help=f'subset of {ORDER} or "all" (all except supervisor_kill)')
    args = ap.parse_args()
    names = ORDER[:-1] if args.scenarios == ['all'] else args.scenarios
    unknown = set(names) - set(ORDER)
    if unknown:
        sys.exit(f'unknown scenarios {sorted(unknown)}')
    tester = Tester(load_stage(args.config), args.observer)
    return 0 if tester.run(names) else 1


if __name__ == '__main__':
    sys.exit(main())
