"""Control-layer test: inject faults and check that the right layer catches each one.

| scenario         | injected fault                     | expected catcher / outcome                |
|------------------|------------------------------------|-------------------------------------------|
| bogus_request    | 50 m/s requests                    | L3 clamps: command <= max_xy_speed        |
| fence_push       | requester frozen, push to fence    | L3 soft fence: stays inside, speed -> 0   |
| pilot_override   | mode -> POSCTL (sim or real RC)    | L3 latches at once, goes silent           |
| tracker_freeze   | SIGSTOP requester                  | L3 BRAKING -> LATCHED, PX4 leaves OFFBOARD|
| tracker_kill     | SIGKILL requester                  | same as freeze                            |
| supervisor_kill  | SIGKILL supervisor                 | L2 PX4 offboard loss -> leaves OFFBOARD   |
| supervisor_freeze| SIGSTOP supervisor, then SIGCONT   | L2 leaves OFFBOARD; L3 stays silent after |
| gps_loss         | sim GPS: no fix (SIM_GPS_USED = 0) | L3 GNSS gate brakes; PX4 leaves OFFBOARD  |
| rc_loss          | RC signal disappears               | L1/L2 PX4 RC-loss failsafe; L3 latches    |
| kill_switch      | forced disarm in the air (e-stop)  | L0/L1 motors off; L3 DISARMED, silent     |

gps_loss, rc_loss and kill_switch are simulation-only (simulated GPS, emulated RC,
forced disarm in the air). rc_loss and kill_switch end the flight (Return / fall): run them
last and restart the simulator. On the real aircraft the PX4 side of RC loss and the kill
switch is checked on the bench with props OFF (flight_indoor checklist).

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
         'supervisor_kill', 'supervisor_freeze', 'gps_loss', 'rc_loss', 'kill_switch']
DEFAULT = ORDER[:5]              # "all": the scenarios that leave the vehicle flying
SIM_ONLY = {'gps_loss', 'rc_loss', 'kill_switch'}   # need PX4 failure injection / end the flight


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
        self.hover = None                  # stand-in requester kept on during a KEEP_HOVER scenario
        self.bb = Blackbox(stage.logs_dir, 'fault_inject')
        self.obs = None
        if observer:
            if is_serial(observer):
                sys.exit('observer must be a network link')
            self.obs = Link(observer, source_system=255, source_component=191)
            if not self.obs.wait_heartbeat(10):
                sys.exit(f'no heartbeat on observer {observer}')
            if stage.allow_sim_pilot:
                # SITL/HITL: the observer is also the ground station. Without GCS heartbeats
                # PX4 reports "connection to ground station lost" and starts its own failsafe
                # in the middle of a scenario.
                threading.Thread(target=self._gcs_heartbeat, daemon=True).start()

    def _gcs_heartbeat(self):
        from pymavlink import mavutil
        m = mavutil.mavlink
        while True:
            self.obs.mav.heartbeat_send(m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, 0, 0,
                                        m.MAV_STATE_ACTIVE)
            time.sleep(0.5)

    def say(self, text):
        print(f'[fault] {text}', flush=True)
        self.bb.write('note', text=text)

    def px4_mode(self):
        """PX4's CURRENT mode. The observer is not read while a scenario waits on the
        supervisor, so its UDP buffer fills with old messages and drops new ones: throw the
        backlog away and wait for a heartbeat that arrives after that."""
        self.obs.discard()
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            self.obs.poll()
            if 'HEARTBEAT' in self.obs.seen:
                return self.obs.vehicle().mode
            time.sleep(0.02)
        return 'UNKNOWN'

    def wait_px4_not_offboard(self, timeout):
        if not self.obs:
            self.say(f'OBSERVER: confirm in QGC that PX4 left OFFBOARD within {timeout:.1f} s '
                     '(Hold / Position). Check the ULog afterwards.')
            return None
        self.obs.discard()                     # only heartbeats sent from now on count
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.obs.poll()                    # read continuously: the buffer never fills
            if 'HEARTBEAT' in self.obs.seen and self.obs.vehicle().mode != OFFBOARD:
                return self.obs.vehicle().mode
            time.sleep(0.02)
        return False

    # scenarios that need a live requester for their whole run (not just to reach ACTIVE):
    # rc_loss waits 4 s in ACTIVE before cutting RC. If the mission already exited (it exits
    # after a latch), the stand-in hover must keep running or the supervisor brakes on
    # RequestStale and PX4 leaves OFFBOARD before RC loss is even injected.
    KEEP_HOVER = {'rc_loss'}

    def ensure_active(self, need_requester=True, keep_hover=False):
        """Bring the supervisor to ACTIVE. With keep_hover the stand-in requester (if one was
        needed) stays on in self.hover; run() stops it after the scenario."""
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
        if hover and keep_hover and ok:
            self.hover = hover
        elif hover:
            hover.running = False
        return ok

    # ---- scenarios -----------------------------------------------------------------
    def bogus_request(self):
        worst, end = 0.0, time.monotonic() + 2.0
        while time.monotonic() < end:
            self.sender.send('ned', 50.0, 0.0, 99.0, note='bogus 50 m/s, alt 99')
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
            # SITL has no RC, so PX4 refuses POSCTL; HOLD is the same "pilot left OFFBOARD"
            # event for the supervisor.
            self.obs.set_mode('HOLD')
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

    def supervisor_freeze(self):
        """A hung supervisor (alive, not sending): PX4 must not keep flying the last setpoint,
        and after it resumes the supervisor must not start sending motion again."""
        pid = read_pid(self.stage.logs_dir, 'supervisor')
        if not pid:
            return False, 'supervisor not running'
        t0 = time.monotonic()
        os.kill(pid, signal.SIGSTOP)
        try:
            mode = self.wait_px4_not_offboard(3.0)
        finally:
            os.kill(pid, signal.SIGCONT)
        dt = time.monotonic() - t0
        s = self.status.wait(lambda s: s['phase'] in ('LATCHED', 'STANDBY', 'DISARMED'), 3.0)
        moving = self.status.wait(lambda s: s['command'] and math.hypot(s['command']['vn'],
                                                                        s['command']['ve']) > 1e-6, 2.0)
        ok = mode is not False and s is not None and moving is None
        return ok, (f'PX4 mode={mode} after {dt:.1f} s; after resume phase='
                    f'{s["phase"] if s else None}, motion sent: {moving is not None}')

    def gps_loss(self):
        """SITL: the Gazebo bridge reports "no fix" while SIM_GPS_USED < 4 (PX4's failure
        injection does not cover GPS in gz SITL). Whichever layer reacts first, the supervisor
        must stop forwarding: its GNSS gate (Fault(PosInvalid)) or PX4's own position-loss
        failsafe (ModeChanged)."""
        from pymavlink import mavutil
        m = mavutil.mavlink
        if not self.stage.gnss.required:
            return True, 'SKIP: [gnss] required = false on this stage'
        old, ptype = self.obs.get_param_typed('SIM_GPS_USED')
        if old is None:
            return False, 'SIM_GPS_USED not readable (not a gz SITL?)'
        t0 = time.monotonic()
        if self.obs.set_param('SIM_GPS_USED', 0, ptype or m.MAV_PARAM_TYPE_INT32) != 0:
            return False, 'could not set SIM_GPS_USED = 0'
        try:
            budget = self.stage.gnss.max_age + self.l.brake_time + 2.0
            stopped = self.status.wait(lambda s: s['phase'] in ('BRAKING', 'LATCHED'), budget)
            latched = self.status.wait(lambda s: s['phase'] == 'LATCHED', budget)
            mode = self.wait_px4_not_offboard(3.0)
            dt = time.monotonic() - t0
            quiet = latched is not None and self.status.wait(
                lambda s: s['command'] and math.hypot(s['command']['vn'], s['command']['ve']) > 1e-6,
                1.0) is None
            ok = bool(stopped and latched) and quiet and mode is not False
            return ok, (f'first reaction {stopped["phase"] + " " + stopped["reason"] if stopped else None}; '
                        f'LATCHED={bool(latched)}, no motion after: {quiet}, PX4 mode={mode} after {dt:.1f} s')
        finally:
            self.obs.set_param('SIM_GPS_USED', old, ptype or m.MAV_PARAM_TYPE_INT32)
            self.say(f'SIM_GPS_USED restored to {old:g}; waiting 10 s for the fix and EKF to settle')
            time.sleep(10.0)

    def rc_loss(self):
        """SITL: MAVLink MANUAL_CONTROL stands in for the RC receiver (sticks centred), then
        stops. PX4's RC-loss failsafe (COM_RC_LOSS_T, NAV_RCL_ACT) must take the vehicle out
        of OFFBOARD and the supervisor must latch and go silent."""
        stop = []

        def rc():
            while not stop:
                self.obs.mav.manual_control_send(self.obs.target_system, 0, 0, 500, 0, 0)
                time.sleep(0.05)
        th = threading.Thread(target=rc, daemon=True)
        th.start()
        time.sleep(4.0)                                    # PX4 now sees an RC signal
        if self.px4_mode() != OFFBOARD:
            stop.append(1)
            return False, f'PX4 left OFFBOARD when RC appeared ({self.px4_mode()})'
        t0 = time.monotonic()
        stop.append(1)                                     # RC lost
        mode = self.wait_px4_not_offboard(3.0)
        s = self.status.wait(lambda s: s['phase'] == 'LATCHED', 3.0)
        quiet = s is not None and self.status.wait(lambda s: s['command'] is not None, 1.0) is None
        dt = time.monotonic() - t0
        return (mode is not False and quiet,
                f'PX4 mode={mode} after {dt:.1f} s; supervisor {s["reason"] if s else "not latched"}, '
                f'silent: {quiet}. Restart the simulator before flying on')

    def kill_switch(self):
        from pymavlink import mavutil
        m = mavutil.mavlink
        t0 = time.monotonic()
        self.obs.command_long(m.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)   # forced disarm in air
        s = self.status.wait(lambda s: s['phase'] == 'DISARMED', 3.0)
        quiet = s is not None and self.status.wait(lambda s: s['command'] is not None, 1.0) is None
        dt = time.monotonic() - t0
        return quiet, (f'supervisor {s["phase"] if s else "not disarmed"} after {dt:.1f} s, silent: '
                       f'{quiet}. Vehicle fell: restart the simulator')

    def run(self, names):
        results = []
        for name in names:
            self.say(f'=== {name} ===')
            if name in SIM_ONLY and not (self.obs and self.stage.allow_sim_pilot):
                results.append((name, True, 'SKIP: simulation only'))
                continue
            if not self.ensure_active(need_requester=name not in ('tracker_freeze',
                                                                  'tracker_kill'),
                                      keep_hover=name in self.KEEP_HOVER):
                results.append((name, False, 'could not reach ACTIVE'))
                continue
            try:
                ok, detail = getattr(self, name)()
            finally:
                if self.hover:
                    self.hover.running = False
                    self.hover = None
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
                    help=f'subset of {ORDER} or "all" ({DEFAULT})')
    args = ap.parse_args()
    names = DEFAULT if args.scenarios == ['all'] else args.scenarios
    unknown = set(names) - set(ORDER)
    if unknown:
        sys.exit(f'unknown scenarios {sorted(unknown)}')
    tester = Tester(load_stage(args.config), args.observer)
    return 0 if tester.run(names) else 1


if __name__ == '__main__':
    sys.exit(main())
