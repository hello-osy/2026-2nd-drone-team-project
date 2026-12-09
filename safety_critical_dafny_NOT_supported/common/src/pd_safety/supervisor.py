"""L3 supervisor process: the ONLY process that sends setpoints to PX4.

Every cycle is exactly: read inputs -> SafetyCore.Step (Dafny-verified) -> send what it
returned, or nothing. This file makes no decision of its own. Its loop is the one modelled by
SafetyTrace.Run, whose lemmas hold for any input sequence.

  requesters --UDP 127.0.0.1:request_port--> supervisor --MAVLink--> PX4
  supervisor --UDP status (JSON)--> 127.0.0.1:status_ports (tracker, mission, fault_inject)
  supervisor --STATUSTEXT--> PX4 --(MAV_1_FORWARD)--> telemetry radio --> QGC   (phase changes)
  tracker --UDP 127.0.0.1:flow_port--> supervisor --OPTICAL_FLOW_RAD--> PX4   ([flow] forward)
                                                   --ODOMETRY (EV velocity)--> PX4  ([flow] ev)
      (the supervisor owns the serial link, so sensor data rides along; it is not a decision
       input and FlowInbox only validates and relays it)

On SIGINT/SIGTERM or crash the loop stops sending; PX4's offboard-loss failsafe takes over.
"""
import argparse
import json
import math
import signal
import socket
import sys
import time
from pathlib import Path

from pd_safety import core
from pd_safety.blackbox import Blackbox, write_pid
from pd_safety.config import load_stage
from pd_safety.flow_ev import FlowToVelocity
from pd_safety.link import open_link
from pd_safety.messages import Request

PREFLIGHT_FILE = 'preflight-ok.json'
ON_GROUND = 1                               # MAV_LANDED_STATE_ON_GROUND


NOTICE, WARNING = 5, 4                      # MAV_SEVERITY_*


class Announcer:
    """Tells the pilot (QGC, over the telemetry radio) what the supervisor decided, so that the
    hand-over needs no video link: "READY" = OFFBOARD may be switched on now. It only reports
    what SafetyCore.Step returned; it decides nothing. At most one line per `min_interval`
    seconds (the radio is slow); when the state changes faster, the latest one is sent."""

    def __init__(self, min_interval=1.0):
        self.min_interval = min_interval
        self.said, self.last_sent = None, -math.inf

    @staticmethod
    def line(phase, reason):
        """(severity, text <= 50 chars) for a supervisor state."""
        if phase == 'STANDBY':
            if reason == 'Ready':
                return NOTICE, 'Supervisor READY: OFFBOARD allowed'
            return WARNING, f'Supervisor NOT ready: {reason}'[:50]
        if phase == 'ACTIVE':
            return NOTICE, 'Supervisor ACTIVE: tracking'
        if phase == 'BRAKING':
            return WARNING, f'Supervisor BRAKING: {reason}'[:50]
        if phase == 'LATCHED':
            return WARNING, f'Supervisor LATCHED: {reason}'[:50]
        return NOTICE, 'Supervisor idle (disarmed)'

    def update(self, now, phase, reason):
        """The line to send in this cycle, or None."""
        line = self.line(phase, reason)
        if line == self.said or now - self.last_sent < self.min_interval:
            return None
        self.said, self.last_sent = line, now
        return line


def preflight_gate(stage):
    if not stage.preflight.get('required', False):
        return None
    path = stage.logs_dir / PREFLIGHT_FILE
    max_age = float(stage.preflight.get('max_age_s', 900))
    try:
        data = json.loads(path.read_text())
    except (OSError, ValueError):
        return f'no preflight GO found ({path}); run scripts/preflight.sh'
    age = time.time() - float(data.get('time', 0))
    if age > max_age:
        return f'preflight GO is {age:.0f}s old (> {max_age:.0f}s); run it again'
    if data.get('config') != str(stage.path):
        return 'preflight GO was produced for a different config'
    return None


class RequestInbox:
    """Latest valid request; sequence numbers are tracked per source."""
    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', port))
        self.sock.setblocking(False)
        self.last_seq = {}
        self.latest = None

    def drain(self):
        rejected = []
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                return rejected
            try:
                req = Request.parse(data)
            except Exception as exc:        # noqa: BLE001 - no packet may ever stop the supervisor
                rejected.append(f'malformed: {type(exc).__name__}: {str(exc)[:100]}')
                continue
            if req.seq <= self.last_seq.get(req.source, -1):
                rejected.append(f'{req.source}: non-increasing seq {req.seq}')
                continue
            self.last_seq[req.source] = req.seq
            if self.latest is None or req.stamp >= self.latest.stamp:
                self.latest = req


class FlowInbox:
    """Down-camera flow samples from the tracker ([flow] forward = true), passed to PX4 as
    OPTICAL_FLOW_RAD and, with an `ev` converter ([flow] ev = true), also as an external-vision
    body velocity (flow_ev.py). A sensor pass-through: it never touches the core's inputs or
    outputs. Anything malformed, implausible or older than max_age is dropped (counted, not
    sent); an EV conversion that fails (no height, no gyro, low quality) only skips the EV send."""
    POS_FRESH_S = 0.3                       # local z older than this: no height, no EV

    def __init__(self, port, max_age=0.3, ev=None):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', port))
        self.sock.setblocking(False)
        self.max_age = float(max_age)
        self.ev = ev
        self.sent = self.dropped = self.ev_sent = self.ev_skipped = 0
        self.last_t = -math.inf
        self.last_ev = None                 # (v_forward, v_right, sd, h) of the last EV send

    @staticmethod
    def check(d, now, max_age, last_t):
        """Returns (dt_us, x, y, q, t) or a rejection reason (str)."""
        if not isinstance(d, dict):
            return 'not an object'
        try:
            t, dt_us, x, y, q = (float(d['t']), d['dt_us'], float(d['x']), float(d['y']), d['q'])
        except (KeyError, TypeError, ValueError):
            return 'missing or non-numeric field'
        if isinstance(dt_us, bool) or not isinstance(dt_us, int) or not 1000 <= dt_us <= 500_000:
            return f'dt_us {dt_us!r} out of 1000..500000'
        if isinstance(q, bool) or not isinstance(q, int) or not 0 <= q <= 255:
            return f'quality {q!r} out of 0..255'
        if not all(math.isfinite(v) for v in (t, x, y)) or abs(x) > 1.0 or abs(y) > 1.0:
            return 'flow not finite or > 1 rad per sample'
        if not 0 <= now - t <= max_age:
            return f'stale ({now - t:.3f} s)'
        if t <= last_t:
            return 'not newer than the last sample'
        return dt_us, x, y, q, t

    def _send_ev(self, link, now, t, dt_us, x, y, q):
        """Returns None when sent, else the reason it was skipped."""
        pos_fresh = link.fresh('LOCAL_POSITION_NED', now, self.POS_FRESH_S)
        z = link.local[2] if pos_fresh else None
        self.ev.update_ground(z, link.landed_state == ON_GROUND and not link.armed)
        r = self.ev.convert(t, dt_us, x, y, q, z, link.gyro)
        if isinstance(r, str):
            self.ev_skipped += 1
            return r
        v_fwd, v_right, sd, _ = r
        link.send_vision_velocity_body(v_fwd, v_right, sd, min(100, q * 100 // 255))
        self.ev_sent += 1
        self.last_ev = tuple(round(v, 3) for v in r)
        return None

    def forward(self, link, now):
        """Send every valid queued sample. Returns the rejection reasons (for the blackbox)."""
        rejected = []
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                return rejected
            try:
                d = json.loads(data.decode())
            except ValueError:
                d = None
            r = self.check(d, now, self.max_age, self.last_t)
            if isinstance(r, str):
                self.dropped += 1
                rejected.append(r)
                continue
            dt_us, x, y, q, self.last_t = r
            link.send_optical_flow(dt_us, x, y, q)
            self.sent += 1
            if self.ev is not None:
                skip = self._send_ev(link, now, self.last_t, dt_us, x, y, q)
                if skip:
                    rejected.append(f'ev: {skip}')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True)
    ap.add_argument('--connection', help='override [link].connection')
    args = ap.parse_args()
    stage = load_stage(args.config)          # limits checked by SafetyConfig.Problems
    gate = preflight_gate(stage)
    if gate:
        print(f'NO-GO: {gate}', file=sys.stderr)
        return 2

    limits = stage.limits
    core_limits = core.to_limits(limits)
    core_gnss = core.to_gnss_limits(stage.gnss)
    bb = Blackbox(stage.logs_dir, 'supervisor')
    write_pid(stage.logs_dir, 'supervisor')
    bb.write('config', stage=stage.name, path=str(stage.path), limits=limits.__dict__,
             gnss=stage.gnss.__dict__, link=stage.link)
    link = open_link(stage, args.connection)
    inbox = RequestInbox(stage.udp['request_port'])
    flow_cfg = stage.raw.get('flow', {})
    ev = (FlowToVelocity(flow_cfg['cam_height'], flow_cfg['gyro_lag_s'],
                         flow_cfg.get('ev_min_quality', 50))
          if flow_cfg.get('forward', False) and flow_cfg.get('ev', False) else None)
    flow = (FlowInbox(stage.udp['flow_port'], flow_cfg.get('max_age', 0.3), ev)
            if flow_cfg.get('forward', False) else None)
    flow_rejects = []
    out_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    status_ports = list(stage.udp['status_ports'])
    state = core.init()

    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append('SIGINT'))
    signal.signal(signal.SIGTERM, lambda *_: stop.append('SIGTERM'))
    print(f'[supervisor] stage={stage.name} link={args.connection or stage.link["connection"]} '
          f'max_xy={limits.max_xy_speed} fence N{limits.fence_north} E{limits.fence_east} '
          f'alt[{limits.alt_min},{limits.alt_max}] gnss={"required" if stage.gnss.required else "off"} '
          f'(decisions: Dafny GnssGate.StepG -> SafetyCore.Step)'
          f'{" flow->PX4 on :" + str(stage.udp["flow_port"]) if flow else ""}'
          f'{" (+EV velocity)" if ev else ""}', flush=True)

    period = 1.0 / limits.rate_hz
    next_t = time.monotonic()
    last_cycle = next_t
    last_snapshot, sent = 0.0, 0
    last_phase, last_reason = None, None
    announcer = Announcer()
    try:
        while not stop:
            # ---- read (clock AFTER receiving, so no message looks like it is from the future)
            gap = time.monotonic() - last_cycle
            if gap > limits.telemetry_timeout:
                # Blind for longer than our own freshness limit (process paused, overloaded):
                # what is queued is the OLDEST state (the full UDP buffer dropped the newest),
                # so forget it; the core then sees no fresh link and latches if it was active.
                link.discard()
                bb.write('stall', gap_s=round(gap, 3))
                print(f'[supervisor] loop stalled {gap:.2f} s: queued telemetry discarded', flush=True)
            link.poll()
            for r in inbox.drain():
                bb.write('reject', reason=r)
            now = time.monotonic()
            if flow:
                flow_rejects += flow.forward(link, now)
            last_cycle = now
            link.maintain(now)
            v = link.vehicle(now)
            req = inbox.latest
            # ---- decide (verified)
            state, out = core.step(state, now, v, req, core_limits, core_gnss)
            # ---- act
            cmd = core.command_si(out.cmd)
            if cmd:
                link.send_velocity_ned(cmd['vn'], cmd['ve'], cmd['vd'], cmd['yaw'])
                sent += 1
            # ---- report
            phase, reason = core.phase_name(out.phase), core.reason_text(out.reason)
            if (phase, reason) != (last_phase, last_reason):
                event = f'{last_phase} -> {phase}: {reason}'
                print(f'[supervisor] {event}', flush=True)
                bb.write('phase', event=event, vehicle=v.summary())
                last_phase, last_reason = phase, reason
            say = announcer.update(now, phase, reason)
            if say and v.link_ok:
                link.send_statustext(say[1], say[0])
            for text in link.drain_texts():
                print(f'[px4] {text}', flush=True)
                bb.write('px4_text', text=text)
            shadow = core.command_si(out.shadow)
            status = {'t': now, 'phase': phase, 'reason': reason, 'vehicle': v.summary(),
                      'command': cmd, 'shadow': shadow,
                      'request': {'source': req.source, 'age': round(now - req.stamp, 3),
                                  'note': req.note} if req else None,
                      'alt_lock': state.altLock / 1000.0,       # altitude held in ACTIVE (m)
                      'limits': {'max_xy_speed': limits.max_xy_speed,
                                 'alt_target': limits.alt_target},
                      'flow': {'sent': flow.sent, 'dropped': flow.dropped,
                               'ev_sent': flow.ev_sent, 'ev_skipped': flow.ev_skipped,
                               'ev_last': flow.last_ev} if flow else None}
            payload = json.dumps(status).encode()
            for port in status_ports:
                out_sock.sendto(payload, ('127.0.0.1', port))
            if phase in ('ACTIVE', 'BRAKING') or now - last_snapshot >= 1.0:
                bb.write('tick', phase=phase, reason=reason, vehicle=v.summary(),
                         command=cmd, shadow=shadow, request=status['request'],
                         flow=status['flow'])
                if flow_rejects:            # summarised once a second, never per sample
                    bb.write('flow_reject', count=len(flow_rejects), last=flow_rejects[-1])
                    flow_rejects = []
                last_snapshot = now
            # ---- pace
            next_t += period
            delay = next_t - time.monotonic()
            if delay < -2 * period:
                bb.write('overrun', late_s=round(-delay, 3))
                next_t = time.monotonic()
            elif delay > 0:
                time.sleep(delay)
    finally:
        msg = (f'supervisor stopped ({stop[0] if stop else "exception"}) after {sent} setpoints;'
               ' setpoints stop now -> PX4 offboard-loss action if it was in OFFBOARD')
        print(f'[supervisor] {msg}', flush=True)
        bb.write('exit', message=msg, phase=last_phase)
        bb.close()
        Path(stage.logs_dir / 'supervisor.pid').unlink(missing_ok=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
