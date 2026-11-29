"""L3 supervisor process: the ONLY process that sends setpoints to PX4.

Every cycle is exactly: read inputs -> SafetyCore.Step (Dafny-verified) -> send what it
returned, or nothing. This file makes no decision of its own. Its loop is the one modelled by
SafetyTrace.Run, whose lemmas hold for any input sequence.

  requesters --UDP 127.0.0.1:request_port--> supervisor --MAVLink--> PX4
  supervisor --UDP status (JSON)--> 127.0.0.1:status_ports (tracker, mission, fault_inject)

On SIGINT/SIGTERM or crash the loop stops sending; PX4's offboard-loss failsafe takes over.
"""
import argparse
import json
import signal
import socket
import sys
import time
from pathlib import Path

from pd_safety import core
from pd_safety.blackbox import Blackbox, write_pid
from pd_safety.config import load_stage
from pd_safety.link import open_link
from pd_safety.messages import Request

PREFLIGHT_FILE = 'preflight-ok.json'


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
    out_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    status_ports = list(stage.udp['status_ports'])
    state = core.init()

    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append('SIGINT'))
    signal.signal(signal.SIGTERM, lambda *_: stop.append('SIGTERM'))
    print(f'[supervisor] stage={stage.name} link={args.connection or stage.link["connection"]} '
          f'max_xy={limits.max_xy_speed} fence N{limits.fence_north} E{limits.fence_east} '
          f'alt[{limits.alt_min},{limits.alt_max}] gnss={"required" if stage.gnss.required else "off"} '
          f'(decisions: Dafny GnssGate.StepG -> SafetyCore.Step)', flush=True)

    period = 1.0 / limits.rate_hz
    next_t = time.monotonic()
    last_cycle = next_t
    last_snapshot, sent = 0.0, 0
    last_phase, last_reason = None, None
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
            for text in link.drain_texts():
                print(f'[px4] {text}', flush=True)
                bb.write('px4_text', text=text)
            shadow = core.command_si(out.shadow)
            status = {'t': now, 'phase': phase, 'reason': reason, 'vehicle': v.summary(),
                      'command': cmd, 'shadow': shadow,
                      'request': {'source': req.source, 'age': round(now - req.stamp, 3),
                                  'note': req.note} if req else None,
                      'limits': {'max_xy_speed': limits.max_xy_speed,
                                 'alt_target': limits.alt_target}}
            payload = json.dumps(status).encode()
            for port in status_ports:
                out_sock.sendto(payload, ('127.0.0.1', port))
            if phase in ('ACTIVE', 'BRAKING') or now - last_snapshot >= 1.0:
                bb.write('tick', phase=phase, reason=reason, vehicle=v.summary(),
                         command=cmd, shadow=shadow, request=status['request'])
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
