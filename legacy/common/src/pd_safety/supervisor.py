"""L3 supervisor process: the ONLY process that sends setpoints to PX4.

  requesters --UDP 127.0.0.1:request_port--> supervisor --MAVLink--> PX4
  supervisor --UDP status (JSON)--> 127.0.0.1:status_ports (tracker, mission, fault_inject)

On SIGINT/SIGTERM or crash the loop simply stops sending; PX4 handles the rest.
"""
import argparse
import json
import socket
import signal
import sys
import time
from pathlib import Path

from pd_safety.blackbox import Blackbox, write_pid
from pd_safety.config import load_stage
from pd_safety.link import open_link
from pd_safety.messages import Request
from pd_safety.supervisor_core import Phase, Supervisor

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
            except (ValueError, KeyError, TypeError) as exc:
                rejected.append(f'malformed: {exc}')
                continue
            if req.seq <= self.last_seq.get(req.source, -1):
                rejected.append(f'{req.source}: non-increasing seq {req.seq}')
                continue
            self.last_seq[req.source] = req.seq
            if self.latest is None or req.stamp >= self.latest.stamp:
                self.latest = req


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--config', required=True)
    ap.add_argument('--connection', help='override [link].connection')
    args = ap.parse_args()
    stage = load_stage(args.config)
    gate = preflight_gate(stage)
    if gate:
        print(f'NO-GO: {gate}', file=sys.stderr)
        return 2

    limits = stage.limits
    bb = Blackbox(stage.logs_dir, 'supervisor')
    write_pid(stage.logs_dir, 'supervisor')
    bb.write('config', stage=stage.name, path=str(stage.path), limits=limits.__dict__,
             link=stage.link)
    link = open_link(stage, args.connection)
    inbox = RequestInbox(stage.udp['request_port'])
    out_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    status_ports = list(stage.udp['status_ports'])
    core = Supervisor(limits)

    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append('SIGINT'))
    signal.signal(signal.SIGTERM, lambda *_: stop.append('SIGTERM'))
    print(f'[supervisor] stage={stage.name} link={args.connection or stage.link["connection"]} '
          f'max_xy={limits.max_xy_speed} fence N{limits.fence_north} E{limits.fence_east} '
          f'alt[{limits.alt_min},{limits.alt_max}]', flush=True)

    period = 1.0 / limits.rate_hz
    next_t = time.monotonic()
    last_snapshot = 0.0
    sent = 0
    try:
        while not stop:
            now = time.monotonic()
            link.poll()
            link.maintain(now)
            for r in inbox.drain():
                bb.write('reject', reason=r)
            v = link.vehicle(now)
            out = core.step(now, v, inbox.latest)
            if out.command:
                c = out.command
                link.send_velocity_ned(c.vn, c.ve, c.vd, c.yaw)
                sent += 1
            for e in out.events:
                print(f'[supervisor] {e}', flush=True)
                bb.write('phase', event=e, vehicle=v.summary())
            for text in link.drain_texts():
                print(f'[px4] {text}', flush=True)
                bb.write('px4_text', text=text)

            req = inbox.latest
            cmd = out.command.__dict__ if out.command else None
            status = {'t': now, 'phase': out.phase.value, 'reason': out.reason,
                      'vehicle': v.summary(), 'command': cmd,
                      'shadow': out.shadow.__dict__ if out.shadow else None,
                      'request': {'source': req.source, 'age': round(now - req.stamp, 3),
                                  'note': req.note} if req else None,
                      'limits': {'max_xy_speed': limits.max_xy_speed,
                                 'alt_target': limits.alt_target}}
            payload = json.dumps(status).encode()
            for port in status_ports:
                out_sock.sendto(payload, ('127.0.0.1', port))
            active = out.phase in (Phase.ACTIVE, Phase.BRAKING)
            if active or now - last_snapshot >= 1.0:
                bb.write('tick', phase=out.phase.value, reason=out.reason, vehicle=v.summary(),
                         command=cmd, shadow=status['shadow'], request=status['request'])
                last_snapshot = now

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
        bb.write('exit', message=msg, phase=core.phase.value)
        bb.close()
        Path(stage.logs_dir / 'supervisor.pid').unlink(missing_ok=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
