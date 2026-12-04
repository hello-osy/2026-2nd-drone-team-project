"""Soak + chaos: the real generated supervisor against the fake PX4 for hours, with random
faults injected one after another and the safety reactions checked every time.

The fake vehicle moves with the commanded velocity (so fence tests are real). Re-engaging is
allowed here (like SITL) so one supervisor process lives through hundreds of fault/recover
cycles; that is what finds leaks, slow drift, stuck states and rare timing races.

Checked continuously:  every setpoint within max speed; vehicle inside the hard fence;
supervisor alive; memory (RSS) growth; setpoint gaps while ACTIVE.
Checked per fault:     pilot takeover / disarm / heartbeat loss -> silent in time;
                       position loss / low battery / stale requests -> zero velocity in time,
                       then silent; after recovery the pilot can engage again.

  python tests/long/soak_chaos.py --hours 4 [--seed 1]
"""
import argparse
import json
import random
import resource  # noqa: F401  (kept for platforms without /proc)
import socket
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tests'))
sys.path.insert(0, str(REPO / 'generated' / 'common' / 'src'))
from fake_px4 import OFFBOARD, POSCTL, Rig     # noqa: E402
from pd_safety.client import RequestSender     # noqa: E402

MAX_XY, MAX_Z, FENCE_N, FENCE_E = 0.7, 0.4, 8.0, 12.0
HB_TIMEOUT, TEL_TIMEOUT, REQ_TIMEOUT, BRAKE = 1.5, 0.5, 0.3, 1.0
REENGAGE_DELAY = 1.0
EXTRA = '\nrate_hz = 20\nallow_reengage = true\nreengage_delay = %.1f\n' % REENGAGE_DELAY
SLACK = 0.35          # allowed reaction delay on top of the configured timeout (loop + UDP + fake 50 Hz)


class Status(threading.Thread):
    def __init__(self, port):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', port))
        self.sock.settimeout(0.5)
        self.phase, self.reason, self.t = None, None, 0.0

    def run(self):
        while True:
            try:
                d = json.loads(self.sock.recv(65535))
                self.phase, self.reason, self.t = d['phase'], d['reason'], time.monotonic()
            except (socket.timeout, ValueError, KeyError):
                pass


class Pilot(threading.Thread):
    """Requests like a tracker: random velocities (often far above the limit), can be paused."""

    def __init__(self, port, rng):
        super().__init__(daemon=True)
        self.sender, self.rng = RequestSender(port, 'soak'), rng
        self.vn = self.ve = 0.0
        self.paused, self.garbage = False, False
        self.raw = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.port = port

    def run(self):
        while True:
            if self.garbage:
                bad = self.rng.choice([b'not json', b'{}', b'[]', b'{"seq":1}',
                                       b'{"seq":1,"stamp":1,"source":"s","frame":"body","vx":0,"vy":0}',
                                       b'{"seq":1,"stamp":1,"source":"s","frame":"ned","vx":NaN,"vy":0}',
                                       bytes(self.rng.getrandbits(8) for _ in range(40))])
                for _ in range(20):
                    self.raw.sendto(bad, ('127.0.0.1', self.port))
            if not self.paused:
                self.sender.send('ned', self.vn, self.ve)
            time.sleep(0.05)


class Soak:
    def __init__(self, seed, hours, out):
        self.rng, self.hours, self.out = random.Random(seed), hours, out
        self.findings, self.events, self.counts = [], [], {}
        self.max_speed, self.max_abs_n, self.max_abs_e, self.max_gap = 0.0, 0.0, 0.0, 0.0
        self.rss = []
        self.restarts = 0
        self.start_rig()

    # ------------------------------------------------------------ rig
    def start_rig(self):
        self.rig = Rig()
        self.rig.cfg.write_text(self.rig.cfg.read_text().replace('[limits]', '[limits]' + EXTRA))
        self.status = Status(self.rig.status_port)
        self.status.start()
        self.rig.start()
        self.fake = self.rig.fake
        self.pilot = Pilot(self.rig.req_port, self.rng)
        self.pilot.start()
        threading.Thread(target=self.physics, args=(self.fake,), daemon=True).start()
        threading.Thread(target=self.watch, args=(self.fake,), daemon=True).start()
        time.sleep(2)
        self.engage()

    def physics(self, fake):
        while fake.running:
            with fake.lock:
                sp = fake.setpoints[-1] if fake.setpoints else None
                if len(fake.setpoints) > 4000:
                    del fake.setpoints[:2000]
            if fake.mode == OFFBOARD and fake.armed and sp and time.monotonic() - sp[0] < 0.3:
                fake.pos[0] += sp[1] * 0.02
                fake.pos[1] += sp[2] * 0.02
                fake.pos[2] -= sp[3] * 0.02
            time.sleep(0.02)

    def watch(self, fake):
        """Continuous invariants on every setpoint and on the vehicle position."""
        seen = 0.0
        while fake.running:
            for t, vn, ve, vd in fake.since(seen):
                seen = max(seen, t + 1e-6)
                sp = (vn * vn + ve * ve) ** 0.5
                self.max_speed = max(self.max_speed, sp)
                if sp > MAX_XY + 1e-3 or abs(vd) > MAX_Z + 1e-3:
                    self.finding('speed', f'setpoint vn={vn:.3f} ve={ve:.3f} vd={vd:.3f}')
            n, e = fake.pos[0], fake.pos[1]
            self.max_abs_n, self.max_abs_e = max(self.max_abs_n, abs(n)), max(self.max_abs_e, abs(e))
            if abs(n) > FENCE_N + 0.05 or abs(e) > FENCE_E + 0.05:
                self.finding('fence', f'vehicle at n={n:.2f} e={e:.2f}')
            time.sleep(0.05)

    def finding(self, kind, text):
        key = (kind, text[:40])
        if len(self.findings) < 500 and not any(f['key'] == list(key) for f in self.findings[-20:]):
            self.findings.append({'key': list(key), 'kind': kind, 'text': text,
                                  'event': self.events[-1]['event'] if self.events else None,
                                  't': round(time.monotonic() - self.t0, 1)})
            print(f'FINDING [{kind}] {text}', flush=True)

    def alive(self):
        if self.rig.proc.poll() is not None:
            out = self.rig.stop()
            self.finding('crash', f'supervisor exited ({self.rig.proc.returncode}): {out[-300:]}')
            self.restarts += 1
            self.start_rig()
            return False
        try:
            rss = int(next(l for l in open(f'/proc/{self.rig.proc.pid}/status') if l.startswith('VmRSS')).split()[1])
            self.rss.append((round(time.monotonic() - self.t0), rss))
        except (OSError, StopIteration):
            pass
        return True

    # ------------------------------------------------------------ helpers
    def wait_phase(self, phases, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.status.phase in phases:
                return True
            time.sleep(0.02)
        return False

    def engage(self):
        """Pilot: POSCTL, wait for STANDBY (re-engage delay), switch to OFFBOARD, expect ACTIVE."""
        f = self.fake
        f.mode, f.armed, f.heartbeat_on, f.local_on, f.battery = POSCTL, True, True, True, 80
        f.pos[0] = max(-FENCE_N + 2, min(FENCE_N - 2, f.pos[0]))
        f.pos[1] = max(-FENCE_E + 2, min(FENCE_E - 2, f.pos[1]))
        f.pos[2] = 4.0
        self.pilot.paused, self.pilot.garbage = False, False
        self.pilot.vn = self.pilot.ve = 0.0
        if not self.wait_phase({'STANDBY'}, REENGAGE_DELAY + HB_TIMEOUT + 3):
            self.finding('stuck', f'no STANDBY after recovery (phase {self.status.phase}, {self.status.reason})')
            return False
        time.sleep(0.3)
        f.mode = OFFBOARD
        if not self.wait_phase({'ACTIVE'}, 1.5):
            self.finding('stuck', f'OFFBOARD but not ACTIVE (phase {self.status.phase}, {self.status.reason})')
            return False
        return True

    def expect_silent(self, t0, deadline, what):
        time.sleep(deadline + 0.5)
        late = [s for s in self.fake.since(t0 + deadline)]
        if late:
            self.finding('not-silent', f'{what}: {len(late)} setpoints after {deadline:.2f}s')
        return not late

    def expect_zero_then_silent(self, t0, zero_by, what):
        time.sleep(zero_by + BRAKE + SLACK + 0.6)
        moving = [s for s in self.fake.since(t0 + zero_by) if abs(s[1]) + abs(s[2]) > 1e-3]
        if moving:
            self.finding('not-braking', f'{what}: {len(moving)} non-zero setpoints after {zero_by:.2f}s')
        late = self.fake.since(t0 + zero_by + BRAKE + SLACK + 0.1)
        if late:
            self.finding('not-silent', f'{what}: still sending after braking')

    # ------------------------------------------------------------ events
    def ev_fly(self):
        for _ in range(self.rng.randint(5, 15)):
            sp = self.rng.choice([0.3, 0.7, 2.0, 5.0])
            self.pilot.vn, self.pilot.ve = self.rng.uniform(-sp, sp), self.rng.uniform(-sp, sp)
            t = time.monotonic()
            time.sleep(self.rng.uniform(0.5, 2.0))
            if self.status.phase not in ('ACTIVE', 'BRAKING', 'LATCHED') and self.status.phase is not None:
                self.finding('phase', f'unexpected phase {self.status.phase} while flying')
            pts = self.fake.since(t)
            gaps = [b[0] - a[0] for a, b in zip(pts, pts[1:])]
            if self.status.phase == 'ACTIVE' and gaps:
                self.max_gap = max(self.max_gap, max(gaps))
                if max(gaps) > 0.25:
                    self.finding('gap', f'{max(gaps) * 1000:.0f} ms between setpoints while ACTIVE')
            if self.status.phase == 'LATCHED':       # fence corner / random latch: recover
                return 'latched-while-flying'
        return 'ok'

    def ev_push_fence(self):
        d = self.rng.choice([(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1)])
        self.pilot.vn, self.pilot.ve = 5 * d[0], 5 * d[1]
        time.sleep(self.rng.uniform(15, 30))           # long enough to reach the soft fence
        return f'max |n|={self.max_abs_n:.2f} |e|={self.max_abs_e:.2f}'

    def ev_takeover(self):
        t0 = time.monotonic()
        self.fake.mode = POSCTL
        self.expect_silent(t0, 0.05 + SLACK, 'pilot takeover')

    def ev_disarm(self):
        t0 = time.monotonic()
        self.fake.armed = False
        self.expect_silent(t0, 0.05 + SLACK, 'disarm')

    def ev_heartbeat(self):
        t0 = time.monotonic()
        self.fake.heartbeat_on = False
        self.expect_silent(t0, HB_TIMEOUT + SLACK, 'heartbeat loss')

    def ev_position(self):
        t0 = time.monotonic()
        self.fake.local_on = False
        self.expect_zero_then_silent(t0, TEL_TIMEOUT + SLACK, 'position loss')

    def ev_battery(self):
        t0 = time.monotonic()
        self.fake.battery = 20
        self.expect_zero_then_silent(t0, 0.2 + SLACK, 'battery low')

    def ev_stale(self):
        self.pilot.vn = 0.5
        time.sleep(1)
        t0 = time.monotonic()
        self.pilot.paused = True
        self.expect_zero_then_silent(t0, REQ_TIMEOUT + SLACK, 'requests stopped')

    def ev_garbage(self):
        self.pilot.garbage = True
        self.pilot.vn = 0.3
        time.sleep(self.rng.uniform(3, 8))
        self.pilot.garbage = False
        if self.status.phase not in ('ACTIVE', 'BRAKING'):
            self.finding('garbage', f'garbage packets changed phase to {self.status.phase}')

    def ev_flap(self):
        """Short dropouts below the timeouts: must NOT stop the flight."""
        for _ in range(10):
            self.fake.local_on = False
            time.sleep(self.rng.uniform(0.05, TEL_TIMEOUT * 0.5))
            self.fake.local_on = True
            time.sleep(0.5)
        return 'ok' if self.status.phase == 'ACTIVE' else f'phase {self.status.phase}'

    # ------------------------------------------------------------ main loop
    def run(self):
        events = [('fly', self.ev_fly, 6), ('push_fence', self.ev_push_fence, 2),
                  ('takeover', self.ev_takeover, 2), ('disarm', self.ev_disarm, 1),
                  ('heartbeat', self.ev_heartbeat, 1), ('position', self.ev_position, 1),
                  ('battery', self.ev_battery, 1), ('stale', self.ev_stale, 1),
                  ('garbage', self.ev_garbage, 1), ('flap', self.ev_flap, 1)]
        self.t0 = time.monotonic()
        end = self.t0 + self.hours * 3600
        last_dump = self.t0
        while time.monotonic() < end:
            name, fn, _ = self.rng.choices(events, [w for *_, w in events])[0]
            self.counts[name] = self.counts.get(name, 0) + 1
            self.events.append({'event': name, 't': round(time.monotonic() - self.t0, 1)})
            note = fn()
            if note and note != 'ok':
                self.events[-1]['note'] = note
            if not self.alive():
                continue
            if self.status.phase != 'ACTIVE':
                self.engage()
            if time.monotonic() - last_dump > 300:
                last_dump = time.monotonic()
                self.dump()
                print(f'{time.strftime("%H:%M:%S")} events={sum(self.counts.values())} '
                      f'findings={len(self.findings)} rss={self.rss[-1][1] if self.rss else "?"}kB', flush=True)
        self.dump()
        self.rig.stop()

    def dump(self):
        self.out.mkdir(parents=True, exist_ok=True)
        hrs = (time.monotonic() - self.t0) / 3600
        rss0 = self.rss[min(len(self.rss) - 1, 5)][1] if self.rss else 0
        rss1 = self.rss[-1][1] if self.rss else 0
        data = {'hours': round(hrs, 2), 'counts': self.counts, 'restarts': self.restarts,
                'max_setpoint_speed': self.max_speed, 'max_abs_n': self.max_abs_n,
                'max_abs_e': self.max_abs_e, 'max_gap_active_s': self.max_gap,
                'rss_kb_start_end': [rss0, rss1], 'findings': self.findings,
                'rss_samples': self.rss[::max(1, len(self.rss) // 200)], 'events': self.events[-300:]}
        (self.out / 'results.json').write_text(json.dumps(data, indent=1))
        kinds = {}
        for f in self.findings:
            kinds[f['kind']] = kinds.get(f['kind'], 0) + 1
        md = ['# Soak + chaos', '', f'- ran {hrs:.2f} h, {sum(self.counts.values())} events: {self.counts}',
              f'- supervisor crashes/restarts: {self.restarts}',
              f'- max setpoint speed {self.max_speed:.3f} m/s (limit {MAX_XY})',
              f'- furthest position |n| {self.max_abs_n:.2f} m (hard fence {FENCE_N}), '
              f'|e| {self.max_abs_e:.2f} m (hard fence {FENCE_E})',
              f'- longest setpoint gap while ACTIVE {self.max_gap * 1000:.0f} ms',
              f'- supervisor memory {rss0} kB -> {rss1} kB',
              f'- findings: {len(self.findings)} {kinds}', '']
        if self.findings:
            md += ['| t (s) | kind | during | detail |', '|---|---|---|---|']
            md += [f'| {f["t"]} | {f["kind"]} | {f["event"]} | {f["text"][:160].replace("|", "/")} |'
                   for f in self.findings[:100]]
        (self.out / 'summary.md').write_text('\n'.join(md) + '\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--hours', type=float, default=4.0)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--out', default=str(REPO / 'logs' / 'experiments' / 'soak_chaos'))
    args = ap.parse_args()
    Soak(args.seed, args.hours, Path(args.out)).run()


if __name__ == '__main__':
    main()
