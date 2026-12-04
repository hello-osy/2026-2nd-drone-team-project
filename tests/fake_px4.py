"""A controllable fake PX4 (pymavlink over localhost UDP) plus helpers to run the real
generated supervisor against it. Used by integration, fault_injection and timing tests."""
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

os.environ.setdefault('MAVLINK20', '1')     # same protocol as pd_safety (see its __init__)
from pymavlink import mavutil  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
GEN_SRC = REPO / 'generated' / 'common' / 'src'
m = mavutil.mavlink
OFFBOARD, POSCTL = (6 << 16), (3 << 16)


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    return port


class FakePX4(threading.Thread):
    """Armed, in air, POSCTL (pilot flying), hovering at 4 m by default. Every field can be changed live.
    Records every SET_POSITION_TARGET_LOCAL_NED as (t, vn, ve, vd)."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.conn = mavutil.mavlink_connection(f'udpout:127.0.0.1:{port}', source_system=1,
                                               source_component=1)
        self.setpoints, self.running = [], True
        self.mode, self.armed, self.in_air = POSCTL, True, True
        self.pos = [1.0, 2.0, 4.0]          # north, east, altitude (m)
        self.battery = 80
        self.battery_on, self.charge_state = True, 1          # 1 = MAV_BATTERY_CHARGE_STATE_OK
        self.gps_on, self.gps = False, (3, 12, 800, 1200)      # fix, sats, h_acc mm, v_acc mm
        self.heartbeat_on, self.local_on = True, True
        self.lock = threading.Lock()

    def run(self):
        mav, t0, last_hb = self.conn.mav, time.monotonic(), 0.0
        while self.running:
            now = time.monotonic()
            ms = int((now - t0) * 1000)
            base = m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (m.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
            if now - last_hb > 0.2:
                if self.heartbeat_on:
                    mav.heartbeat_send(m.MAV_TYPE_QUADROTOR, m.MAV_AUTOPILOT_PX4, base, self.mode,
                                       m.MAV_STATE_ACTIVE)
                mav.extended_sys_state_send(0, m.MAV_LANDED_STATE_IN_AIR if self.in_air
                                            else m.MAV_LANDED_STATE_ON_GROUND)
                mav.home_position_send(0, 0, 0, 0.0, 0.0, 0.0, [1, 0, 0, 0], 0, 0, 0)
                if self.battery_on:
                    mav.battery_status_send(0, 0, 0, 2500, [16000] + [65535] * 9, -1, -1, -1,
                                            self.battery, charge_state=self.charge_state)
                if self.gps_on:
                    fix, sats, h, v = self.gps
                    mav.gps_raw_int_send(ms * 1000, fix, 0, 0, 0, 65535, 65535, 0, 0, sats,
                                         h_acc=h, v_acc=v)
                last_hb = now
            if self.local_on:
                n, e, a = self.pos
                mav.local_position_ned_send(ms, n, e, -a, 0.0, 0.0, 0.0)
            mav.attitude_send(ms, 0, 0, 0.0, 0, 0, 0)
            while True:
                msg = self.conn.recv_match(blocking=False)
                if msg is None:
                    break
                if msg.get_type() == 'SET_POSITION_TARGET_LOCAL_NED':
                    with self.lock:
                        self.setpoints.append((time.monotonic(), msg.vx, msg.vy, msg.vz))
            time.sleep(0.02)

    def since(self, t):
        with self.lock:
            return [s for s in self.setpoints if s[0] >= t]

    def last_setpoint_time(self):
        with self.lock:
            return self.setpoints[-1][0] if self.setpoints else None


STAGE_TOML = '''
[stage]
name = "fake"
[link]
connection = "udpin:127.0.0.1:{port}"
[udp]
request_port = {req_port}
status_ports = [{st1}, {st2}]
[limits]
max_xy_speed = 0.7
max_xy_accel = 1.0
fence_north = [-8.0, 8.0]
fence_east = [-12.0, 12.0]
fence_margin = 1.0
brake_time = 1.0
min_battery_pct = 30
'''


class Rig:
    """Fake PX4 + real generated supervisor process + temp stage config and logs."""

    def __init__(self, extra_toml=''):
        self.tmp = tempfile.TemporaryDirectory()
        self.port, self.req_port = free_port(), free_port()
        self.status_port = free_port()
        cfg = Path(self.tmp.name) / 'stage' / 'configs' / 'stage.toml'
        cfg.parent.mkdir(parents=True)
        cfg.write_text(STAGE_TOML.format(port=self.port, req_port=self.req_port,
                                         st1=self.status_port, st2=free_port()) + extra_toml)
        self.cfg, self.logs = cfg, Path(self.tmp.name) / 'logs'
        self.env = {**os.environ, 'PYTHONPATH': str(GEN_SRC), 'PD_LOGS_DIR': str(self.logs),
                    'PYTHONDONTWRITEBYTECODE': '1'}
        self.fake = FakePX4(self.port)
        self.proc = None

    def start(self):
        self.fake.start()
        # stdout to a file, not a pipe: a pipe nobody reads fills up in long runs and blocks
        self.out_path = Path(self.tmp.name) / 'supervisor.out'
        self.out_file = self.out_path.open('w')
        self.proc = subprocess.Popen([sys.executable, '-m', 'pd_safety.supervisor', '--config',
                                      str(self.cfg)], env=self.env, stdout=self.out_file,
                                     stderr=subprocess.STDOUT, text=True)
        return self

    def engage(self, settle=1.5):
        """Like the pilot: wait until the supervisor streams its hold setpoint, then OFFBOARD."""
        time.sleep(settle)
        self.fake.mode = OFFBOARD

    def stop(self):
        self.fake.running = False
        out = ''
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
        if self.proc:
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
            self.out_file.close()
            out = self.out_path.read_text()
        self.tmp.cleanup()
        return out


class Requester(threading.Thread):
    """Sends NED requests at 20 Hz until stopped (stands in for tracker / mission)."""

    def __init__(self, port, vn=0.0, ve=0.0, source='test'):
        super().__init__(daemon=True)
        sys.path.insert(0, str(GEN_SRC))
        from pd_safety.client import RequestSender
        self.sender, self.vn, self.ve, self.running = RequestSender(port, source), vn, ve, True

    def run(self):
        while self.running:
            self.sender.send('ned', self.vn, self.ve)
            time.sleep(0.05)


REQUESTER_PROCESS = '''
import sys, time
sys.path.insert(0, {src!r})
from pd_safety.client import RequestSender
s = RequestSender({port}, 'proc')
while True:
    s.send('ned', 0.2, 0.0)
    time.sleep(0.05)
'''


def requester_process(port):
    return subprocess.Popen([sys.executable, '-c', REQUESTER_PROCESS.format(src=str(GEN_SRC),
                                                                             port=port)])
