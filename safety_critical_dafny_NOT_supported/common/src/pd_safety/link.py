"""PX4 MAVLink link (pymavlink).

Why pymavlink and not MAVSDK for the control path: MAVSDK's offboard plugin keeps
re-sending the last setpoint from its own server process. If our Python process hangs or
dies while that server survives, PX4 never sees "offboard loss" and keeps flying the last
velocity. Here every setpoint is one explicit send in our loop: loop stops -> setpoints stop
-> PX4 COM_OF_LOSS_T failsafe triggers. No hidden resender.
"""
import math
import struct
import time
from collections import deque

from pymavlink import mavutil

assert mavutil.mavlink.WIRE_PROTOCOL_VERSION == '2.0', 'import pd_safety before pymavlink (MAVLink 2)'

from pd_safety.flow_ev import GyroHistory
from pd_safety.messages import Vehicle
from pd_safety.px4 import MODES, decode_mode

m = mavutil.mavlink

# message id -> rate Hz requested from PX4
STREAMS = {
    m.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 30,
    m.MAVLINK_MSG_ID_ATTITUDE: 50,          # rates also feed the flow gyro compensation (flow_ev)
    m.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 5,
    m.MAVLINK_MSG_ID_HOME_POSITION: 1,
    m.MAVLINK_MSG_ID_SYS_STATUS: 2,
    m.MAVLINK_MSG_ID_BATTERY_STATUS: 2,
    m.MAVLINK_MSG_ID_GPS_RAW_INT: 2,
    m.MAVLINK_MSG_ID_RC_CHANNELS: 2,
    m.MAVLINK_MSG_ID_MANUAL_CONTROL: 10,    # pilot sticks as PX4 uses them (altitude nudge, take-over)
}
VELOCITY_ONLY = (m.POSITION_TARGET_TYPEMASK_X_IGNORE | m.POSITION_TARGET_TYPEMASK_Y_IGNORE
                 | m.POSITION_TARGET_TYPEMASK_Z_IGNORE | m.POSITION_TARGET_TYPEMASK_AX_IGNORE
                 | m.POSITION_TARGET_TYPEMASK_AY_IGNORE | m.POSITION_TARGET_TYPEMASK_AZ_IGNORE
                 | m.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
IN_AIR_STATES = (m.MAV_LANDED_STATE_IN_AIR, m.MAV_LANDED_STATE_TAKEOFF,
                 m.MAV_LANDED_STATE_LANDING)
RC_SENSOR = m.MAV_SYS_STATUS_SENSOR_RC_RECEIVER


def is_serial(connection):
    return connection.startswith('/dev/') or connection.upper().startswith('COM')


class Link:
    def __init__(self, connection, baud=921600, source_system=1, source_component=191,
                 heartbeat_timeout=1.5, telemetry_timeout=0.5):
        self.conn = mavutil.mavlink_connection(
            connection, baud=baud, source_system=source_system,
            source_component=source_component, autoreconnect=True)
        self.mav = self.conn.mav
        self.target_system, self.target_component = 1, 1
        self.heartbeat_timeout, self.telemetry_timeout = heartbeat_timeout, telemetry_timeout
        self.t0 = time.monotonic()
        self.seen = {}                      # message type -> monotonic receive time
        self.armed, self.mode, self.landed_state = False, 'UNKNOWN', 0
        self.local = (0.0,) * 6
        self.home = None                    # local NED x, y, z of home
        self.yaw = 0.0
        self.gyro = GyroHistory()           # roll/pitch rates, for flow -> EV velocity
        self.battery_pct = None
        self.battery_t = None               # monotonic time of the last battery report
        self.battery_warn = False
        self.gps = (0, 0)
        self.gps_acc = (math.inf, math.inf)  # h_acc, v_acc in m (inf = unknown)
        self.rc_ok = None
        self.sticks = (0.0, 0.0)            # throttle -1..1 (0 centre), max |roll, pitch, yaw| 0..1
        self.params = {}
        self.param_types = {}
        self.acks = {}
        self.texts = deque(maxlen=50)
        self._next_maint = 0.0
        self._maint_queue, self._next_cmd = [], 0.0

    # ---- receive -------------------------------------------------------------------
    def poll(self, max_msgs=20000):
        """Drain EVERYTHING that is queued. Messages are stamped with their receive time, so a
        partial drain after a stall (process paused, observer not polled) would report old
        state (e.g. a mode PX4 already left) as fresh. Found by SITL supervisor_freeze: with a
        500-message cap the supervisor resumed ACTIVE on a stale OFFBOARD heartbeat.
        Returns the number of messages handled."""
        n = 0
        while n < max_msgs:
            msg = self.conn.recv_match(blocking=False)
            if msg is None:
                break
            self._handle(msg, time.monotonic())
            n += 1
        return n

    def _handle(self, msg, now):
        t = msg.get_type()
        if t == 'BAD_DATA':
            return
        if t == 'HEARTBEAT':
            if (msg.get_srcComponent() != m.MAV_COMP_ID_AUTOPILOT1
                    or msg.type == m.MAV_TYPE_GCS or msg.autopilot == m.MAV_AUTOPILOT_INVALID):
                return
            self.target_system = msg.get_srcSystem()
            self.armed = bool(msg.base_mode & m.MAV_MODE_FLAG_SAFETY_ARMED)
            if msg.base_mode & m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED:
                self.mode = decode_mode(msg.custom_mode)
        elif msg.get_srcSystem() != self.target_system:
            return
        elif t == 'LOCAL_POSITION_NED':
            self.local = (msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz)
        elif t == 'ATTITUDE':
            self.yaw = msg.yaw
            self.gyro.add(now, msg.time_boot_ms, msg.rollspeed, msg.pitchspeed)
        elif t == 'HOME_POSITION':
            self.home = (msg.x, msg.y, msg.z)
        elif t == 'EXTENDED_SYS_STATE':
            self.landed_state = msg.landed_state
        elif t == 'BATTERY_STATUS':
            if msg.id == 0:
                if msg.battery_remaining >= 0:
                    self.battery_pct, self.battery_t = float(msg.battery_remaining), now
                # charge_state (MAVLink 2 extension, 0 when absent): 2 LOW .. 6 UNHEALTHY
                self.battery_warn = 2 <= getattr(msg, 'charge_state', 0) <= 6
        elif t == 'SYS_STATUS':
            if msg.battery_remaining >= 0 and 'BATTERY_STATUS' not in self.seen:
                self.battery_pct, self.battery_t = float(msg.battery_remaining), now
            if msg.onboard_control_sensors_present & RC_SENSOR:
                self.rc_ok = bool(msg.onboard_control_sensors_health & RC_SENSOR)
        elif t == 'GPS_RAW_INT':
            self.gps = (msg.fix_type, msg.satellites_visible)
            # h_acc / v_acc: MAVLink 2 extensions in mm, 0 = not provided -> unknown
            h, v = getattr(msg, 'h_acc', 0), getattr(msg, 'v_acc', 0)
            self.gps_acc = (h / 1000.0 if h > 0 else math.inf, v / 1000.0 if v > 0 else math.inf)
        elif t == 'MANUAL_CONTROL':
            # Only PX4's own report counts (its selected, calibrated stick source): a ground
            # station's MANUAL_CONTROL forwarded to us has another system id and was dropped above;
            # another component of this system is dropped here.
            if msg.get_srcComponent() != m.MAV_COMP_ID_AUTOPILOT1:
                return
            # PX4: x pitch, y roll, r yaw in -1000..1000; z throttle 0..1000 (500 = centre)
            self.sticks = ((msg.z - 500) / 500.0, max(abs(msg.x), abs(msg.y), abs(msg.r)) / 1000.0)
        elif t == 'STATUSTEXT':
            self.texts.append(f'[sev{msg.severity}] {msg.text}')
        elif t == 'PARAM_VALUE':
            self.params[msg.param_id] = decode_param(msg.param_value, msg.param_type)
            self.param_types[msg.param_id] = msg.param_type
        elif t == 'COMMAND_ACK':
            self.acks[msg.command] = (msg.result, now)
        self.seen[t] = now

    def discard(self):
        """Drop everything queued and forget when anything was received (ages -> infinite).
        Used after the caller was blind (stalled): while paused, the kernel UDP buffer fills
        and then drops the NEWEST datagrams, so what is left in it is the oldest state."""
        while self.conn.recv_match(blocking=False) is not None:
            pass
        self.seen.clear()
        self.battery_t = None

    def fresh(self, msg_type, now, limit):
        return now - self.seen.get(msg_type, -1e9) < limit

    def vehicle(self, now=None):
        """Raw telemetry with ages; the verified core decides whether it is usable."""
        now = time.monotonic() if now is None else now
        x, y, z, vx, vy, vz = self.local
        hx, hy, hz = self.home or (x, y, z)
        hb_age = now - self.seen.get('HEARTBEAT', -math.inf)
        pos_age = now - self.seen.get('LOCAL_POSITION_NED', -math.inf)
        return Vehicle(
            heartbeat_age=hb_age, pos_age=pos_age, home_known=self.home is not None,
            link_ok=hb_age < self.heartbeat_timeout,
            pos_ok=self.home is not None and pos_age < self.telemetry_timeout,
            armed=self.armed, in_air=self.landed_state in IN_AIR_STATES, mode=self.mode,
            pos_n=x - hx, pos_e=y - hy, alt=-(z - hz), vel_n=vx, vel_e=vy, vel_d=vz,
            yaw=self.yaw, battery_pct=self.battery_pct,
            battery_age=now - self.battery_t if self.battery_t is not None else math.inf,
            battery_warn=self.battery_warn, gps_fix=self.gps[0], satellites=self.gps[1],
            gps_h_acc=self.gps_acc[0], gps_v_acc=self.gps_acc[1],
            gps_age=now - self.seen.get('GPS_RAW_INT', -math.inf), rc_ok=self.rc_ok,
            stick_z=self.sticks[0], stick_move=self.sticks[1],
            stick_age=now - self.seen.get('MANUAL_CONTROL', -math.inf))

    def drain_texts(self):
        out = list(self.texts)
        self.texts.clear()
        return out

    # ---- send ----------------------------------------------------------------------
    def _boot_ms(self):
        return int((time.monotonic() - self.t0) * 1000) & 0xFFFFFFFF

    def command_long(self, command, *params):
        p = list(params) + [0.0] * (7 - len(params))
        self.mav.command_long_send(self.target_system, self.target_component, command, 0, *p)

    def maintain(self, now=None):
        """Re-request telemetry streams and home every few seconds (cheap, idempotent).

        One command per call and at most one every 50 ms: PX4 drops commands that arrive in a
        burst (found 2026-12-11: of 11 sent at once the last, MANUAL_CONTROL, never took effect
        and preflight reported no sticks)."""
        now = time.monotonic() if now is None else now
        if not self._maint_queue:
            if now < self._next_maint:
                return
            self._next_maint = now + 3.0
            self._maint_queue = [(m.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)
                                 for msg_id, hz in STREAMS.items()]
            self._maint_queue.append((m.MAV_CMD_REQUEST_MESSAGE, m.MAVLINK_MSG_ID_HOME_POSITION))
            self._next_cmd = now
        if now < self._next_cmd:
            return
        self._next_cmd = now + 0.05
        self.command_long(*self._maint_queue.pop(0))

    def send_velocity_ned(self, vn, ve, vd, yaw):
        self.mav.set_position_target_local_ned_send(
            self._boot_ms(), self.target_system, self.target_component,
            m.MAV_FRAME_LOCAL_NED, VELOCITY_ONLY, 0, 0, 0, vn, ve, vd, 0, 0, 0, yaw, 0)

    def send_statustext(self, text, severity):
        """One line for the pilot's ground station (QGC shows it; warnings are also spoken).
        PX4 only passes it on to the telemetry radio when MAV_1_FORWARD is 1 on our port;
        otherwise it just ends up in PX4's log. ASCII, at most 50 characters."""
        data = text.encode('ascii', 'replace')[:50]
        self.mav.statustext_send(int(severity), data)

    def send_optical_flow(self, dt_us, x, y, quality):
        """Down-camera flow as OPTICAL_FLOW_RAD (a sensor reading, not a setpoint). No gyro
        (NaN: PX4 uses its own IMU) and no distance (-1: PX4 uses its height estimate or a
        rangefinder). Only used by EKF2 when EKF2_OF_CTRL is 1; otherwise PX4 just logs it."""
        nan = float('nan')
        self.mav.optical_flow_rad_send(
            int(time.monotonic() * 1e6), 0, int(dt_us), float(x), float(y), nan, nan, nan,
            0, int(quality), 0, -1.0)

    def send_vision_velocity_body(self, v_forward, v_right, sd, quality):
        """Horizontal velocity in the body frame (FRD) as ODOMETRY for EKF2 external vision
        (EKF2_EV_CTRL 4: velocity only). Position and attitude are NaN, so PX4 skips them.
        PX4 needs all three velocity components finite: vz is sent as 0 with a 5 m/s standard
        deviation, so it carries almost no weight. No TIMESYNC: PX4 stamps it on arrival and
        EKF2_EV_DELAY covers the camera-to-PX4 latency."""
        nan = float('nan')
        var = float(sd) ** 2
        cov = [nan] * 21
        cov[0:6] = [var, 0.0, 0.0, 0.0, 0.0, 0.0]          # row x
        cov[6:11] = [var, 0.0, 0.0, 0.0, 0.0]              # row y
        cov[11] = 25.0                                     # z: 5 m/s sd, about no weight
        self.mav.odometry_send(
            int(time.monotonic() * 1e6), m.MAV_FRAME_LOCAL_FRD, m.MAV_FRAME_BODY_FRD,
            nan, nan, nan, [nan] * 4, float(v_forward), float(v_right), 0.0, nan, nan, nan,
            [nan] * 21, cov, 0, m.MAV_ESTIMATOR_TYPE_VISION, int(quality))

    # ---- simulation pilot only (sim_pilot.py / fault_inject.py) ---------------------
    def set_mode(self, name):
        main, sub = MODES[name]
        self.command_long(m.MAV_CMD_DO_SET_MODE, m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main, sub)

    def arm(self, arm=True):
        self.command_long(m.MAV_CMD_COMPONENT_ARM_DISARM, 1.0 if arm else 0.0)

    def takeoff(self):
        nan = float('nan')  # NaN altitude -> PX4 uses MIS_TAKEOFF_ALT
        self.command_long(m.MAV_CMD_NAV_TAKEOFF, -1, 0, 0, nan, nan, nan, nan)

    def wait_ack(self, command, timeout=3.0):
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            self.poll()
            ack = self.acks.get(command)
            if ack and ack[1] >= start:
                return ack[0]
            time.sleep(0.02)
        return None

    def wait_heartbeat(self, timeout=15.0):
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            self.poll()
            if 'HEARTBEAT' in self.seen:
                return True
            self.maintain()
            time.sleep(0.05)
        return False

    def get_param_typed(self, name, timeout=1.0, retries=3):
        """(value, MAV_PARAM_TYPE) or (None, None)."""
        value = self.get_param(name, timeout, retries)
        return (value, self.param_types.get(name)) if value is not None else (None, None)

    def set_param(self, name, value, param_type, timeout=1.5, retries=3):
        """PARAM_SET and wait for the echoed PARAM_VALUE; returns the value PX4 now holds."""
        for _ in range(retries):
            self.params.pop(name, None)
            self.mav.param_set_send(self.target_system, self.target_component, name.encode(),
                                    encode_param(value, param_type), param_type)
            start = time.monotonic()
            while time.monotonic() - start < timeout:
                self.poll()
                if name in self.params:
                    return self.params[name]
                time.sleep(0.01)
        return None

    def get_param(self, name, timeout=1.0, retries=3):
        for _ in range(retries):
            self.params.pop(name, None)
            self.mav.param_request_read_send(self.target_system, self.target_component,
                                             name.encode(), -1)
            start = time.monotonic()
            while time.monotonic() - start < timeout:
                self.poll()
                if name in self.params:
                    return self.params[name]
                time.sleep(0.01)
        return None


INT_TYPES = (m.MAV_PARAM_TYPE_INT32, m.MAV_PARAM_TYPE_UINT32, m.MAV_PARAM_TYPE_INT16,
             m.MAV_PARAM_TYPE_UINT16, m.MAV_PARAM_TYPE_INT8, m.MAV_PARAM_TYPE_UINT8)


def encode_param(value, param_type):
    """Inverse of decode_param: PX4 expects INT32 params byte-wise inside the float field."""
    if param_type in INT_TYPES:
        return struct.unpack('<f', struct.pack('<i', int(round(value))))[0]
    return float(value)


def decode_param(value, param_type):
    """PX4 sends INT32 params byte-wise inside the float field."""
    if param_type in INT_TYPES:
        return struct.unpack('<i', struct.pack('<f', value))[0]
    return float(value) if math.isfinite(value) else value


def open_link(stage, connection=None):
    l = stage.link
    return Link(connection or l['connection'], baud=l['baud'],
                source_system=l['source_system'], source_component=l['source_component'],
                heartbeat_timeout=stage.limits.heartbeat_timeout,
                telemetry_timeout=stage.limits.telemetry_timeout)
