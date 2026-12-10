"""Down-camera flow -> body-frame horizontal velocity for PX4 external vision (EKF2_EV_CTRL 4).

Why: PX4 1.16 starts optical-flow fusion only when the terrain estimate is valid or another
horizontal aid is active (optical_flow_control.cpp start gate). With no rangefinder and no GPS
neither is ever true, so OPTICAL_FLOW_RAD is logged but never fused (flight 2026-12-09:
cs_opt_flow 0 throughout). EV velocity has no such gate, so the supervisor turns each flow
sample into a velocity itself and sends it as ODOMETRY (velocity only, BODY_FRD).

  rate      = flow / dt                                   (rad/s, flow.py convention)
  trans     = rate - gyro(roll, pitch) over the same interval, shifted by gyro_lag_s
  v_forward = +trans_y * h        v_right = -trans_x * h
  h         = height of the camera above the floor = (z on the ground - z now) + cam_height

Sign convention (tilt test 2026-12-09, corr +0.99): roll right -> flow x > 0, nose up -> flow
y > 0, so pure rotation reads as flow = gyro and the remainder is translation. Moving right
gives x < 0, moving forward gives y > 0 (tests/unit/test_flow.py).

Height comes from PX4's baro-referenced local z, so the speed SCALE carries the baro error
(about +-0.3 m near the floor). A zero velocity stays zero whatever the scale, which is what
holding position needs. The reported variance grows with speed for that reason.

This is a sensor relay. It never touches the verified core's inputs or outputs.
"""
import math
from collections import deque


class GyroHistory:
    """Roll and pitch rates on the supervisor's monotonic clock.

    PX4 stamps ATTITUDE with time_boot_ms. The supervisor drains its serial queue once per
    loop, so the receive time can be up to a loop late. The FC clock is mapped onto ours with
    the smallest (receive - boot) offset seen recently, i.e. the least-delayed message."""
    def __init__(self, keep_s=2.0, offset_window_s=10.0):
        self.keep_s, self.offset_window_s = keep_s, offset_window_s
        self.buf = deque()                  # (t, p, q) on our clock
        self.offsets = deque()              # (receive time, receive - boot)
        self.offset = None
        self.last_boot = None

    def add(self, receive_t, boot_ms, p, q):
        boot = boot_ms / 1000.0
        if self.last_boot is not None and boot < self.last_boot - 1.0:
            self.buf.clear()                # FC rebooted: old clock mapping is meaningless
            self.offsets.clear()
        if self.last_boot is not None and self.offsets and boot <= self.last_boot:
            return                          # duplicate or out of order
        self.last_boot = boot
        self.offsets.append((receive_t, receive_t - boot))
        while self.offsets[0][0] < receive_t - self.offset_window_s:
            self.offsets.popleft()
        self.offset = min(o for _, o in self.offsets)
        t = boot + self.offset
        self.buf.append((t, float(p), float(q)))
        while self.buf and self.buf[0][0] < t - self.keep_s:
            self.buf.popleft()

    def mean(self, t0, t1, max_gap=0.1):
        """Mean (p, q) over [t0, t1], or None if the history does not cover it."""
        if not self.buf or self.buf[0][0] > t0 + max_gap or self.buf[-1][0] < t1 - max_gap:
            return None
        inside = [(p, q) for t, p, q in self.buf if t0 <= t <= t1]
        if not inside:                      # interval shorter than the sample spacing
            mid = (t0 + t1) / 2
            _, p, q = min(self.buf, key=lambda s: abs(s[0] - mid))
            return p, q
        return (sum(p for p, _ in inside) / len(inside), sum(q for _, q in inside) / len(inside))


class FlowToVelocity:
    def __init__(self, cam_height, gyro_lag_s, min_quality=50, h_min=0.1, h_max=3.0,
                 max_speed=3.0):
        if not 0 < cam_height < 1 or not 0 <= gyro_lag_s < 0.5:
            raise ValueError(f'bad cam_height {cam_height} or gyro_lag_s {gyro_lag_s}')
        self.cam_height, self.gyro_lag_s = float(cam_height), float(gyro_lag_s)
        self.min_quality = int(min_quality)
        self.h_min, self.h_max, self.max_speed = h_min, h_max, max_speed
        self.z_ground = None

    def update_ground(self, z, on_ground):
        """Remember PX4's local z while the vehicle sits on the floor (takes up baro drift)."""
        if on_ground and z is not None and math.isfinite(z):
            self.z_ground = z

    def height(self, z):
        if self.z_ground is None or z is None or not math.isfinite(z):
            return None
        return min(self.h_max, max(self.h_min, self.z_ground - z + self.cam_height))

    def convert(self, t, dt_us, x, y, quality, z, gyro):
        """Returns (v_forward, v_right, sd, h) in m/s and m, or a rejection reason (str)."""
        if quality < self.min_quality:
            return f'quality {quality} < {self.min_quality}'
        h = self.height(z)
        if h is None:
            return 'no height (no ground reference or no local z)'
        dt = dt_us / 1e6
        t1 = t - self.gyro_lag_s
        g = gyro.mean(t1 - dt, t1)
        if g is None:
            return 'no gyro for the flow interval'
        tx, ty = x / dt - g[0], y / dt - g[1]
        v_fwd, v_right = ty * h, -tx * h
        speed = math.hypot(v_fwd, v_right)
        if speed > self.max_speed:
            return f'speed {speed:.1f} m/s > {self.max_speed}'
        sd = max(0.05, 0.02 * h + 0.3 * speed)
        return v_fwd, v_right, sd, h
