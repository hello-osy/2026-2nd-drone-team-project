"""Stage configuration (one TOML file per test stage).

Parsing is trusted Python; whether the limits are consistent is decided by the verified core
(SafetyConfig.Problems via core.config_problems).
"""
import math
import os
import sys
from dataclasses import dataclass, fields
from pathlib import Path

if sys.version_info >= (3, 11):
    import tomllib
else:  # Jetson JetPack 6 ships Python 3.10
    import tomli as tomllib


@dataclass(frozen=True)
class Limits:
    rate_hz: float = 20.0          # supervisor loop and setpoint rate
    max_xy_speed: float = 0.7      # m/s, horizontal command ceiling
    max_xy_accel: float = 1.0      # m/s^2, command change rate and braking model
    max_z_speed: float = 0.4       # m/s, altitude correction ceiling
    alt_kp: float = 0.6            # altitude P gain (1/s)
    alt_target: float = 4.0        # m above home
    alt_min: float = 2.0           # soft altitude band (requests are clamped into it)
    alt_max: float = 6.0
    alt_margin: float = 0.7        # hard band = soft band +- margin -> brake
    fence_north: tuple = (-8.0, 8.0)   # m from home, hard fence -> brake
    fence_east: tuple = (-12.0, 12.0)
    fence_margin: float = 1.0      # soft fence inset: outward speed shrinks to 0 here
    request_timeout: float = 0.3   # s, older tracker request -> brake
    telemetry_timeout: float = 0.5 # s, older PX4 local position -> invalid
    heartbeat_timeout: float = 1.5 # s, older PX4 heartbeat -> link lost
    brake_time: float = 1.5        # s of zero velocity before going silent
    min_battery_pct: float = 30.0  # below -> brake and hand back to pilot / PX4
    allow_reengage: bool = False   # pilot may re-enter OFFBOARD after a latch
    reengage_delay: float = 3.0
    require_battery: bool = True   # unknown or stale battery data -> brake (never fly blind)
    battery_timeout: float = 5.0   # s, older battery report -> unknown
    require_sticks: bool = False   # read the pilot's sticks in ACTIVE: throttle moves the held
    #                                altitude, roll/pitch/yaw hand back, stale stick data -> brake


@dataclass(frozen=True)
class GnssLimits:
    """GNSS quality gate (GnssGate.dfy). required = false: GNSS is not used (indoor)."""
    required: bool = False
    min_fix_type: int = 3          # GPS_RAW_INT fix_type: 3 = 3D
    min_satellites: int = 8
    max_h_acc: float = 2.0         # m, GPS_RAW_INT h_acc
    max_v_acc: float = 4.0         # m, GPS_RAW_INT v_acc
    max_age: float = 1.0           # s since the last GPS_RAW_INT


@dataclass
class Stage:
    path: Path
    name: str
    allow_sim_pilot: bool
    link: dict
    limits: Limits
    gnss: GnssLimits
    udp: dict
    tracker: dict
    preflight: dict
    mission: dict
    sim_pilot: dict
    raw: dict

    @property
    def dir(self):
        return self.path.parent.parent  # generated/<stage>/configs/stage.toml -> generated/<stage>

    @property
    def logs_dir(self):
        """Outside generated/ (read-only, manifest-checked): PD_LOGS_DIR or <repo>/logs/<stage>."""
        env = os.environ.get('PD_LOGS_DIR')
        d = Path(env) if env else self.dir.parent.parent / 'logs' / self.dir.name
        d.mkdir(parents=True, exist_ok=True)
        return d


UDP_DEFAULTS = {'request_port': 14660, 'status_ports': [14661, 14662], 'flow_port': 14663}
LINK_DEFAULTS = {'connection': 'udpin:0.0.0.0:14540', 'baud': 921600,
                 'source_system': 1, 'source_component': 191}


def load_limits(data):
    from pd_safety import core  # late import: keeps config usable for error messages
    known = {f.name for f in fields(Limits)}
    unknown = set(data) - known
    if unknown:
        raise ValueError(f'Unknown [limits] keys: {sorted(unknown)}')
    values = dict(data)
    for axis in ('fence_north', 'fence_east'):
        if axis in values:
            values[axis] = tuple(float(x) for x in values[axis])
            if len(values[axis]) != 2:
                raise ValueError(f'[limits] {axis} needs exactly two numbers [low, high]')
    for name, value in values.items():
        nums = value if isinstance(value, tuple) else (value,)
        if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in nums):
            raise ValueError(f'[limits] {name} must be a finite number, got {value!r}')
    for name in ('allow_reengage', 'require_battery', 'require_sticks'):
        if name in values and not isinstance(values[name], bool):
            raise ValueError(f'[limits] {name} must be true or false')
    if values.get('rate_hz', 1) <= 0:
        raise ValueError('[limits] rate_hz must be > 0')
    limits = Limits(**values)
    problems = core.config_problems(limits)
    if problems:
        raise ValueError('Invalid [limits] (verified check SafetyConfig.Problems): '
                         + ', '.join(problems))
    return limits


def load_gnss(data):
    from pd_safety import core
    known = {f.name for f in fields(GnssLimits)}
    unknown = set(data) - known
    if unknown:
        raise ValueError(f'Unknown [gnss] keys: {sorted(unknown)}')
    if not isinstance(data.get('required', False), bool):
        raise ValueError('[gnss] required must be true or false')
    for name in ('min_fix_type', 'min_satellites'):
        if name in data and (isinstance(data[name], bool) or not isinstance(data[name], int)):
            raise ValueError(f'[gnss] {name} must be an integer')
    for name in ('max_h_acc', 'max_v_acc', 'max_age'):
        if name in data and (isinstance(data[name], bool) or not isinstance(data[name], (int, float))
                             or not math.isfinite(data[name])):
            raise ValueError(f'[gnss] {name} must be a finite number')
    gnss = GnssLimits(**data)
    problems = core.gnss_problems(gnss)
    if problems:
        raise ValueError('Invalid [gnss] (verified check GnssGate.GnssProblems): ' + ', '.join(problems))
    return gnss


def load_stage(path):
    path = Path(path).resolve()
    with path.open('rb') as f:
        raw = tomllib.load(f)
    stage = raw.get('stage', {})
    return Stage(
        path=path,
        name=stage.get('name', path.parent.parent.name),
        allow_sim_pilot=bool(stage.get('allow_sim_pilot', False)),
        link={**LINK_DEFAULTS, **raw.get('link', {})},
        limits=load_limits(raw.get('limits', {})),
        gnss=load_gnss(raw.get('gnss', {})),
        udp={**UDP_DEFAULTS, **raw.get('udp', {})},
        tracker=raw.get('tracker', {}),
        preflight=raw.get('preflight', {}),
        mission=raw.get('mission', {}),
        sim_pilot=raw.get('sim_pilot', {}),
        raw=raw,
    )
