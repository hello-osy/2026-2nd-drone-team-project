"""Data passed between layers (SI units, floats).

Vehicle  : what PX4 reports, built by link.Link. core.to_vehicle() converts it for the core.
Request  : what a requester (tracker / mission / fault_inject) asks for, JSON over localhost
           UDP. NED frame only: a requester converts its own body-frame wish using the yaw
           in the supervisor status. A request is a wish, never a command.
"""
import json
import math
from dataclasses import asdict, dataclass
from typing import Optional


@dataclass
class Vehicle:
    heartbeat_age: float = math.inf   # s since the last autopilot heartbeat
    pos_age: float = math.inf         # s since the last LOCAL_POSITION_NED
    home_known: bool = False
    link_ok: bool = False             # convenience for displays; the core decides by itself
    pos_ok: bool = False
    armed: bool = False
    in_air: bool = False
    mode: str = 'UNKNOWN'
    pos_n: float = 0.0                # m from home
    pos_e: float = 0.0
    alt: float = 0.0                  # m above home
    vel_n: float = 0.0
    vel_e: float = 0.0
    vel_d: float = 0.0
    yaw: float = 0.0                  # rad
    battery_pct: Optional[float] = None
    gps_fix: int = 0
    satellites: int = 0
    rc_ok: Optional[bool] = None

    def summary(self):
        out = {}
        for k, v in asdict(self).items():
            if isinstance(v, float):
                v = round(v, 2) if math.isfinite(v) else None
            out[k] = v
        return out


@dataclass
class Request:
    seq: int
    stamp: float              # time.monotonic() of the requester (same host as supervisor)
    source: str
    frame: str                # must be 'ned': vx north, vy east (m/s)
    vx: float
    vy: float
    alt: Optional[float] = None   # desired altitude above home; None -> limits.alt_target
    note: str = ''

    def to_bytes(self):
        return json.dumps(asdict(self)).encode()

    @classmethod
    def parse(cls, data):
        d = json.loads(data.decode())
        req = cls(seq=int(d['seq']), stamp=float(d['stamp']), source=str(d['source'])[:32],
                  frame=str(d['frame']), vx=float(d['vx']), vy=float(d['vy']),
                  alt=None if d.get('alt') is None else float(d['alt']),
                  note=str(d.get('note', ''))[:80])
        values = [req.stamp, req.vx, req.vy] + ([] if req.alt is None else [req.alt])
        if req.frame != 'ned':
            raise ValueError(f'frame "{req.frame}" not accepted: send NED velocities')
        if not all(math.isfinite(x) for x in values):
            raise ValueError('non-finite value')
        return req
