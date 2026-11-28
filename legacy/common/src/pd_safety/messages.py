"""Data passed between layers.

Vehicle  : what PX4 reports (built by link.Link, consumed by the supervisor)
Request  : what a requester (tracker / mission / fault_inject) asks for, sent as JSON over
           localhost UDP. A request is a wish, never a command.
"""
import json
import math
from dataclasses import asdict, dataclass
from typing import Optional


@dataclass
class Vehicle:
    link_ok: bool = False     # PX4 heartbeat fresh
    armed: bool = False
    in_air: bool = False
    mode: str = 'UNKNOWN'
    pos_ok: bool = False      # local position fresh and home known
    pos_n: float = 0.0        # m from home
    pos_e: float = 0.0
    alt: float = 0.0          # m above home
    vel_n: float = 0.0
    vel_e: float = 0.0
    vel_d: float = 0.0
    yaw: float = 0.0          # rad
    battery_pct: Optional[float] = None
    gps_fix: int = 0
    satellites: int = 0
    rc_ok: Optional[bool] = None

    def summary(self):
        return {k: (round(v, 2) if isinstance(v, float) else v) for k, v in asdict(self).items()}


FRAMES = ('body', 'ned')


@dataclass
class Request:
    seq: int
    stamp: float              # time.monotonic() of the requester (same host as supervisor)
    source: str
    frame: str                # 'body': vx forward, vy right / 'ned': vx north, vy east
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
        if req.frame not in FRAMES or not all(math.isfinite(x) for x in values):
            raise ValueError('bad frame or non-finite value')
        return req
