"""Image error -> body velocity request. Convention: image top = body forward,
image right = body right (after [tracker].rotation_deg is applied to the frame).
Verify this on the real aircraft in shadow mode before engaging OFFBOARD.

The decision (direction, keep zone, speed limit, what to do with bad input) is made by the
Dafny-verified Guidance module (generated/common/src/pd_core, Guidance.dfy). This file only
converts units: metres and floats here, pixels / mm / mm/s integers there.
"""
import math
import sys
from pathlib import Path

_CORE = Path(__file__).resolve().parents[1] / 'pd_core'
if str(_CORE) not in sys.path:
    sys.path.insert(0, str(_CORE))

import Guidance          # noqa: E402  (generated from Guidance.dfy)

_G = Guidance.default__


def _finite(*xs):
    return all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)
               for x in xs)


def _int(x, scale=1.0):
    """Finite number -> int; anything else -> 0, which Guidance rejects (stand still)."""
    return int(round(x * scale)) if _finite(x) else 0


def velocity(center, width, height, altitude, hfov=1.2, gain=0.65, max_speed=0.7,
             dead_zone=0.15):
    """Returns (forward, right, error_norm). error_norm: 0 centre, ~0.7 corner.

    dead_zone: half-size of the central keep zone as a fraction of the frame
    (0.15 -> central 30 %, as in the design slides).
    Bad input (no detection, non-finite numbers, a centre outside the frame, no altitude)
    gives (0, 0): Guidance.GuideNoBall / GuideRejects.
    """
    if center is None or not _finite(width, height) or width <= 0 or height <= 0 \
            or not _finite(*center[:2]):
        return 0.0, 0.0, None
    ex = (center[0] - width / 2) / width        # -0.5 .. 0.5, + right
    ey = (center[1] - height / 2) / height      # + down in image = backward
    error = math.hypot(ex, ey)                  # for the overlay and the runaway check only
    focal = width / (2 * math.tan(hfov / 2)) if _finite(hfov) and 0 < hfov < math.pi else 0
    cam = Guidance.Camera_Camera(_int(width), _int(height), _int(focal))
    tun = Guidance.Tuning_Tuning(_int(gain, 1000), _int(max_speed, 1000), _int(dead_zone, 1000))
    ball = Guidance.Detection_Ball(_int(center[0]), _int(center[1]))
    move = _G.Guide(ball, _int(altitude, 1000), cam, tun)
    return move.forward / 1000.0, move.right / 1000.0, error
