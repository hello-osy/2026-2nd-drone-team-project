"""Image error -> body velocity request. Convention: image top = body forward,
image right = body right (after [tracker].rotation_deg is applied to the frame).
Verify this on the real aircraft in shadow mode before engaging OFFBOARD."""
import math


def velocity(center, width, height, altitude, hfov=1.2, gain=0.65, max_speed=0.7,
             dead_zone=0.15):
    """Returns (forward, right, error_norm). error_norm: 0 centre, ~0.7 corner.

    dead_zone: half-size of the central keep zone as a fraction of the frame
    (0.15 -> central 30 %, as in the design slides).
    """
    if center is None:
        return 0.0, 0.0, None
    ex = (center[0] - width / 2) / width        # -0.5 .. 0.5, + right
    ey = (center[1] - height / 2) / height      # + down in image = backward
    error = math.hypot(ex, ey)
    if abs(ex) < dead_zone and abs(ey) < dead_zone:
        return 0.0, 0.0, error
    focal = width / (2 * math.tan(hfov / 2))
    right = gain * (center[0] - width / 2) * altitude / focal
    forward = -gain * (center[1] - height / 2) * altitude / focal
    speed = math.hypot(forward, right)
    if speed > max_speed:
        forward, right = forward * max_speed / speed, right * max_speed / speed
    return forward, right, error
