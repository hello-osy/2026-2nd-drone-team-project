"""Monocular optical flow from the down camera, in PX4's OPTICAL_FLOW_RAD convention.

Down camera + a height above the floor gives horizontal velocity; PX4 EKF2 does that part
(EKF2_OF_CTRL 1): it removes rotation with its own gyro (we send no gyro, PX4 then uses the
vehicle's) and scales by its height above ground (baro + a terrain state reset on the
ground, or a rangefinder when one is fitted). This module only measures how far the image
moved, as angles:

  integrated_x  [rad]  image motion to the RIGHT  / focal length
  integrated_y  [rad]  image motion DOWNWARD      / focal length

on a frame already rotated so that image top = nose and image right = right wing
([tracker].rotation_deg). Derivation (MAVLink OPTICAL_FLOW_RAD, body x fwd / y right / z down,
camera looking along +z):
  roll right (RH about x): the camera tilts left -> the floor slides right in the image -> x > 0
  move right (+y):         the floor slides left                          -> x < 0
  pitch up  (RH about y):  the camera tilts forward -> the floor slides down -> y > 0
  move forward (+x):       the floor slides down (toward the tail)         -> y > 0
which is what the MAVLink definition asks for. VERIFY on the aircraft before EKF2 uses it
(docs/flow.md): tilt it by hand with props off and compare with the gyro in the ULog.

Method: Shi-Tomasi corners on the previous frame, pyramidal Lucas-Kanade to the new one,
forward-backward check, then a RANSAC similarity fit (rotation + scale + shift). The motion of
the image centre under that fit is the flow, so a yaw turn or a height change (rotation and
scale about the centre) does not leak into it. Quality 0..255 = inlier count and ratio.
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class FlowSample:
    stamp: float            # monotonic time of the newer frame (s)
    dt_us: int              # time between the two frames (integration time)
    x: float                # rad, see module doc
    y: float                # rad
    quality: int            # 0 = unusable .. 255
    tracks: int             # inlier feature tracks
    yaw: float = 0.0        # rad, image rotation between the frames (diagnostic only)

    def rate(self):
        """Angular flow rate (rad/s)."""
        dt = self.dt_us / 1e6
        return self.x / dt, self.y / dt

    def to_dict(self):
        return {'t': self.stamp, 'dt_us': self.dt_us, 'x': self.x, 'y': self.y,
                'q': self.quality, 'n': self.tracks}


def focal_px(width, hfov_rad):
    """Pinhole focal length in pixels for a frame `width` wide with horizontal FOV hfov_rad."""
    if not 0.05 < hfov_rad < 3.0:
        raise ValueError(f'hfov_rad {hfov_rad} out of range')
    return width / (2.0 * math.tan(hfov_rad / 2.0))


class FlowEstimator:
    """Feed frames in capture order with update(stamp, frame); each call after the first
    returns a FlowSample (quality 0 when the motion could not be measured) or None when there
    is no usable previous frame (first frame, a gap longer than max_gap, a size change)."""

    def __init__(self, hfov_rad, work_width=320, max_corners=200, min_tracks=12,
                 max_gap=0.5, fb_max_px=1.0):
        self.hfov = float(hfov_rad)
        focal_px(100, self.hfov)                      # validate early
        self.work_width = int(work_width)
        self.max_corners, self.min_tracks = int(max_corners), int(min_tracks)
        self.max_gap, self.fb_max = float(max_gap), float(fb_max_px)
        self.prev = None                              # (stamp, gray, shape of the input frame)
        self.lk = dict(winSize=(21, 21), maxLevel=3,
                       criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4))

    def reset(self):
        self.prev = None

    def _gray(self, frame):
        g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        h, w = g.shape
        if w > self.work_width:
            g = cv2.resize(g, (self.work_width, round(h * self.work_width / w)),
                           interpolation=cv2.INTER_AREA)
        return self.clahe.apply(g)

    def update(self, stamp, frame):
        gray = self._gray(frame)
        prev, self.prev = self.prev, (stamp, gray, frame.shape[:2])
        if prev is None or prev[2] != frame.shape[:2]:
            return None
        dt = stamp - prev[0]
        if not 0 < dt <= self.max_gap:
            return None
        dt_us = max(1, int(round(dt * 1e6)))
        dx, dy, quality, tracks, yaw = self.measure(prev[1], gray)
        f = focal_px(gray.shape[1], self.hfov)
        return FlowSample(stamp, dt_us, dx / f, dy / f, quality, tracks, yaw)

    def measure(self, a, b):
        """Image-centre shift (px, in the work image) from gray a to gray b.
        Returns (dx, dy, quality, inliers, rotation_rad)."""
        p0 = cv2.goodFeaturesToTrack(a, maxCorners=self.max_corners, qualityLevel=0.01,
                                     minDistance=7, blockSize=7)
        if p0 is None or len(p0) < self.min_tracks:
            return 0.0, 0.0, 0, 0, 0.0
        p1, st1, _ = cv2.calcOpticalFlowPyrLK(a, b, p0, None, **self.lk)
        if p1 is None:
            return 0.0, 0.0, 0, 0, 0.0
        back, st2, _ = cv2.calcOpticalFlowPyrLK(b, a, p1, None, **self.lk)
        fb = np.linalg.norm((back - p0).reshape(-1, 2), axis=1)
        ok = (st1.ravel() == 1) & (st2.ravel() == 1) & (fb < self.fb_max)
        if ok.sum() < self.min_tracks:
            return 0.0, 0.0, 0, int(ok.sum()), 0.0
        src, dst = p0[ok].reshape(-1, 2), p1[ok].reshape(-1, 2)
        M, inl = cv2.estimateAffinePartial2D(src, dst, method=cv2.RANSAC,
                                             ransacReprojThreshold=1.0, maxIters=500,
                                             confidence=0.99)
        if M is None:
            return 0.0, 0.0, 0, 0, 0.0
        n_in = int(inl.sum())
        h, w = a.shape
        c = np.array([w / 2.0, h / 2.0])
        moved = M[:, :2] @ c + M[:, 2]
        dx, dy = (moved - c).tolist()
        rot = math.atan2(M[1, 0], M[0, 0])
        ratio = n_in / max(1, len(p0))
        if n_in < self.min_tracks:
            quality = 0
        else:
            quality = int(round(255 * min(1.0, n_in / 60.0) * min(1.0, ratio / 0.6)))
        return dx, dy, max(0, min(255, quality)), n_in, rot


class Odometry:
    """Planar dead reckoning from flow + a height above the floor (offline replay and the
    tracker overlay; PX4 does the real fusion). Body frame: x forward, y right. Without a gyro
    the rotation part of the flow is NOT removed: tilting reads as sliding. Good enough to see
    whether the flow is sane on recorded footage; never use it to fly."""

    def __init__(self):
        self.x = self.y = self.heading = 0.0
        self.path = [(0.0, 0.0)]

    def add(self, sample, height_m, min_quality=1):
        if sample is None or sample.quality < min_quality:
            return None
        # floor moved right/down in the image -> the vehicle moved left/forward
        fwd = sample.y * height_m
        right = -sample.x * height_m
        self.heading -= sample.yaw          # image turned clockwise -> vehicle turned left
        c, s = math.cos(self.heading), math.sin(self.heading)
        self.x += fwd * c - right * s
        self.y += fwd * s + right * c
        self.path.append((self.x, self.y))
        dt = sample.dt_us / 1e6
        return fwd / dt, right / dt
