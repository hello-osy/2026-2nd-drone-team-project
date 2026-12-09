"""Offline check of the down-camera optical flow (flow.py) on a video file or a camera.

  python -m pd_tracker.flow_replay floor.mp4 --rotation 270 --hfov 0.85 --height 1.0 --out out/
  python -m pd_tracker.flow_replay 0 --frames 300 --out out/      (camera; not while the tracker runs)

Writes to --out:
  flow.csv        per frame: time, flow (rad), quality, tracks, velocity and position from
                  flow x height (no gyro: tilting reads as sliding)
  trajectory.png  the dead-reckoned path seen from above (nose up at the start)
  overlay.mp4     with --video: the frames with tracks and the flow vector
and prints a summary (frames, share with quality > 0, mean quality, ms per frame, path length).

Use it to judge a floor before flying: a carpet or a plain floor with few features gives low
quality, which PX4 then ignores (EKF2_OF_QMIN). Walk the camera over the floor at the flight
height along a known path (e.g. 2 m forward and back) and compare the trajectory.
"""
import argparse
import csv
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from pd_tracker.camera import ROTATE
from pd_tracker.flow import FlowEstimator, Odometry


def frames(source, rotation, flip, fps_override=None, limit=None):
    """Yields (stamp_s, BGR frame). Files: stamps from the frame rate; cameras: monotonic."""
    is_cam = source.isdigit() or source.startswith('/dev/video')
    cap = cv2.VideoCapture(int(source) if source.isdigit() else source)
    if not cap.isOpened():
        raise SystemExit(f'cannot open {source}')
    fps = fps_override or cap.get(cv2.CAP_PROP_FPS) or 30.0
    rot = ROTATE[rotation]
    i = 0
    try:
        while limit is None or i < limit:
            ok, frame = cap.read()
            if not ok:
                break
            if rot is not None:
                frame = cv2.rotate(frame, rot)
            if flip:
                frame = cv2.flip(frame, 1)
            yield (time.monotonic() if is_cam else i / fps), frame
            i += 1
    finally:
        cap.release()


def draw_path(path, size=600):
    """Top view, x forward = up, y right = right, 1 m grid, auto-scaled."""
    pts = np.array(path, float)
    span = max(1.0, float(np.abs(pts).max()) * 1.2)
    scale = size / (2 * span)
    img = np.full((size, size, 3), 255, np.uint8)
    c = size // 2
    for m in range(-int(span), int(span) + 1):
        g = int(c + m * scale)
        cv2.line(img, (g, 0), (g, size), (225, 225, 225), 1)
        cv2.line(img, (0, g), (size, g), (225, 225, 225), 1)
    px = [(int(c + y * scale), int(c - x * scale)) for x, y in pts]
    for a, b in zip(px, px[1:]):
        cv2.line(img, a, b, (200, 80, 0), 2)
    cv2.circle(img, px[0], 5, (0, 160, 0), -1)
    cv2.circle(img, px[-1], 5, (0, 0, 220), -1)
    cv2.putText(img, f'grid 1 m  start green  end red  ({pts[-1][0]:+.2f}, {pts[-1][1]:+.2f}) m',
                (8, 20), 0, .5, (0, 0, 0), 1)
    return img


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('source', help='video file, camera index or /dev/videoN')
    ap.add_argument('--rotation', type=int, default=0, choices=sorted(ROTATE),
                    help='same as [tracker].rotation_deg (270 on the drone)')
    ap.add_argument('--flip', action='store_true')
    ap.add_argument('--hfov', type=float, default=0.85,
                    help='horizontal FOV of the ROTATED frame, rad ([tracker].hfov_rad)')
    ap.add_argument('--height', type=float, default=1.0, help='camera height above the floor, m')
    ap.add_argument('--fps', type=float, help='override the file frame rate')
    ap.add_argument('--frames', type=int, help='stop after this many frames')
    ap.add_argument('--work-width', type=int, default=320)
    ap.add_argument('--out', default='flow_replay_out')
    ap.add_argument('--video', action='store_true', help='also write overlay.mp4')
    args = ap.parse_args(argv)

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    est, odo = FlowEstimator(args.hfov, work_width=args.work_width), Odometry()
    writer, n, good, qsum, ms = None, 0, 0, 0, []
    with (out / 'flow.csv').open('w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['t', 'dt_us', 'flow_x_rad', 'flow_y_rad', 'quality', 'tracks',
                    'v_fwd', 'v_right', 'pos_x', 'pos_y'])
        for stamp, frame in frames(args.source, args.rotation, args.flip, args.fps, args.frames):
            t0 = time.perf_counter()
            s = est.update(stamp, frame)
            ms.append((time.perf_counter() - t0) * 1000)
            if s is None:
                continue
            n += 1
            vel = odo.add(s, args.height)
            if s.quality > 0:
                good += 1
                qsum += s.quality
            w.writerow([f'{s.stamp:.4f}', s.dt_us, f'{s.x:.6f}', f'{s.y:.6f}', s.quality,
                        s.tracks, *(f'{v:.3f}' for v in (vel or (math.nan, math.nan))),
                        f'{odo.x:.3f}', f'{odo.y:.3f}'])
            if args.video:
                img = frame.copy()
                h, wd = img.shape[:2]
                f = wd / (2 * math.tan(args.hfov / 2))
                tip = (int(wd / 2 + s.x * f * 5), int(h / 2 + s.y * f * 5))
                cv2.arrowedLine(img, (wd // 2, h // 2), tip, (0, 255, 0), 2)
                cv2.putText(img, f'q {s.quality} n {s.tracks}  ({odo.x:+.2f}, {odo.y:+.2f}) m',
                            (10, 22), 0, .6, (0, 255, 255), 2)
                if writer is None:
                    writer = cv2.VideoWriter(str(out / 'overlay.mp4'),
                                             cv2.VideoWriter_fourcc(*'mp4v'),
                                             args.fps or 15.0, (wd, h))
                writer.write(img)
    if writer:
        writer.release()
    cv2.imwrite(str(out / 'trajectory.png'), draw_path(odo.path))
    length = sum(math.dist(a, b) for a, b in zip(odo.path, odo.path[1:]))
    print(f'frames {n}  quality>0 {100 * good / max(1, n):.0f}%  mean quality '
          f'{qsum / max(1, good):.0f}  {np.median(ms) if ms else 0:.1f} ms/frame  '
          f'end ({odo.x:+.2f}, {odo.y:+.2f}) m  path {length:.2f} m  -> {out}/')
    return 0


if __name__ == '__main__':
    sys.exit(main())
