"""Tracker (L4): down camera -> YOLO -> body velocity request -> supervisor. Live MJPEG.

Tracker states (shown on video):
  WAIT_SUPERVISOR  no supervisor status -> sends nothing
  TRACKING         ball seen, requesting motion toward it (dead zone -> zero)
  SEARCH           ball lost < search_timeout -> requests zero velocity (hover)
  GIVE_UP          ball lost >= search_timeout -> stops sending; supervisor brakes, pilot lands
  RUNAWAY          error grows while moving toward ball -> stops sending for good
Requests while the supervisor is STANDBY are shadow requests: logged, drawn, never flown.

One camera, one owner: a V4L2 camera streams to a single process, so the tracker is the only
program that opens it. Everything else reads the tracker's web server instead of the device:
  /                 live page (annotated video + /health)
  /down.mjpg        annotated down camera (box, arrow, states)   /front.mjpg only if configured
  /raw.mjpg         down camera without overlay (recording, dataset capture, focus checks)
  /snapshot.jpg     one raw frame
  /health           JSON: tracker state, inference_ms, camera errors
"""
import argparse
import json
import math
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

from pd_safety.blackbox import Blackbox, read_pid, write_pid
from pd_safety.client import RequestSender, StatusReader
from pd_safety.config import load_stage
from pd_safety.runaway import RunawayDetector
from pd_tracker.camera import open_source
from pd_tracker.control import velocity

BALL_NAMES = ('sports ball', 'ball', 'soccer ball')


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.detection = None      # (stamp, (cx, cy), conf, (w, h))
        self.jpeg = {}
        self.overlay = {}
        self.error = None
        self.inference_ms = 0.0


def detector_loop(shared, down, cfg, stop):
    try:
        from ultralytics import YOLO
        model = YOLO(cfg['weights'])
        classes = [k for k, v in model.names.items() if v in BALL_NAMES]
        if not classes:
            raise ValueError(f'weights have no ball class among {BALL_NAMES}')
        last = None
        while not stop.is_set():
            item = down.latest()
            if item is None or item[0] == last:
                time.sleep(0.005)
                continue
            last, (stamp, frame) = item[0], item
            r = model.predict(frame, device=cfg.get('device', 'cpu'), imgsz=cfg.get('imgsz', 320),
                              classes=classes, conf=cfg.get('conf', 0.25), verbose=False)[0]
            det = None
            if len(r.boxes):
                box = r.boxes[int(r.boxes.conf.argmax())]
                x1, y1, x2, y2 = box.xyxy[0].cpu().tolist()
                det = (stamp, ((x1 + x2) / 2, (y1 + y2) / 2), float(box.conf[0]),
                       (frame.shape[1], frame.shape[0]), (x1, y1, x2, y2))
            with shared.lock:
                shared.detection = det if det else (stamp, None, 0.0,
                                                    (frame.shape[1], frame.shape[0]), None)
                shared.inference_ms = round(r.speed['inference'], 1)
    except Exception as exc:  # surfaced on video and stops requests
        shared.error = f'detector: {exc}'


def draw(frame, title, shared, status, det=None, req=None):
    img = frame.copy()
    h, w = img.shape[:2]
    if det and det[4]:
        x1, y1, x2, y2 = map(int, det[4])
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 230, 255), 2)
        cv2.putText(img, f'ball {det[2]:.2f}', (x1, max(16, y1 - 5)), 0, .5, (0, 230, 255), 1)
    if req is not None:
        dz = shared.overlay.get('dead_zone', 0.15)
        cv2.rectangle(img, (int(w * (.5 - dz)), int(h * (.5 - dz))),
                      (int(w * (.5 + dz)), int(h * (.5 + dz))), (200, 200, 200), 1)
        fwd, right = req
        tip = (int(w / 2 + right * 150), int(h / 2 - fwd * 150))
        color = (0, 255, 0) if status and status['phase'] == 'ACTIVE' else (160, 160, 160)
        cv2.arrowedLine(img, (w // 2, h // 2), tip, color, 2)
    phase = status['phase'] if status else 'NO SUPERVISOR'
    lines = [f'{title} | tracker {shared.overlay.get("state", "?")} | supervisor {phase}']
    if status:
        v = status['vehicle']
        lines.append(f'mode {v["mode"]} alt {v["alt"]:.1f} m  bat {v["battery_pct"]}  '
                     f'{status["reason"][:48]}')
    if shared.error:
        lines.append(shared.error[:70])
    for i, text in enumerate(lines):
        cv2.putText(img, text, (10, 22 + 20 * i), 0, .5, (0, 0, 0), 3)
        cv2.putText(img, text, (10, 22 + 20 * i), 0, .5, (255, 255, 255), 1)
    return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()


def no_video(reason):
    img = np.zeros((240, 320, 3), np.uint8)
    cv2.putText(img, 'NO / STALE VIDEO', (40, 110), 0, .7, (0, 100, 255), 2)
    for i in range(0, min(len(reason or ''), 120), 40):
        cv2.putText(img, reason[i:i + 40], (8, 145 + i // 40 * 18), 0, .4, (255, 255, 255), 1)
    return cv2.imencode('.jpg', img)[1].tobytes()


def camera_errors(sources):
    return {name: src.error for name, src in sources.items() if src.error}


def page(names):
    imgs = ''.join(f'<img src="/{n}.mjpg">' for n in names)
    return ('<!doctype html><meta charset="utf-8"><title>PD Drone Live</title>'
            '<style>body{background:#101b25;color:#fff;font-family:sans-serif;margin:16px}'
            'img{width:100%;max-width:960px;display:block;margin-bottom:8px}a{color:#8cf}</style>'
            f'<h2>PD Drone LIVE</h2>{imgs}<p><a href="/raw.mjpg">raw</a> · '
            '<a href="/snapshot.jpg">snapshot</a></p><pre id="s"></pre>'
            '<script>setInterval(async()=>{try{s.textContent=JSON.stringify(await'
            '(await fetch("/health")).json(),null,1)}catch(e){s.textContent='
            '"DISCONNECTED"}},1000)</script>').encode()


def make_server(bind, port):
    """Bind before any camera is opened: if the port is taken (usually a tracker that is still
    running), exit with the reason while no capture thread exists yet."""
    try:
        return ThreadingHTTPServer((bind, port), BaseHTTPRequestHandler)
    except OSError as exc:
        return exc


def serve(server, shared, sources, stop):
    """sources: {'down': Source, ['front': Source]}. Every viewer shares the frames the tracker
    already captured; nothing here opens a camera."""
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def reply(self, ctype, body):
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def raw_jpeg(self):
            """(key, jpeg): key is the frame's capture stamp, or a 0.5 s tick for the
            'no video' placeholder, so a stream sends each frame once."""
            item = sources['down'].latest()
            if item is None or time.monotonic() - item[0] >= 2:
                return int(time.monotonic() * 2), no_video(sources['down'].error)
            return item[0], cv2.imencode('.jpg', item[1], [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()

        def stream(self, next_jpeg):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            last = object()
            while not stop.is_set():
                key, jpeg = next_jpeg()
                if key != last:
                    last = key
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpeg
                                     + b'\r\n')
                stop.wait(0.02)

        def do_GET(self):
            try:
                self.route(self.path.split('?')[0])
            except (BrokenPipeError, ConnectionResetError):
                pass                          # viewer went away mid-reply: normal, not an error

        def route(self, path):
            if path == '/':
                self.reply('text/html; charset=utf-8', page(sources))
            elif path == '/health':
                self.reply('application/json', json.dumps(
                    {**shared.overlay, 'error': shared.error, 'inference_ms': shared.inference_ms,
                     'camera_error': camera_errors(sources)}).encode())
            elif path == '/snapshot.jpg':
                self.reply('image/jpeg', self.raw_jpeg()[1])
            elif path == '/raw.mjpg':
                self.stream(self.raw_jpeg)
            elif path[1:-5] in sources and path.endswith('.mjpg'):
                name = path[1:-5]

                def next_annotated():
                    with shared.lock:
                        item = shared.jpeg.get(name)
                    if item and time.monotonic() - item[0] < 2:
                        return item
                    return int(time.monotonic() * 2), no_video(sources[name].error)
                self.stream(next_annotated)
            else:
                self.send_error(404)

    server.RequestHandlerClass = Handler
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True)
    args = ap.parse_args()
    stage = load_stage(args.config)
    cfg = dict(stage.tracker)
    weights = Path(cfg.get('weights', ''))
    if not weights.is_absolute():
        weights = (stage.path.parent / weights).resolve()
    if not weights.is_file():
        sys.exit(f'weights not found: {weights}')
    cfg['weights'] = str(weights)
    bind, port = cfg.get('web_bind', '127.0.0.1'), int(cfg.get('web_port', 8080))
    server = make_server(bind, port)
    if isinstance(server, OSError):
        other = read_pid(stage.logs_dir, 'requester')
        sys.exit(f'web port {bind}:{port} unavailable ({server.strerror}). '
                 + (f'Another tracker/requester is running as pid {other}; stop it first.' if other
                    else f'Find the holder with: ss -ltnp | grep :{port}'))
    rot, flip = int(cfg.get('rotation_deg', 0)), bool(cfg.get('flip', False))
    sources = {'down': open_source(cfg['down_source'], rot, flip)}
    if cfg.get('front_source'):
        if cfg['front_source'] == cfg['down_source']:
            sys.exit('front_source is the same camera as down_source: leave front_source out '
                     '(one camera is streamed as /down.mjpg and /raw.mjpg)')
        sources['front'] = open_source(cfg['front_source'])
    down = sources['down']

    shared = Shared()
    shared.overlay['dead_zone'] = float(cfg.get('dead_zone', 0.15))
    stop = threading.Event()
    detector = threading.Thread(target=detector_loop, args=(shared, down, cfg, stop), daemon=True)
    detector.start()
    serve(server, shared, sources, stop)

    sender = RequestSender(stage.udp['request_port'], 'tracker')
    status_reader = StatusReader(stage.udp['status_ports'][0])
    runaway = RunawayDetector(window=float(cfg.get('runaway_window', 2.0)),
                              growth=float(cfg.get('runaway_growth', 1.6)))
    bb = Blackbox(stage.logs_dir, 'tracker')
    write_pid(stage.logs_dir, 'requester')
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    max_age = float(cfg.get('max_detection_age', 0.8))
    search_timeout = float(cfg.get('search_timeout', 12.0))
    hfov, gain = float(cfg.get('hfov_rad', 1.2)), float(cfg.get('gain', 0.65))
    max_speed = stage.limits.max_xy_speed
    print(f'[tracker] live video http://{bind}:{port}  (raw: /raw.mjpg, /snapshot.jpg)', flush=True)

    state, last_seen, frozen_reason = 'WAIT_SUPERVISOR', time.monotonic(), None
    cam_errors = {}
    try:
        while not stop.is_set():
            time.sleep(0.05)
            now = time.monotonic()
            status = status_reader.poll()
            with shared.lock:
                det = shared.detection
            fresh = det is not None and det[1] is not None and now - det[0] < max_age
            req = None
            if frozen_reason or shared.error:
                state = frozen_reason or 'DETECTOR_ERROR'
            elif status is None:
                state = 'WAIT_SUPERVISOR'
            else:
                alt = max(0.5, status['vehicle']['alt'])
                if fresh:
                    last_seen = now
                    w, h = det[3]
                    fwd, right, err = velocity(det[1], w, h, alt, hfov, gain, max_speed,
                                               shared.overlay['dead_zone'])
                    state = 'TRACKING'
                    if status['phase'] == 'ACTIVE' and runaway.update(now, err,
                                                                      math.hypot(fwd, right)):
                        frozen_reason = 'RUNAWAY'
                        bb.write('runaway', error=err, request=(fwd, right))
                        print('[tracker] RUNAWAY: error grows while moving to the ball. '
                              'Check camera rotation. Requests stopped.', flush=True)
                        continue
                    req = (fwd, right)
                elif now - last_seen < search_timeout:
                    state, req = 'SEARCH', (0.0, 0.0)
                    runaway.update(now, None, 0.0)
                else:
                    state = 'GIVE_UP'
                if req is not None:
                    # body -> NED with the yaw PX4 reports (the supervisor accepts NED only;
                    # a wrong rotation can only point the wish the wrong way, never past a limit)
                    yaw = status['vehicle'].get('yaw') or 0.0
                    c, s = math.cos(yaw), math.sin(yaw)
                    sender.send('ned', req[0] * c - req[1] * s, req[0] * s + req[1] * c, None,
                                note=state)
            if state != shared.overlay.get('state'):
                print(f'[tracker] {state}', flush=True)
                bb.write('state', state=state, supervisor=status and status['phase'])
            shared.overlay.update(state=state, request=req,
                                  supervisor=status and status['phase'])
            errors = camera_errors(sources)
            if errors != cam_errors:
                cam_errors = errors
                print(f'[tracker] camera: {errors or "ok"}', flush=True)
                bb.write('camera', errors=errors)
            for name, src in sources.items():
                item = src.latest()
                if item:
                    jpeg = draw(item[1], name.upper(), shared, status,
                                det if name == 'down' and fresh else None,
                                req if name == 'down' else None)
                    with shared.lock:
                        shared.jpeg[name] = (item[0], jpeg)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.shutdown()
        # join our threads and release the cameras before the interpreter exits (camera.py
        # CaptureSource.close explains the abort/hang otherwise)
        detector.join(3.0)
        for src in sources.values():
            src.close()
        bb.write('exit', state=state)
        bb.close()
        print('[tracker] stopped: requests end now; supervisor will brake if ACTIVE', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
