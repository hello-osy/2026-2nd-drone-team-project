"""Tracker (L4): down camera -> YOLO -> body velocity request -> supervisor. Live video to QGC.

Tracker states (shown on video):
  WAIT_SUPERVISOR  no supervisor status -> sends nothing
  TRACKING         ball seen, requesting motion toward it (dead zone -> zero)
  SEARCH           ball lost < search_timeout -> requests zero velocity (hover)
  GIVE_UP          ball lost >= search_timeout -> stops sending; supervisor brakes, pilot lands
  NO_CAMERA        no fresh camera frame -> stops sending AT ONCE (blind); supervisor brakes,
                   goes silent, PX4 falls back to Position
  NO_DETECTION     frames arrive but the detector does not keep up -> same as NO_CAMERA
  RUNAWAY          error grows while moving toward ball -> stops sending for good
Requests while the supervisor is STANDBY are shadow requests: logged, drawn, never flown.

One camera, one owner: a V4L2 camera streams to a single process, so the tracker is the only
program that opens it. Everything else gets its frames from the tracker:
  video             annotated down camera (box, arrow, states) as H.264 / H.265 over RTP/UDP to
                    QGC (stream_host:stream_port, default 5600; see stream.py)
  /                 web page: /health and a refreshing snapshot
  /snapshot.jpg     one raw frame (focus checks, dataset capture)
  /health           JSON: tracker state, inference_ms, camera errors, stream status, flow
  flow              [flow] enabled: optical flow of the down camera (flow.py) as JSON to the
                    supervisor (127.0.0.1:flow_port), which relays it to PX4 as OPTICAL_FLOW_RAD
                    when [flow] forward = true
"""
import argparse
import json
import math
import signal
import socket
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
from pd_tracker.flow import FlowEstimator
from pd_tracker.record import Recorder
from pd_tracker.stream import UdpStream

BALL_NAMES = ('sports ball', 'ball', 'soccer ball', 'soccer_ball')


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.detection = None      # (stamp, (cx, cy), conf, (w, h))
        self.frame = {}            # name -> (capture stamp, annotated BGR image)
        self.stream = None         # UdpStream or None
        self.recorder = None       # Recorder or None
        self.overlay = {}
        self.error = None
        self.inference_ms = 0.0
        self.flow = None           # dict for /health and the overlay, or None (flow off)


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


def flow_loop(shared, down, hfov, port, stop, work_width=320):
    """Optical flow on every new down-camera frame -> JSON datagram to the supervisor.
    Runs beside the detector (CPU, a few ms per frame); a failure here never stops tracking."""
    try:
        est = FlowEstimator(hfov, work_width=work_width)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        addr = ('127.0.0.1', port)
        last, n, t_fps, fps = None, 0, time.monotonic(), 0.0
        while not stop.is_set():
            item = down.latest()
            if item is None or item[0] == last:
                time.sleep(0.003)
                continue
            last = item[0]
            sample = est.update(item[0], item[1])
            if sample is None:
                continue
            sock.sendto(json.dumps(sample.to_dict()).encode(), addr)
            n += 1
            now = time.monotonic()
            if now - t_fps >= 2.0:
                fps, n, t_fps = n / (now - t_fps), 0, now
            rx, ry = sample.rate()
            shared.flow = {'q': sample.quality, 'tracks': sample.tracks, 'fps': round(fps, 1),
                           'rate_x': round(rx, 3), 'rate_y': round(ry, 3), 'error': None}
    except Exception as exc:  # noqa: BLE001 - shown in /health and on video
        shared.flow = {'error': f'flow: {exc}'}


ARROW_PX = 150          # arrow length in pixels per m/s


def flown_command(status):
    """Supervisor status -> (forward, right, up, flown) in m/s in the body frame, or None.
    The command is north/east/down; the picture's up is the vehicle's nose, so it is turned by
    the heading. flown: True for the ACTIVE command, False for the STANDBY shadow command."""
    if not status:
        return None
    flown = status.get('phase') == 'ACTIVE' and status.get('command') is not None
    cmd = status.get('command') if flown else status.get('shadow')
    yaw = (status.get('vehicle') or {}).get('yaw')
    if not cmd or yaw is None:
        return None
    vn, ve = cmd['vn'], cmd['ve']
    return (vn * math.cos(yaw) + ve * math.sin(yaw), -vn * math.sin(yaw) + ve * math.cos(yaw),
            -cmd['vd'], flown)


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
        fwd, right = req                       # what the tracker asks for: thin grey
        tip = (int(w / 2 + right * ARROW_PX), int(h / 2 - fwd * ARROW_PX))
        cv2.arrowedLine(img, (w // 2, h // 2), tip, (160, 160, 160), 1)
    move = flown_command(status)
    if move is None and req is not None:
        # No supervisor command (not armed, latched, braking...): show where the vehicle WOULD
        # be asked to go, so the direction can be checked on the ground with the motors off.
        # Orange = the tracker's request only, not limited by the supervisor, never flown.
        move = (req[0], req[1], 0.0, None)
    if move is not None:
        # What the supervisor does with the request (after speed, accel and fence limits).
        # Green = ACTIVE, really sent to PX4. Yellow = STANDBY shadow, computed but not flown.
        fwd, right, up, flown = move
        color = {True: (0, 255, 0), False: (0, 200, 255), None: (0, 128, 255)}[flown]
        name = {True: 'FLY', False: 'shadow', None: 'request (not flown)'}[flown]
        centre = (w // 2, h // 2)
        tip = (int(w / 2 + right * ARROW_PX), int(h / 2 - fwd * ARROW_PX))
        if tip == centre:
            cv2.circle(img, centre, 9, color, 2)                  # hover
        else:
            cv2.arrowedLine(img, centre, tip, color, 4, tipLength=0.3)
        label = f'{name} {math.hypot(fwd, right):.2f} m/s'
        if abs(up) >= 0.05:
            label += f'  {"UP" if up > 0 else "DOWN"} {abs(up):.2f}'
        for thick, col in ((3, (0, 0, 0)), (1, color)):
            cv2.putText(img, label, (10, h - 12), 0, .55, col, thick)
    phase = status['phase'] if status else 'NO SUPERVISOR'
    lines = [f'{title} | tracker {shared.overlay.get("state", "?")} | supervisor {phase}']
    if status:
        v = status['vehicle']
        lines.append(f'mode {v["mode"]} alt {v["alt"]:.1f} m  bat {v["battery_pct"]}  '
                     f'{status["reason"][:48]}')
    if shared.error:
        lines.append(shared.error[:70])
    fl = shared.flow
    if fl:
        lines.append(fl['error'][:70] if fl.get('error') else
                     f'flow q {fl["q"]:3d} n {fl["tracks"]:3d} {fl["fps"]:.0f} fps  '
                     f'rate {fl["rate_x"]:+.2f} {fl["rate_y"]:+.2f} rad/s')
    for i, text in enumerate(lines):
        cv2.putText(img, text, (10, 22 + 20 * i), 0, .5, (0, 0, 0), 3)
        cv2.putText(img, text, (10, 22 + 20 * i), 0, .5, (255, 255, 255), 1)
    return img


def no_video(reason):
    img = np.zeros((240, 320, 3), np.uint8)
    cv2.putText(img, 'NO / STALE VIDEO', (40, 110), 0, .7, (0, 100, 255), 2)
    for i in range(0, min(len(reason or ''), 120), 40):
        cv2.putText(img, reason[i:i + 40], (8, 145 + i // 40 * 18), 0, .4, (255, 255, 255), 1)
    return img


def camera_errors(sources):
    return {name: src.error for name, src in sources.items() if src.error}


def page():
    return ('<!doctype html><meta charset="utf-8"><title>PD Drone</title>'
            '<style>body{background:#101b25;color:#fff;font-family:sans-serif;margin:16px}'
            'img{width:100%;max-width:480px;display:block;margin-bottom:8px}</style>'
            '<h2>PD Drone</h2><p>Live video: QGC (UDP, see "stream" below). '
            'Snapshot every 2 s:</p><img id="i" src="/snapshot.jpg"><pre id="s"></pre>'
            '<script>setInterval(async()=>{i.src="/snapshot.jpg?"+Date.now();'
            'try{s.textContent=JSON.stringify(await(await fetch("/health")).json(),null,1)}'
            'catch(e){s.textContent="DISCONNECTED"}},2000)</script>').encode()


def make_server(bind, port):
    """Bind before any camera is opened: if the port is taken (usually a tracker that is still
    running), exit with the reason while no capture thread exists yet."""
    try:
        return ThreadingHTTPServer((bind, port), BaseHTTPRequestHandler)
    except OSError as exc:
        return exc


def serve(server, shared, sources, stop):
    """sources: {'down': Source, ['front': Source]}. Serves health and snapshots from the frames
    the tracker already captured; nothing here opens a camera."""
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
            item = sources['down'].latest()
            img = (no_video(sources['down'].error)
                   if item is None or time.monotonic() - item[0] >= 2 else item[1])
            return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()

        def do_GET(self):
            try:
                self.route(self.path.split('?')[0])
            except (BrokenPipeError, ConnectionResetError):
                pass                          # viewer went away mid-reply: normal, not an error

        def route(self, path):
            if path == '/':
                self.reply('text/html; charset=utf-8', page())
            elif path == '/health':
                self.reply('application/json', json.dumps(
                    {**shared.overlay, 'error': shared.error, 'inference_ms': shared.inference_ms,
                     'camera_error': camera_errors(sources), 'flow': shared.flow,
                     'stream': shared.stream.describe() if shared.stream else None,
                     'record': shared.recorder.describe() if shared.recorder else None}).encode())
            elif path == '/snapshot.jpg':
                self.reply('image/jpeg', self.raw_jpeg())
            else:
                self.send_error(404)

    server.RequestHandlerClass = Handler
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True)
    ap.add_argument('--stream-host', help='QGC laptop address for the video (overrides '
                    'stream_host in stage.toml; "" turns the stream off)')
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
                     '(one camera: the tracker streams it)')
        sources['front'] = open_source(cfg['front_source'])
    down = sources['down']

    shared = Shared()
    shared.overlay['dead_zone'] = float(cfg.get('dead_zone', 0.15))
    stream_host = cfg.get('stream_host', '') if args.stream_host is None else args.stream_host
    view = cfg.get('stream_view', 'down')
    if view not in sources:
        sys.exit(f'stream_view {view!r} is not a configured source ({", ".join(sources)})')
    if stream_host:
        shared.stream = UdpStream(stream_host, int(cfg.get('stream_port', 5600)),
                                  cfg.get('stream_codec', 'h264'),
                                  int(cfg.get('stream_kbps', 1500)), int(cfg.get('stream_fps', 15)))
    if cfg.get('record', False):
        shared.recorder = Recorder(stage.logs_dir / 'video', int(cfg.get('record_kbps', 3000)),
                                   int(cfg.get('record_fps', 15)))
    record_overlay = bool(cfg.get('record_overlay', False))
    stop = threading.Event()
    detector = threading.Thread(target=detector_loop, args=(shared, down, cfg, stop), daemon=True)
    detector.start()
    flow_cfg = stage.raw.get('flow', {})
    flow_thread = None
    if flow_cfg.get('enabled', False):
        flow_thread = threading.Thread(
            target=flow_loop, args=(shared, down, float(cfg.get('hfov_rad', 1.2)),
                                    int(stage.udp['flow_port']), stop,
                                    int(flow_cfg.get('work_width', 320))), daemon=True)
        flow_thread.start()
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
    video = (f'{shared.stream.codec} udp://{shared.stream.host}:{shared.stream.port} ({view})'
             if shared.stream else 'off (no stream_host)')
    print(f'[tracker] video to QGC: {video}; health http://{bind}:{port}/health; flow '
          + (f'-> 127.0.0.1:{stage.udp["flow_port"]}' if flow_thread else 'off'), flush=True)

    state, last_seen, frozen_reason = 'WAIT_SUPERVISOR', time.monotonic(), None
    cam_errors = {}
    try:
        while not stop.is_set():
            time.sleep(0.05)
            now = time.monotonic()
            status = status_reader.poll()
            with shared.lock:
                det = shared.detection
            cam = down.latest()
            cam_ok = cam is not None and now - cam[0] < max_age          # camera delivers frames
            seeing = cam_ok and det is not None and now - det[0] < max_age   # ... and they get analysed
            fresh = seeing and det[1] is not None
            req = None
            preview = None        # drawn only, never sent
            if frozen_reason or shared.error:
                state = frozen_reason or 'DETECTOR_ERROR'
            elif status is None:
                state = 'WAIT_SUPERVISOR'
                if fresh:
                    # No supervisor (bench, indoors): still show which way the ball would pull
                    # the vehicle. The height is unknown, so it is taken as 0.5 m: the direction
                    # is right, the length means nothing. Nothing is sent to anyone.
                    preview = velocity(det[1], det[3][0], det[3][1], 0.5, hfov, gain, max_speed,
                                       shared.overlay['dead_zone'])[:2]
            elif not seeing:
                # No picture (camera unplugged, stalled, detector stuck): we are blind, so no
                # request at all, not even "stay". The supervisor then brakes (RequestStale) and
                # goes silent, and PX4 falls back to Position (COM_OBL_RC_ACT). "No ball in a
                # good picture" is different: that is SEARCH below.
                state = 'NO_CAMERA' if not cam_ok else 'NO_DETECTION'
                runaway.update(now, None, 0.0)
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
            if shared.recorder:
                # autonomous flight (supervisor ACTIVE) with a live picture -> on disk
                recording = bool(status) and status['phase'] == 'ACTIVE' and cam_ok
                frame = None
                if recording:
                    frame = (draw(cam[1], 'DOWN', shared, status, det if fresh else None, req)
                             if record_overlay else cam[1])
                shared.recorder.update(frame, recording)
                rec = shared.recorder.describe()
                if rec['file'] != shared.overlay.get('record_file') and rec['recording']:
                    print(f'[tracker] recording {rec["file"]}', flush=True)
                    bb.write('record', file=rec['file'])
                shared.overlay.update(record_file=rec['file'], recording=rec['recording'],
                                      record_error=rec['error'])
            if shared.stream:
                src = sources[view]
                item = src.latest()
                if item and now - item[0] < 2:
                    shared.stream.put(draw(item[1], view.upper(), shared, status,
                                           det if view == 'down' and fresh else None,
                                           (req if req is not None else preview)
                                           if view == 'down' else None))
                else:
                    shared.stream.put(no_video(src.error), real=False)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.shutdown()
        if shared.stream:
            shared.stream.close()
        if shared.recorder:
            shared.recorder.close()
        # join our threads and release the cameras before the interpreter exits (camera.py
        # CaptureSource.close explains the abort/hang otherwise)
        detector.join(3.0)
        if flow_thread:
            flow_thread.join(3.0)
        for src in sources.values():
            src.close()
        bb.write('exit', state=state)
        bb.close()
        print('[tracker] stopped: requests end now; supervisor will brake if ACTIVE', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
