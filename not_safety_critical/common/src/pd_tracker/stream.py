"""Live video to QGroundControl: annotated frames -> H.264 / H.265 -> RTP over UDP.

QGC: Application Settings -> Video -> Source "UDP h.264 Video Stream" (or "UDP h.265"), port 5600.

The encoder runs as its own gst-launch-1.0 process fed raw BGR frames on stdin, so a crash or
stall there never takes the tracker down (the tracker's OpenCV wheel has no GStreamer anyway).
The Orin Nano has no hardware video encoder: x264 / x265 run on the CPU. At 480x640 15 fps H.264
is light; H.265 costs noticeably more CPU for the same picture.
"""
import shutil
import subprocess
import threading
import time

import cv2

CODECS = {
    'h264': ['x264enc', 'tune=zerolatency', 'speed-preset=ultrafast', 'key-int-max={gop}',
             'bitrate={kbps}', '!', 'video/x-h264,profile=baseline', '!',
             'rtph264pay', 'config-interval=1', 'pt=96'],
    'h265': ['x265enc', 'tune=zerolatency', 'speed-preset=ultrafast', 'key-int-max={gop}',
             'bitrate={kbps}', '!', 'rtph265pay', 'config-interval=1', 'pt=96'],
}


def pipeline(width, height, host, port, codec='h264', kbps=1500, fps=15):
    """gst-launch-1.0 arguments: BGR frames on stdin -> RTP/UDP to host:port."""
    if codec not in CODECS:
        raise ValueError(f'stream_codec must be one of {sorted(CODECS)}, not {codec!r}')
    if not host:
        raise ValueError('stream_host is empty')
    enc = [a.format(gop=int(fps), kbps=int(kbps)) for a in CODECS[codec]]
    return (['gst-launch-1.0', '-q', 'fdsrc', 'fd=0', '!',
             'rawvideoparse', 'format=bgr', f'width={width}', f'height={height}',
             f'framerate={int(fps)}/1', '!', 'videoconvert', '!', 'video/x-raw,format=I420', '!']
            + enc + ['!', 'udpsink', f'host={host}', f'port={int(port)}', 'sync=false'])


class UdpStream:
    """Push frames with put(); a writer thread feeds the newest one to the encoder at `fps`.
    The raw parser needs the frame size up front: it is taken from the first camera frame
    (placeholders are resized to it); if only placeholders came so far and a camera frame of
    another size arrives, the encoder restarts at that size. If the encoder exits, the error
    shows in /health and it restarts."""
    RESTART_S = 2.0

    def __init__(self, host, port=5600, codec='h264', kbps=1500, fps=15):
        pipeline(2, 2, host, port, codec, kbps, fps)          # validate now, not in the thread
        self.host, self.port, self.codec, self.kbps, self.fps = host, int(port), codec, kbps, fps
        self.error = None if shutil.which('gst-launch-1.0') else 'gst-launch-1.0 not found'
        self.size = None
        self.size_real = False
        self.frame = None
        self.real = False
        self.proc = None
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def describe(self):
        return {'to': f'udp://{self.host}:{self.port}', 'codec': self.codec, 'error': self.error}

    def put(self, frame, real=True):
        """real=False for a 'no video' placeholder."""
        with self.lock:
            self.frame, self.real = frame, real

    def _start(self):
        h, w = self.size
        args = pipeline(w, h, self.host, self.port, self.codec, self.kbps, self.fps)
        self.proc = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                     stderr=subprocess.PIPE)

    def _stop_proc(self):
        if self.proc is None:
            return
        try:
            self.proc.stdin.close()
        except OSError:
            pass
        try:
            self.proc.wait(1.0)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        self.proc = None

    def _loop(self):
        period = 1.0 / self.fps
        nxt = time.monotonic()
        while not self.stopping.is_set():
            nxt += period
            self.stopping.wait(max(0.0, nxt - time.monotonic()))
            with self.lock:
                frame, real = self.frame, self.real
            if frame is None or self.error == 'gst-launch-1.0 not found':
                continue
            if self.size is None or (real and not self.size_real and frame.shape[:2] != self.size):
                self._stop_proc()
                self.size, self.size_real = frame.shape[:2], real
            if frame.shape[:2] != self.size:
                frame = cv2.resize(frame, (self.size[1], self.size[0]))
            try:
                if self.proc is None:
                    self._start()
                self.proc.stdin.write(frame.tobytes())
                self.error = None
            except (OSError, ValueError):                  # encoder exited: report, back off
                err = b''
                if self.proc is not None and self.proc.poll() is not None:
                    err = self.proc.stderr.read() or b''
                self.error = 'encoder stopped: ' + (err.decode(errors='replace').strip()[-160:]
                                                    or 'no message')
                self._stop_proc()
                self.stopping.wait(self.RESTART_S)
                nxt = time.monotonic()

    def close(self):
        self.stopping.set()
        self.thread.join(2.0)
        self._stop_proc()
