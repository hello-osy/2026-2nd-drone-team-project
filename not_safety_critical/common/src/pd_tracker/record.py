"""Flight video on disk: the down camera while the supervisor is ACTIVE (autonomous flight).

Made to survive the Jetson losing power in the air:
  - MPEG-TS container: no index or trailer, so a file that simply stops is still playable up to
    its last complete packet (an .mp4 written the usual way is unreadable until it is closed).
  - A key frame every second, so playback can start anywhere and a damaged end costs < 1 s.
  - The tracker itself writes the encoder's output to the file and calls fsync once a second:
    at most about one second of video sits in memory, the rest is on the SSD.
  - One file per autonomous episode, named by its start time.

The encoder is a separate gst-launch-1.0 process (raw BGR frames in on stdin, MPEG-TS out on
stdout), like stream.py: if it dies, recording reports an error and tracking goes on.
Play a file with: ffplay / vlc / mpv <file>.ts   (or QGC-independent: gst-play-1.0 <file>.ts)
"""
import os
import shutil
import subprocess
import threading
import time
from pathlib import Path

MIN_FREE_BYTES = 2 * 1024 ** 3        # stop recording rather than fill the disk


def pipeline(width, height, kbps=3000, fps=15):
    """gst-launch-1.0 arguments: BGR frames on stdin -> H.264 in MPEG-TS on stdout."""
    return ['gst-launch-1.0', '-q', 'fdsrc', 'fd=0', '!',
            'rawvideoparse', 'format=bgr', f'width={int(width)}', f'height={int(height)}',
            f'framerate={int(fps)}/1', '!', 'videoconvert', '!', 'video/x-raw,format=I420', '!',
            'x264enc', 'tune=zerolatency', 'speed-preset=ultrafast', f'key-int-max={int(fps)}',
            f'bitrate={int(kbps)}', '!', 'h264parse', 'config-interval=-1', '!',
            'mpegtsmux', '!', 'fdsink', 'fd=1', 'sync=false']


def fsync_dir(path):
    """Make a new file's directory entry durable (otherwise the name can vanish on power loss)."""
    try:
        fd = os.open(str(path), os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    except OSError:
        pass


class Recorder:
    """update(frame, active) every tracker cycle. While `active` with a frame: recording (a new
    file is started when needed). Otherwise the current file is closed. Never raises: problems
    show in describe() (-> /health and the video overlay)."""
    SYNC_S = 1.0

    def __init__(self, directory, kbps=3000, fps=15, command=pipeline, clock=time.time):
        self.dir = Path(directory)
        self.kbps, self.fps, self.command, self.clock = int(kbps), int(fps), command, clock
        self.error = None
        self.path = None               # file being written
        self.last_path = None
        self.bytes = 0
        self.frame = None
        self.active = False
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.proc = self.file = self.reader = None
        self.size = None
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def describe(self):
        return {'recording': self.path is not None, 'file': str(self.path or self.last_path or ''),
                'bytes': self.bytes, 'error': self.error}

    def update(self, frame, active):
        with self.lock:
            self.frame, self.active = frame, bool(active) and frame is not None

    # ---- encoder process and file --------------------------------------------------------
    def _open(self, frame):
        self.dir.mkdir(parents=True, exist_ok=True)
        if shutil.disk_usage(self.dir).free < MIN_FREE_BYTES:
            raise OSError('less than 2 GB free: not recording')
        args = self.command(frame.shape[1], frame.shape[0], self.kbps, self.fps)
        if shutil.which(args[0]) is None:
            raise OSError(f'{args[0]} not found')
        name = time.strftime('offboard-%Y%m%d-%H%M%S', time.localtime(self.clock()))
        path, n = self.dir / f'{name}.ts', 1
        while path.exists():           # two episodes within one second
            n += 1
            path = self.dir / f'{name}-{n}.ts'
        self.file = open(path, 'wb', buffering=0)
        fsync_dir(self.dir)
        self.proc = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE)
        self.size, self.path, self.bytes = frame.shape[:2], path, 0
        self.reader = threading.Thread(target=self._drain, args=(self.proc, self.file), daemon=True)
        self.reader.start()

    def _drain(self, proc, out):
        """Encoder output -> file, fsync once a second (and at the end)."""
        last_sync = time.monotonic()
        try:
            while True:
                chunk = proc.stdout.read1(65536)
                if not chunk:
                    break
                out.write(chunk)
                self.bytes += len(chunk)
                if time.monotonic() - last_sync >= self.SYNC_S:
                    os.fsync(out.fileno())
                    last_sync = time.monotonic()
        except (OSError, ValueError) as exc:
            self.error = f'recording: {exc}'
        finally:
            try:
                os.fsync(out.fileno())
                out.close()
            except (OSError, ValueError):
                pass

    def _close(self):
        proc, reader = self.proc, self.reader
        self.proc = self.reader = self.file = None
        if self.path is not None:
            self.last_path, self.path = self.path, None
        if proc is None:
            return
        try:
            proc.stdin.close()         # end of stream: the encoder flushes and exits
        except OSError:
            pass
        try:
            proc.wait(3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        if reader is not None:
            reader.join(3.0)

    def _loop(self):
        period = 1.0 / self.fps
        nxt = time.monotonic()
        retry_at = 0.0
        while not self.stopping.is_set():
            nxt += period
            self.stopping.wait(max(0.0, nxt - time.monotonic()))
            with self.lock:
                frame, active = self.frame, self.active
            if not active:
                self._close()
                continue
            if time.monotonic() < retry_at:
                continue
            try:
                if self.proc is not None and frame.shape[:2] != self.size:
                    self._close()      # picture size changed: new file
                if self.proc is None:
                    self._open(frame)
                self.proc.stdin.write(frame.tobytes())
                self.error = None
            except (OSError, ValueError) as exc:
                err = b''
                if self.proc is not None and self.proc.poll() is not None:
                    err = self.proc.stderr.read() or b''
                self.error = 'recording: ' + (err.decode(errors='replace').strip()[-160:] or str(exc))
                self._close()
                retry_at = time.monotonic() + 2.0
                nxt = time.monotonic()
        self._close()

    def close(self):
        self.stopping.set()
        self.thread.join(5.0)
