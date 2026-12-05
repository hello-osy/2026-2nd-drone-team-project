"""Camera sources with one interface: latest() -> (monotonic_stamp, BGR frame) or None.

source strings:
  ros:/pd/down/image         ROS 2 sensor_msgs/Image (SITL via ros_gz_bridge)
  0 | /dev/video0            V4L2 device (USB camera on the Jetson)
  http://host:8090/down.mjpg MJPEG URL (Jetson-in-the-loop, from camserver.py)
  gst:<pipeline>             GStreamer pipeline ending in appsink (CSI camera on the Jetson)
"""
import threading
import time

import cv2
import numpy as np

ROTATE = {0: None, 90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
          270: cv2.ROTATE_90_COUNTERCLOCKWISE}


class Source:
    def __init__(self, rotation_deg=0, flip=False):
        if rotation_deg not in ROTATE:
            raise ValueError('rotation_deg must be 0, 90, 180 or 270')
        self.rotate, self.flip = ROTATE[rotation_deg], flip
        self.lock = threading.Lock()
        self.frame = None
        self.error = None
        self.stopping = threading.Event()

    def close(self):
        """Stop background capture before the interpreter exits (see CaptureSource.close)."""
        self.stopping.set()

    def _put(self, frame):
        if self.rotate is not None:
            frame = cv2.rotate(frame, self.rotate)
        if self.flip:
            frame = cv2.flip(frame, 1)
        with self.lock:
            self.frame = (time.monotonic(), frame)

    def latest(self):
        with self.lock:
            return self.frame


def _open_v4l2(dev, width=640, height=480, fps=30):
    """USB camera: MJPG at a small size, otherwise OpenCV may pick raw YUYV at full resolution
    and get a few fps over USB. Also turn off 'exposure_dynamic_framerate' (some UVC cameras,
    e.g. the Innomaker U20CAM, ship with it on and drop to ~2 fps in dim rooms); the control
    resets whenever the camera is replugged, so set it on every open."""
    path = f'/dev/video{dev}' if isinstance(dev, int) else dev
    try:
        import subprocess
        subprocess.run(['v4l2-ctl', '-d', path, '--set-ctrl=exposure_dynamic_framerate=0'],
                       capture_output=True, timeout=3)
    except (OSError, subprocess.SubprocessError):
        pass                                  # no v4l2-ctl or no such control: fine
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)       # newest frame, not a queue of old ones
    return cap


class CaptureSource(Source):
    def __init__(self, spec, **kw):
        super().__init__(**kw)
        if spec.startswith('gst:'):
            self.cap = cv2.VideoCapture(spec[4:], cv2.CAP_GSTREAMER)
        elif spec.isdigit() or spec.startswith('/dev/'):
            self.cap = _open_v4l2(int(spec) if spec.isdigit() else spec)
        else:
            self.cap = cv2.VideoCapture(spec)
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def close(self, timeout=2.0):
        """Stop the reader thread, then release the device. Must run before the interpreter
        exits: a daemon thread still inside cap.read() at exit is force-unwound through
        OpenCV's C++ code, which aborts with 'FATAL: exception not rethrown' and can leave the
        process hanging instead of exiting (seen on the Jetson with V4L2 cameras)."""
        super().close()
        self.thread.join(timeout)
        if not self.thread.is_alive():
            self.cap.release()

    def _loop(self):
        while not self.stopping.is_set():
            ok, frame = self.cap.read()
            if ok:
                self._put(frame)
            else:
                self.error = 'capture read failed'
                time.sleep(0.1)


_ros_node = None


def _ros():
    global _ros_node
    if _ros_node is None:
        import rclpy
        rclpy.init()
        _ros_node = rclpy.create_node('pd_tracker_cameras')
        threading.Thread(target=rclpy.spin, args=(_ros_node,), daemon=True).start()
    return _ros_node


class RosSource(Source):
    ENCODINGS = {'rgb8': (3, cv2.COLOR_RGB2BGR), 'bgr8': (3, None),
                 'rgba8': (4, cv2.COLOR_RGBA2BGR), 'bgra8': (4, cv2.COLOR_BGRA2BGR)}

    def __init__(self, topic, **kw):
        super().__init__(**kw)
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        _ros().create_subscription(Image, topic, self._receive, qos_profile_sensor_data)

    def _receive(self, msg):
        enc = self.ENCODINGS.get(msg.encoding)
        if enc is None:
            self.error = f'unsupported encoding {msg.encoding}'
            return
        ch, conv = enc
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        frame = rows[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
        self._put(cv2.cvtColor(frame, conv) if conv is not None else frame.copy())


def open_source(spec, rotation_deg=0, flip=False):
    if spec.startswith('ros:'):
        return RosSource(spec[4:], rotation_deg=rotation_deg, flip=flip)
    return CaptureSource(spec, rotation_deg=rotation_deg, flip=flip)
