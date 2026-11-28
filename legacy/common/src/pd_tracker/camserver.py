"""Simulation PC: serve Gazebo camera topics as plain MJPEG for a remote Jetson tracker.

  http://<PC_IP>:8090/down.mjpg   http://<PC_IP>:8090/front.mjpg
"""
import argparse
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

from pd_tracker.camera import open_source


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', type=int, default=8090)
    ap.add_argument('--bind', default='0.0.0.0')
    args = ap.parse_args()
    sources = {'down': open_source('ros:/pd/down/image'),
               'front': open_source('ros:/pd/front/image')}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def do_GET(self):
            name = self.path.strip('/').split('.')[0]
            if name not in sources:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            last = None
            try:
                while True:
                    item = sources[name].latest()
                    if item and item[0] != last:
                        last = item[0]
                        jpeg = cv2.imencode('.jpg', item[1], [cv2.IMWRITE_JPEG_QUALITY, 85])[1]
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'
                                         + jpeg.tobytes() + b'\r\n')
                    time.sleep(0.01)
            except (BrokenPipeError, ConnectionResetError):
                pass

    print(f'[camserver] http://{args.bind}:{args.port}/down.mjpg and /front.mjpg', flush=True)
    ThreadingHTTPServer((args.bind, args.port), Handler).serve_forever()


if __name__ == '__main__':
    sys.exit(main())
