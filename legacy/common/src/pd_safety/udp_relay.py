"""Jetson-in-the-loop relay (runs on the simulation PC).

PX4 SITL sends its onboard MAVLink stream to 127.0.0.1:14540. This relay binds that port
and forwards both directions to the Jetson, whose supervisor uses
connection = "udpout:<PC_IP>:14540". The Jetson's address is learned from its first packet.
"""
import argparse
import socket
import sys


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', type=int, default=14540)
    args = ap.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', args.port))
    px4, jetson = None, None
    print(f'[relay] listening on :{args.port}; waiting for PX4 and Jetson', flush=True)
    while True:
        data, addr = sock.recvfrom(65536)
        if addr[0].startswith('127.'):
            if px4 != addr:
                px4 = addr
                print(f'[relay] PX4 at {addr}', flush=True)
            if jetson:
                sock.sendto(data, jetson)
        else:
            if jetson != addr:
                jetson = addr
                print(f'[relay] Jetson at {addr}', flush=True)
            if px4:
                sock.sendto(data, px4)


if __name__ == '__main__':
    sys.exit(main())
