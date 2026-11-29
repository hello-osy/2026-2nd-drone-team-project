"""Simulated pilot for SITL / HITL only: arm, take off, switch modes, land.

On the real aircraft these actions belong to the human pilot with the RC transmitter.
This tool refuses to run unless the stage sets allow_sim_pilot = true and the connection is
a network link (never a serial port to a real flight controller).
"""
import argparse
import sys
import time

from pd_safety.config import load_stage
from pd_safety.link import Link, is_serial
from pymavlink import mavutil

m = mavutil.mavlink
ACTIONS = ('takeoff', 'offboard', 'posctl', 'hold', 'land', 'rtl', 'disarm', 'status')


def connect(stage, override=None):
    if not stage.allow_sim_pilot:
        sys.exit(f'sim_pilot refused: stage "{stage.name}" does not allow it (real pilot only)')
    conn = override or stage.sim_pilot.get('connection', 'udpin:0.0.0.0:14550')
    if is_serial(conn):
        sys.exit('sim_pilot refused: serial connection looks like a real flight controller')
    link = Link(conn, source_system=255, source_component=190)
    if not link.wait_heartbeat(15):
        sys.exit(f'no PX4 heartbeat on {conn}')
    return link


def gcs_heartbeat(link, _last=[0.0]):
    """Act as a ground station: PX4 refuses to arm ("No connection to the ground control
    station") until it has received GCS heartbeats."""
    now = time.monotonic()
    if now - _last[0] >= 0.5:
        link.mav.heartbeat_send(m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, 0, 0, m.MAV_STATE_ACTIVE)
        _last[0] = now


def wait_for(link, predicate, timeout, what):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        gcs_heartbeat(link)
        link.poll()
        link.maintain()
        if predicate(link.vehicle()):
            return True
        time.sleep(0.05)
    print(f'timeout waiting for {what}')
    return False


def run(link, action, alt):
    result = None
    if action == 'takeoff':
        v = link.vehicle()
        if v.in_air:
            print('already in air')
            return True
        end = time.monotonic() + 2.0              # let PX4 register this GCS before arming
        while time.monotonic() < end:
            gcs_heartbeat(link)
            link.poll()
            time.sleep(0.05)
        link.arm(True)
        result = link.wait_ack(m.MAV_CMD_COMPONENT_ARM_DISARM)
        print(f'arm ack={result}')
        if not wait_for(link, lambda v: v.armed, 5, 'armed'):
            return False
        link.takeoff()
        print(f'takeoff ack={link.wait_ack(m.MAV_CMD_NAV_TAKEOFF)}')
        return wait_for(link, lambda v: v.pos_ok and v.alt > alt - 0.5, 60, f'altitude {alt} m')
    if action == 'disarm':
        link.arm(False)
        print(f'disarm ack={link.wait_ack(m.MAV_CMD_COMPONENT_ARM_DISARM)}')
        return True
    if action == 'status':
        wait_for(link, lambda v: v.link_ok, 3, 'heartbeat')
        print(link.vehicle().summary())
        return True
    mode = {'offboard': 'OFFBOARD', 'posctl': 'POSCTL', 'hold': 'HOLD', 'land': 'LAND',
            'rtl': 'RTL'}[action]
    link.set_mode(mode)
    result = link.wait_ack(m.MAV_CMD_DO_SET_MODE)
    print(f'set mode {mode} ack={result} '
          '(0=accepted; OFFBOARD is rejected unless the supervisor is streaming)')
    return result == m.MAV_RESULT_ACCEPTED


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--config', required=True)
    ap.add_argument('--connection')
    ap.add_argument('action', choices=ACTIONS)
    args = ap.parse_args()
    stage = load_stage(args.config)
    link = connect(stage, args.connection)
    alt = float(stage.sim_pilot.get('takeoff_alt', stage.limits.alt_target))
    return 0 if run(link, args.action, alt) else 1


if __name__ == '__main__':
    sys.exit(main())
