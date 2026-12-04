"""Safety layer (L3) shared by SITL, HITL, indoor and outdoor flight.

  L0 physics (kill switch, prop guards)    L1 pilot RC (always wins)
  L2 PX4 failsafes (fence, battery, link)  L3 supervisor: decisions in pd_core (Dafny-verified),
                                              I/O in this package (trusted, hand-written)
  L4 tracker / mission (requests only, no MAVLink access)

pd_safety is assembled by build.sh from two source folders:
  safety_critical_dafny_NOT_supported/  core bridge, MAVLink link, supervisor loop, preflight
  not_safety_critical/                  mission, sim_pilot, fault_inject, udp_relay, runaway
"""
import os as _os

# MAVLink 2 for every pymavlink user in this package. pymavlink picks the protocol when
# mavutil is first imported; in MAVLink 1 mode the extension fields this layer relies on
# (BATTERY_STATUS.charge_state, GPS_RAW_INT.h_acc / v_acc) are never sent or decoded, so the
# battery warning and the GNSS gate would silently see "unknown". PX4 answers in MAVLink 2
# once it receives MAVLink 2 (MAV_PROTO_VER 0).
_os.environ.setdefault('MAVLINK20', '1')
