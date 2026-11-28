"""Safety layer (L3) shared by SITL, HITL, indoor and outdoor flight.

  L0 physics (kill switch, prop guards)    L1 pilot RC (always wins)
  L2 PX4 failsafes (fence, battery, link)  L3 supervisor: decisions in pd_core (Dafny-verified),
                                              I/O in this package (trusted, hand-written)
  L4 tracker / mission (requests only, no MAVLink access)

pd_safety is assembled by build.sh from two source folders:
  safety_critical_dafny_NOT_supported/  core bridge, MAVLink link, supervisor loop, preflight
  not_safety_critical/                  mission, sim_pilot, fault_inject, udp_relay, runaway
"""
