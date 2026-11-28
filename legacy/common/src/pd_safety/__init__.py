"""Safety layer (L3) shared by SITL, HITL, indoor and outdoor flight.

Layering (higher layers may only *ask*, lower layers stay safe without them):
  L0 physics (kill switch, prop guards)   L1 pilot RC (always wins)
  L2 PX4 failsafes (fence, battery, link) L3 supervisor (this package)
  L4 tracker / mission (requests only, no MAVLink access)
"""
