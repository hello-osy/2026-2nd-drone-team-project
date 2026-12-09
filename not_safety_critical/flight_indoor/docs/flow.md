# Down-camera optical flow (indoor position hold)

Goal: hold position indoors in PX4 Position mode with no GPS. The barometer gives height
(EKF2_HGT_REF 0); the down camera gives horizontal motion. Monocular flow has no metric scale
on its own: it is scaled by the camera height above the floor.

**PX4 1.16 never starts OPTICAL_FLOW_RAD fusion without a rangefinder or GPS.** Its start gate
needs a valid terrain estimate or another horizontal aid, and terrain only becomes valid from a
rangefinder or from flow that is already fused (flight 2026-12-09: flow arrived with quality
255 and small innovations, but `cs_opt_flow` stayed 0 and Position mode was refused in the air).
So the supervisor converts each flow sample itself (`pd_safety/flow_ev.py`): flow rate minus the
FC gyro over the same interval, times the camera height (PX4 local z relative to z on the floor,
plus `[flow].cam_height`), and sends the result as an ODOMETRY body velocity that EKF2 fuses as
external vision (`EKF2_EV_CTRL 4`, `EKF2_OF_CTRL 0`). OPTICAL_FLOW_RAD is still sent, for the log. A rangefinder makes the scale far better: indoor
baro noise near the floor (prop wash) is about ±0.3 m, which at 1 m height is a ~30 % speed error.

```
U20CAM -> tracker (camera owner) -- flow.py: LK tracks + RANSAC similarity fit
            | JSON {t, dt_us, x, y, q} over UDP 127.0.0.1:[udp].flow_port (14663)
            v
         supervisor -- FlowInbox: validate, drop stale -> Link.send_optical_flow (log only)
            |             + FlowToVelocity: - gyro (ATTITUDE, shifted by gyro_lag_s), x height
            | ODOMETRY: body FRD velocity, NaN pose, vz 0 with a 5 m/s sd
            v
         PX4: vehicle_visual_odometry -> EKF2 external vision velocity (EKF2_EV_CTRL 4)
```

The supervisor owns the serial port, so the flow rides through it as a sensor relay. It is not
an input to the verified core. Both the tracker and the supervisor must run for PX4 to get flow;
if either stops, the flow stops and PX4 drops back to Altitude-mode behaviour.

## Bring-up, in order

Do every step with **props off** unless the step says otherwise.

1. **Floor check, offline.** Film the floor with the drone camera at flight height while
   walking a known path (2 m forward, then back). Then run:
   `python -m pd_tracker.flow_replay floor.mp4 --rotation 270 --hfov <measured> --height 1.0 --out out/ --video`
   - Quality should stay above 0 for 90 % of frames or more.
   - `trajectory.png` should show about 2 m.
   - Plain or shiny floors give low quality. Lay down a textured mat if needed.
2. **Measure `[tracker].hfov_rad`.** Measured 0.85 rad on 2026-12-09 (A4 at 43 cm). The flow
   scale is directly proportional to it; measure again if the camera or its resolution changes. Use the FOV across the ROTATED frame: tape two marks a known
   distance D apart on the floor, hold the camera at height H, and move it until the marks touch
   the left and right edges. Then hfov = 2·atan(D / 2H).
3. **Shadow run.** `[flow] enabled/forward = true`. Ideally the first run is still with
   `EKF2_OF_CTRL 0` so a wrong sign cannot reach the estimator. Start the
   supervisor and the tracker. `/health` should show `flow.q` > 0 and about 15 fps, and the
   video overlay shows the flow line. PX4 logs `sensor_optical_flow`.
4. **Sign check, with the ULog.** Arm-free, hand-held, props off: roll the drone right, then
   pitch it nose-up. In the log, `sensor_optical_flow.pixel_flow[0] / dt` must follow
   `vehicle_angular_velocity` x (roll rate) with the **same sign**, and `pixel_flow[1]` must follow
   y (pitch rate) with the same sign.
   - If an axis is inverted or swapped, the camera rotation or `rotation_deg` is wrong. Fix that,
     not PX4.
   - `SENS_FLOW_ROT` stays 0: the tracker already rotates the frame so that image top = nose.
5. **Fusion settings** (now in `px4-indoor.params`, written with params.sh dry-run → diff → `--write`).
   - `EKF2_EV_CTRL 4` (EV velocity only), `EKF2_EV_DELAY 130`, `EKF2_OF_CTRL 0`, `SENS_FLOW_ROT 0`
   - `[flow] cam_height`: camera lens height above the floor when landed. Measure it.
   - `[flow] gyro_lag_s` 0.067: the 105 ms flow-vs-gyro lag minus the 38 ms from frame stamp
     to send. Check it with a tilt test through the supervisor: the logged EV velocity must stay
     near zero while the drone is only tilted.
   - The `EKF2_OF_*` values below stay for a rangefinder later (then `EKF2_OF_CTRL 1` can
     replace the EV path).
   - `EKF2_OF_QMIN` (about 50) and `EKF2_OF_QMIN_GND` (0)
   - `EKF2_OF_DELAY`: camera to PX4 latency. 130 ms, from the 2026-12-09 tilt test: the flow
     lagged the gyro by 105 ms at the tracker output (cross-correlation), plus about 25 ms mean
     supervisor relay. Same test: signs correct, no axis swap (corr +0.99); quality stays high
     below about 0.6 rad/s and drops under 50 above about 1 rad/s (motion blur).
   - `EKF2_OF_POS_X/Y/Z`: camera offset from the FC, in metres (not set yet: 0).
   - `[preflight] manual_only` stays true for now: preflight runs before the supervisor relays
     any flow, so the position is still invalid at GO. Set it false (and allow indoor OFFBOARD)
     only after Position mode has been proven.
6. **First Position-mode hover.** Use a net or a tether. Take off in Altitude mode, switch to
   Position at 1 m, and be ready to switch back. In the log, check `estimator_aid_src_optical_flow`
   (innovations small, `fused` true) and the drift over 30 s.

## Limits of this version

- No gyro in the message. PX4 compensates rotation with its own IMU; the timing match depends on
  `EKF2_OF_DELAY`.
- PX4 stamps a sample when it arrives. The supervisor relays once per loop (20 Hz), so there is
  up to about 50 ms of jitter on top of the camera and processing delay.
- No rangefinder: scale comes from the baro height, so the EV speed scale carries the baro
  error (about ±0.3 m near the floor). Zero speed stays zero, which is what holding position
  needs, but corrections are over- or under-estimated. Fit a VL53L1X or a similar rangefinder
  (`EKF2_RNG_CTRL 1`) before relying on Position mode near people.
- Height starts from z recorded while landed and disarmed. If the supervisor starts with the
  vehicle already in the air, it sends no EV velocity.
- `Odometry` in flow.py (offline dead reckoning) has no gyro: tilting reads as sliding. It is a
  floor and pipeline check, never a flight input.
