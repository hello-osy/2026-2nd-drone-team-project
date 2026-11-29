# SITL 시험 절차

PX4 SITL + Gazebo에서 실제 PX4를 상대로 안전 계층 전체를 확인해요. 자동 시험(`tests/run.sh`)은 가짜 PX4를 쓰지만, 여기서는 **진짜 PX4의 failsafe 동작**까지 봐요.

실행 순서는 [generated/SITL/README.md](../../generated/SITL/README.md)를 따르고, 감독자가 `ACTIVE`가 된 뒤 다음을 실행해요.

```bash
bash tests/SITL/run_faults.sh
```

| 시나리오 | 잡아야 하는 계층 | 기대 결과 |
|---|---|---|
| `bogus_request` | L3 (Dafny: Velocity Limit) | 명령 ≤ `max_xy_speed` |
| `fence_push` | L3 (Dafny: Geofence) | 하드 펜스 안에서 정지 |
| `pilot_override` | L3 (Dafny: Emergency Latch) | 즉시 LATCHED, 이후 송신 0 |
| `tracker_freeze` / `tracker_kill` | L3 (Dafny: Command Freshness) → L2 | BRAKING → LATCHED → PX4 Hold |
| `supervisor_kill` (따로 실행) | L2 PX4 `COM_OF_LOSS_T` | 1 s 후 Hold |
| `supervisor_freeze` (따로 실행) | L2 `COM_OF_LOSS_T`, 재개 후 L3 | 멈춘 동안 PX4 Hold, 다시 살아나도 움직이는 명령 없음 |
| `gps_loss` (따로 실행, 시뮬레이션 전용) | L3 GNSS 게이트 (Dafny `GnssGate`) → L2 | 시뮬레이터 GPS를 no fix로(`SIM_GPS_USED=0`, gz SITL은 PX4 failure injection이 GPS를 지원하지 않음) → 감독자 BRAKING/LATCHED, PX4도 OFFBOARD를 벗어남, 끝나면 복구 |
| `rc_loss` (마지막에, 시뮬레이터 재시작, 시뮬레이션 전용) | L1/L2 PX4 `COM_RC_LOSS_T`, `NAV_RCL_ACT` | MAVLink MANUAL_CONTROL로 RC를 흉내 낸 뒤 끊음 → PX4 Return, 감독자 LATCHED·침묵 |
| `kill_switch` (마지막에, 시뮬레이터 재시작, 시뮬레이션 전용) | L0/L1 강제 disarm | 감독자 즉시 DISARMED, 아무것도 안 보냄 |
| PX4 셸 `failure gps off` | L2 PX4 failsafe | PX4 failsafe, 감독자 LATCHED |

**통과 기준**
- 모든 시나리오 PASS
- 블랙박스(`logs/SITL/*.jsonl`)와 ULog에 각 이벤트가 시간순으로 남아 있음
