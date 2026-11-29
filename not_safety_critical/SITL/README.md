# 1단계: SITL

PC 한 대에서 PX4 SITL + Gazebo 축구장(`concept_design` 자산 재사용)을 띄우고, **실기체와 똑같은 안전 계층**(감독자 → PX4)으로 추적·미션·고장 주입을 시험해요.

[← 프로젝트 README](../../README.md) · [common 구조](../common/README.md)

## 설치

```bash
bash not_safety_critical/concept_design/setup.sh
```

```bash
./build.sh
```

```bash
bash generated/SITL/scripts/setup.sh
```

```bash
bash generated/SITL/scripts/test.sh
```

`setup.sh`는 `concept_design`의 PX4 빌드와 venv를 확인하고 pymavlink를 추가로 설치해요.

## 실행 순서

터미널마다 저장소 최상위 폴더에서 실행해요. **QGroundControl은 꺼두세요.** 가상 조종자가 UDP 14550 포트를 써요.

| 터미널 | 명령 | 역할 |
|---|---|---|
| 1 | `bash generated/SITL/scripts/sim.sh` | Gazebo + PX4 SITL. `configs/px4-sitl.params`가 자동 적용돼요. `PD_HEADLESS=1`이면 GUI 없이 실행 |
| 2 | `bash generated/SITL/scripts/bridge.sh` | Gazebo 카메라 → ROS 2 |
| 3 | `bash generated/SITL/scripts/preflight.sh` → GO 확인 후 `bash generated/SITL/scripts/supervisor.sh` | 비행 전 점검 → 감독자(L3). 둘이 같은 포트를 쓰니까 **preflight를 먼저** 실행해요 |
| 4 | `bash generated/SITL/scripts/tracker.sh` 또는 `bash generated/SITL/scripts/mission.sh` | 추적기 또는 미션 (L4) |
| 5 | `bash generated/SITL/scripts/pilot.sh takeoff` → `bash generated/SITL/scripts/pilot.sh offboard` | 가상 조종자: 이륙 → OFFBOARD 전환 |
| 6 | `bash generated/SITL/scripts/ball.sh` | 공 움직이기 시작 (`ball.sh stop`이면 정지/초기화) |

영상: http://127.0.0.1:8080. 화살표 색은 감독자 상태를 뜻해요.

- 회색: 섀도 (기록만, 실제로 날지 않음)
- 초록: ACTIVE (실제 비행 중)

### 가상 조종자 명령

```bash
bash generated/SITL/scripts/pilot.sh status
```

이 외에 `takeoff | offboard | posctl | hold | land | rtl | disarm`을 쓸 수 있어요. 이 도구는 실기체 설정(`flight_*`)에서는 실행 자체를 거부해요.

## 확인할 것 (통과 기준)

1. **섀도 모드**: OFFBOARD 전에 추적기를 켜면 감독자는 `STANDBY`에 머물러요. 화면의 회색 화살표가 공 쪽을 가리켜야 해요.
2. **추적**: `pilot.sh offboard` → 감독자가 `ACTIVE`로 바뀌고 60초 동안 공을 화면 안에 유지해요.
3. **미션**: `mission.sh`로 사각형 웨이포인트를 끝까지 돌고 마지막 지점에서 정지 비행해요.
4. **조종권 회수**: 비행 중 `pilot.sh posctl` → 감독자가 즉시 `LATCHED`로 바뀌고 이후 아무것도 보내지 않아요.
5. **제어 계층 테스트** (아래): 모든 시나리오 PASS.
6. **PX4 자체 고장**: PX4 셸(터미널 1)에서 `failure gps off`를 실행해요. PX4 failsafe가 동작하고 감독자가 래치되는지 확인해요.

## 제어 계층 테스트 (고장 주입)

감독자가 `ACTIVE`이고 추적기나 미션이 돌고 있는 상태에서 실행해요.

```bash
bash generated/SITL/scripts/faults.sh --observer udpin:0.0.0.0:14550
```

```bash
bash generated/SITL/scripts/faults.sh --observer udpin:0.0.0.0:14550 supervisor_kill
```

| 시나리오 | 주입하는 고장 | 기대 결과 |
|---|---|---|
| `bogus_request` | 50 m/s 요청 | 실제 명령 ≤ `max_xy_speed` |
| `fence_push` | 추적기를 멈추고 펜스 쪽으로 밀기 | 하드 펜스 안에서 정지 |
| `pilot_override` | POSCTL로 모드 전환 | 즉시 LATCHED + 침묵 |
| `tracker_freeze` / `tracker_kill` | 추적기 SIGSTOP / SIGKILL | BRAKING → LATCHED, PX4가 OFFBOARD를 벗어남 |
| `supervisor_kill` | 감독자 SIGKILL | PX4가 `COM_OF_LOSS_T`(1초) 후 Hold로 전환 |
| `supervisor_freeze` | 감독자 SIGSTOP 후 SIGCONT | PX4 Hold, 재개 후에도 움직이는 명령 없음 |
| `gps_loss` | 시뮬레이터 GPS no fix (`SIM_GPS_USED=0`) | GNSS 게이트 또는 PX4 위치 상실 failsafe가 먼저 반응, 감독자 LATCHED·침묵. 끝나면 복구 |
| `rc_loss` | MAVLink로 흉내 낸 RC를 끊음 | PX4 RC 상실 failsafe(Return), 감독자 LATCHED. 끝나면 시뮬레이터 재시작 |
| `kill_switch` | 공중에서 강제 disarm | 감독자 DISARMED, 침묵. 끝나면 시뮬레이터 재시작 |

- `--observer`는 PX4를 독립적으로 관찰하는 연결이에요. 감독자를 죽이는 시나리오도 이걸로 판정해요.
- SITL은 `allow_reengage = true`라서 각 시나리오가 끝나면 자동으로 다시 OFFBOARD에 들어가요.
- `tracker_kill` 후에는 추적기를 다시 켜세요.
- `supervisor_kill`, `supervisor_freeze`, `gps_loss`, `rc_loss`, `kill_switch`는 전체 실행(`all`)에 포함되지 않아요. 이름을 적어서 따로 실행해요. `supervisor_kill` 뒤에는 감독자를, `rc_loss`·`kill_switch` 뒤에는 시뮬레이터를 다시 켜야 해요.

## 설정

- `configs/stage.toml`: 감독자 제한값, 카메라, 미션 웨이포인트
- `configs/px4-sitl.params`: PX4 파라미터. `sim.sh`가 적용하고 `preflight.sh`가 대조해요. 파일 하나로 둘 다 처리해요.

## 문제 해결

| 증상 | 확인할 것 |
|---|---|
| `preflight`: heartbeat 없음 | `sim.sh`가 PX4 셸 프롬프트까지 떴는지 |
| `OFFBOARD rejected` | 감독자가 `STANDBY`이고 "ready" 상태인지. 공중에 있고 정상일 때만 정지 setpoint를 보내요 |
| `not ready: position estimate invalid` | EKF가 수렴할 때까지 대기 |
| 공이 안 움직임 | `ball.sh` 실행 여부, `bridge.sh` 실행 여부 |
| 로그 | `logs/SITL/*-supervisor.jsonl`, `logs/SITL/sim-server.log` |
