# common: 공유 안전 계층과 추적기

모든 단계(SITL, HITL, 실내, 실외)가 이 코드를 그대로 써요. 단계별로 바뀌는 것은 각 폴더의 `configs/stage.toml`과 `configs/px4-*.params`뿐이에요.

[← 프로젝트 README](../README.md)

## 구조

```
 [RC 송신기] ─────────────────────────────▶ Pixhawk RC IN            L1 (Jetson 무관)
                                              │
 tracker / mission ──UDP 요청──▶ supervisor ──MAVLink(TELEM2)──▶ PX4  L4 → L3 → L2
   (L4: 요청만)     127.0.0.1:14660  (L3: 유일한 송신자)
        ▲                               │
        └──────UDP 상태(JSON)────────────┘ 127.0.0.1:14661 (요청자), 14662 (관찰자)
```

| 모듈 | 역할 |
|---|---|
| `pd_safety/supervisor_core.py` | 감독자 판단 로직. 순수 함수라 입출력이 없고 단위 테스트로 검증해요 |
| `pd_safety/supervisor.py` | 감독자 프로세스: 20 Hz 루프, 요청 수신, PX4로 setpoint 송신, 상태 방송, 블랙박스 기록 |
| `pd_safety/link.py` | pymavlink 기반 PX4 연결 (텔레메트리 해석, velocity setpoint 송신) |
| `pd_safety/preflight.py` | 비행 전 GO/NO-GO 판정 (파라미터 대조, 펜스 포함 관계, 기체 상태) |
| `pd_safety/mission.py` | 홈 기준 로컬 웨이포인트 비행 (요청자) |
| `pd_safety/fault_inject.py` | 제어 계층 테스트: 고장 주입 + 판정 |
| `pd_safety/sim_pilot.py` | SITL/HITL 전용 가상 조종자 (실기체 설정에서는 실행 거부) |
| `pd_safety/udp_relay.py` | Jetson-in-the-loop용 MAVLink 중계 (PC에서 실행) |
| `pd_safety/runaway.py` | 폭주(양성 피드백) 감지 |
| `pd_tracker/app.py` | 추적기: 카메라 → YOLO → 속도 요청, MJPEG 실시간 송출 |
| `pd_tracker/camera.py` | 카메라 입력: ROS 토픽, V4L2(USB), MJPEG URL, GStreamer(CSI) |
| `pd_tracker/camserver.py` | Gazebo 카메라를 MJPEG로 내보내기 (Jetson-in-the-loop용) |

## 감독자 상태

| 상태 | 조건 | 송신 |
|---|---|---|
| `DISARMED` | 시동 꺼짐. 래치는 여기서만 해제돼요 | 없음 |
| `STANDBY` | 시동 켜짐. 공중에 있고 정상이면 정지 setpoint를 보내서 **조종자가** OFFBOARD를 켤 수 있게 해요. 비정상이면 침묵해서 PX4가 OFFBOARD 전환을 거부해요. 추적기 요청은 "섀도"로 기록만 해요 | 정지 또는 없음 |
| `ACTIVE` | PX4가 OFFBOARD 모드. 요청을 검증·제한해서 전달해요 | 제한된 속도 |
| `BRAKING` | ACTIVE 중 이상 발생: 요청이 끊김, 펜스 이탈, 고도 이탈, 배터리 부족, 위치 추정 무효 | `brake_time` 동안 속도 0 |
| `LATCHED` | 제동 종료 후, 또는 모드 변경(조종자/PX4가 조종권을 가져감) | **없음** → PX4가 `COM_OF_LOSS_T` 후 offboard 상실 동작 |

요청이 ACTIVE에서 실제로 전달되기까지 4가지 제한을 순서대로 거쳐요.

1. 속도 상한 (`max_xy_speed`)
2. 가속 제한 (`max_xy_accel`)
3. 펜스 근처에서 바깥 방향 속도 제한: 제동거리가 소프트 펜스 안에서 끝나도록 줄여요
4. 고도는 요청해도 `[alt_min, alt_max]` 밖으로 못 나가요

### MAVSDK 대신 pymavlink를 쓰는 이유

MAVSDK의 offboard 기능은 마지막 setpoint를 **자체 서버 프로세스에서 계속 다시 보내요.** 그래서 Python 프로세스가 멈췄는데 서버 프로세스가 살아 있으면, PX4는 offboard가 끊긴 걸 모른 채 마지막 속도로 계속 날아요. `concept_design`의 `app.py`는 `start_new_session=True`로 서버를 띄우기 때문에 이 위험이 있어요.

여기서는 setpoint를 루프에서 매번 직접 한 번씩 보내요. **루프가 멈추면 setpoint도 멈춰요.**

## 블랙박스

`<단계>/logs/` 아래에 프로세스마다 파일이 하나씩 생겨요.

| 파일 | 기록 내용 |
|---|---|
| `YYYYmmdd-HHMMSS-supervisor.jsonl` | 상태 전이(`phase`), 거절된 요청(`reject`), PX4 메시지(`px4_text`), 매 주기 스냅샷(`tick`: ACTIVE일 때 20 Hz, 그 외 1 Hz) |
| `…-tracker.jsonl`, `…-mission.jsonl`, `…-fault_inject.jsonl` | 각 프로세스의 상태와 판정 |

사고 분석은 이 파일과 PX4 ULog(Flight Review 또는 PlotJuggler)를 시간순으로 맞춰서 봐요.

```bash
grep '"phase"' SITL/logs/*-supervisor.jsonl
```

## 테스트

```bash
bash common/scripts/test.sh
```

검사 항목:

- 감독자 로직 15개 시나리오
- 가짜 PX4를 상대로 한 종단 시험: 요청이 끊기면 제동 후 실제로 침묵하는지 확인
- 저장소의 모든 `stage*.toml` 유효성과 params 파일 문법 검사
- 실기체 단계 설정이 엄격한지 검사 (sim_pilot 금지, preflight 필수, RC 필수, 재진입 금지)

설정이나 코드를 바꾸면 비행 전에 항상 실행하세요.

## Jetson 설치

1. JetPack에 맞는 **NVIDIA PyTorch wheel**을 먼저 설치해요.
2. 다음을 실행해요.

```bash
bash common/scripts/setup_jetson.sh
```

- 저장소 최상위에 `.venv`(시스템 패키지 공유)가 생기고 pymavlink와 ultralytics가 설치돼요.
- 시리얼 권한(`dialout` 그룹)과 UART 장치 목록도 확인해요.
- 스크립트는 다음 순서로 인터프리터를 고르고, `PD_PYTHON=/path/to/python`으로 강제할 수 있어요.
  1. `.venv` (Jetson)
  2. `concept_design/.venv` (시뮬 PC)
  3. `python3`

## 주의

- PX4 파라미터 이름과 옵션 번호는 **v1.16 파라미터 레퍼런스로 확인**하세요. 이름이 틀리면 preflight가 `no answer from PX4`로 FAIL을 내요.
- 실기체용 YOLO 가중치는 아직 시뮬레이션으로 학습한 것뿐이에요. 실제 공·잔디 영상으로 다시 학습해야 해요.
