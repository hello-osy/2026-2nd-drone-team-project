# common: 감독자, 추적기, 공용 스크립트

모든 단계(SITL, HITL, 실내, 실외)가 이 코드를 그대로 써요. 단계별로 바뀌는 것은 각 단계의 `configs/stage.toml`과 `configs/px4-*.params`뿐이에요.

[← 프로젝트 README](../../README.md)

## 구조

```
 [RC 송신기] ─────────────────────────────────────▶ Pixhawk RC IN                    L1
 tracker / mission ──UDP 요청(NED)──▶ supervisor ──MAVLink(TELEM2)──▶ PX4             L4 → L3 → L2
   (L4: 요청만)     127.0.0.1:14660   │  읽기 → SafetyCore.Step (Dafny) → 보내기 / 안 보내기
        ▲                             │
        └────────UDP 상태(JSON)───────┘ 127.0.0.1:14661 (요청자), 14662 (관찰자)
```

`generated/common/` 안의 파일은 세 원본 폴더에서 옵니다.

| 모듈 | 원본 폴더 | 역할 |
|---|---|---|
| `pd_core/SafetyCore.py`, `SafetyConfig.py`, `SafetyTrace.py`, `MathUtil.py` | `safety_critical_dafny_supported` | **Dafny가 생성.** 감독자 판단(`Step`), 설정 검증, 펜스·속도·고도 제한 |
| `pd_safety/core.py` | `safety_critical_dafny_NOT_supported` | Dafny 코어 연결부: m ↔ mm, s ↔ ms 단위 변환만 해요. 판단은 하지 않아요 |
| `pd_safety/supervisor.py` | 〃 | 감독자 루프: 읽기 → `Step` → 받은 명령만 보내기. 자체 판단 없음 |
| `pd_safety/link.py` | 〃 | pymavlink 기반 PX4 연결 (텔레메트리와 수신 시각, setpoint 송신) |
| `pd_safety/preflight.py` | 〃 | 비행 전 GO/NO-GO (파라미터 대조; 펜스 포함 관계와 텔레메트리 유효성은 코어가 판단) |
| `pd_safety/config.py`, `messages.py`, `client.py`, `blackbox.py`, `px4.py` | 〃 | 설정 읽기, 메시지 형식, UDP, 블랙박스, PX4 모드 번호 |
| `scripts/run.sh`, `env.sh`, `verify_generated.sh`, `manifest.py` | 〃 | 실행기와 실행 전 검사 (해시가 안 맞으면 실행 거부) |
| `pd_safety/mission.py` | `not_safety_critical` | 홈 기준 로컬 웨이포인트 비행 (요청자) |
| `pd_safety/fault_inject.py` | 〃 | 제어 계층 테스트: 고장 주입 + 판정 (SITL/HITL/실기체) |
| `pd_safety/sim_pilot.py` | 〃 | SITL/HITL 전용 가상 조종자 (실기체 설정에서는 실행 거부) |
| `pd_safety/udp_relay.py`, `runaway.py` | 〃 | Jetson-in-the-loop 중계, 폭주(양성 피드백) 감지 |
| `pd_tracker/*` | 〃 | 추적기: 카메라 → YOLO → 속도 요청, MJPEG 실시간 송출 |

## 감독자 상태 (SafetyCore.Step)

| 상태 | 조건 | 송신 |
|---|---|---|
| `DISARMED` | 시동 꺼짐. 래치는 여기서만 해제돼요 | 없음 |
| `STANDBY` | 시동 켜짐. 공중에 있고 정상이면 정지 setpoint를 보내서 **조종자가** OFFBOARD를 켤 수 있게 해요. 비정상이면 침묵해서 PX4가 OFFBOARD 전환을 거부해요. 추적기 요청은 "섀도"로 기록만 해요 | 정지 또는 없음 |
| `ACTIVE` | PX4가 OFFBOARD 모드. 요청을 검증·제한해서 전달해요 | 제한된 속도 |
| `BRAKING` | ACTIVE 중 이상: 요청 끊김, 펜스·고도 이탈, 배터리 부족, 텔레메트리 무효 | `brake_time` 동안 속도 0 |
| `LATCHED` | 제동 종료 후, 모드 변경(조종자·PX4가 조종권을 가져감), heartbeat 상실, 동의 없는 OFFBOARD | **없음** → PX4 `COM_OF_LOSS_T` 후 offboard 상실 동작 |

요청이 ACTIVE에서 실제로 전달되기까지 거치는 단계예요 (`ComputeCmd`).

1. 속도 상한
2. 가속 제한
3. 펜스 근처에서 바깥 방향 속도를 제동거리 기준으로 제한
4. 속도 상한 다시 적용
5. 고도는 `[alt_min, alt_max]` 안의 목표로만 P제어

요청은 **NED 좌표계만** 받아요. 기체 기준(body) → NED 변환은 추적기(L4)가 해요. 변환이 틀려도 방향만 틀릴 뿐 제한값은 넘지 못해요. 방향이 틀린 경우는 폭주 감지가 잡아요.

### MAVSDK 대신 pymavlink를 쓰는 이유

MAVSDK의 offboard 기능은 마지막 setpoint를 **자체 서버 프로세스에서 계속 다시 보내요.** 그래서 Python이 죽어도 PX4는 offboard가 끊긴 걸 모르고 마지막 속도로 계속 날 수 있어요.

여기서는 setpoint를 루프에서 매번 직접 한 번씩 보내요. 루프가 멈추면 setpoint도 멈춰요. 이 동작은 `tests/fault_injection`의 `test_supervisor_killed`로 확인해요.

## 블랙박스

`logs/<단계>/` 아래에 프로세스마다 파일이 하나씩 생겨요 (`generated/` 밖, `PD_LOGS_DIR`로 바꿀 수 있음).

| 파일 | 기록 내용 |
|---|---|
| `YYYYmmdd-HHMMSS-supervisor.jsonl` | 상태 전이(`phase`), 거절된 요청(`reject`), PX4 메시지(`px4_text`), 매 주기 스냅샷(`tick`) |
| `…-tracker.jsonl`, `…-mission.jsonl`, `…-fault_inject.jsonl` | 각 프로세스의 상태와 판정 |

## Jetson 설치

1. JetPack에 맞는 NVIDIA PyTorch wheel을 먼저 설치해요.
2. 저장소를 받고 `./build.sh`를 실행하거나, CI가 만든 `generated/`를 그대로 써요. Jetson에는 Dafny가 없어도 돼요.
3. 다음을 실행해요.

```bash
bash generated/common/scripts/setup_jetson.sh
```

```bash
tests/run.sh unit
```

참고: Dafny가 만든 Python 런타임이 Jetson 기본 Python 3.10에서 도는지는 아직 확인하지 않았어요. 위 unit 테스트가 통과하면 확인된 거예요.
