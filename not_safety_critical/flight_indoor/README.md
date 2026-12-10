# 3–5단계: 실내 비행 (수동 비행 + 섀도 모드)

Pixhawk 6C mini + 직접 조립한 기체 + Jetson Orin Nano로 실내에서 비행해요. 단계별 절차와 통과 기준은 **[docs/checklist.md](docs/checklist.md)**에 있어요.

비행 전에 남은 하드웨어 작업 4가지(RC 수신기, Jetson 전원 납땜, TELEM2 통신선, Jetson·카메라 장착)는 **[docs/hardware.md](docs/hardware.md)**를 따라 해요.

아래 카메라 optical flow로 실내 위치를 잡는 단계(Position 모드)는 **[docs/flow.md](docs/flow.md)**에 있어요. 지금은 flow를 계산해 PX4로 보내고 로그만 남겨요(`EKF2_OF_CTRL 0`).

[← 프로젝트 README](../../README.md) · [이전: HITL](../HITL/README.md) · [다음: 실외 비행](../flight_outdoor/README.md)

## 실내 비행의 전제

- **실내 단계는 수동 비행 전용이에요.** 실내에는 GPS가 없고 광류 센서도 달지 않아서 수평 위치 추정이 없어요.
  - 조종자가 RC로 **Altitude 모드**(기압계 고도 유지)나 Stabilized 모드로 날아요. Position, Hold, 미션, OFFBOARD는 쓸 수 없어요.
  - Jetson은 **섀도 모드**예요. 추적기는 가려는 방향을 보여 주기만 하고, 감독자는 위치가 없으니 OFFBOARD에 동의할 수 없어요.
  - `preflight`는 실내에서 위치가 **무효여야** GO를 내요(`stage.toml`의 `manual_only = true`). 위치가 유효하게 나오면 하드웨어가 바뀐 것이니 설정부터 다시 봐요.
- 실내에서 확인하는 것: 비행이 되는지, RC 명령(킬스위치, 모드, RC 상실, 텔레메트리 비상 정지)을 듣는지, 추적기가 공 쪽으로 가려고 하는지(섀도).
- 공을 따라 실제로 움직이는 비행, 미션 비행, 고장 주입은 **실외 단계(GPS)**에서 해요.
- PX4 지오펜스가 동작하지 않아요. **그물망 안이나 줄(tether)에 묶어서**, 사람과 1.5 m 이상 떨어져, 고도 1 m 안팎으로만 날아요.

## 역할

| 역할 | 담당 | 하는 일 |
|---|---|---|
| 조종자 (L1) | 김서경 | RC로 시동·이륙·착륙, Altitude 모드로 비행, 이상 시 착륙 / 킬스위치 |
| 지상국 | 오상영 | Jetson 터미널(SSH), QGC 감시, 스크립트 실행 |
| 안전 관찰 | 이훈행 | 사람 접근 통제, 비행 기록, 섀도 모드 화살표 판정 |

## 연결

```
RC 송신기 ─무선─ RC 수신기 → Pixhawk RC IN
QGC 노트북 ─텔레메트리 무선─ Pixhawk TELEM1
Pixhawk TELEM2 ─UART 921600─ Jetson   (configs/stage.toml [link], 포트 확인 필요)
Jetson Wi-Fi → 노트북: SSH, 영상 QGC UDP 5600 (H.264/H.265)   (안전 사슬과 무관)
```

Jetson은 별도 강압 레귤레이터로, Pixhawk는 전원 모듈로 전원을 분리해서 받아요.

## 스크립트 (Jetson에서 실행)

| 명령 | 언제 |
|---|---|
| `bash generated/flight_indoor/scripts/test.sh` | 설정이나 코드를 바꾼 뒤, 비행 당일 처음에 |
| `bash generated/flight_indoor/scripts/params.sh --write --reboot` | 실내 파라미터 적용 (실외용에서 바꿀 때). 시동 꺼진 상태에서만 |
| `bash generated/flight_indoor/scripts/preflight.sh` | **매 배터리마다** 시동 전에. GO가 나와야 감독자가 시작돼요 (15분 유효) |
| `bash generated/flight_indoor/scripts/supervisor.sh` | preflight GO 직후. 섀도 모드에서도 비행 내내 실행 |
| `bash generated/flight_indoor/scripts/tracker.sh` | 5단계: 섀도 모드 추적 + 영상 송출 |

- `mission.sh`와 `faults.sh`는 감독자 ACTIVE가 전제라서 실내에서는 쓰지 않아요. 실외 단계에서 써요.

- 이 단계에는 가상 조종자(`pilot.sh`)가 없어요. 공통 실행기로 강제로 실행해도 거부돼요.
- `preflight.sh`와 `supervisor.sh`는 같은 시리얼 포트를 쓰니까 **순서대로** 실행해요.

## 설정

- `configs/stage.toml`: 감독자 제한값과 카메라 설정
  - 실내용으로 엄격하게 잡았어요: 0.3 m/s, 펜스 ±2.5 m, 고도 1–2 m
  - `rotation_deg`는 5단계 섀도 모드에서 반드시 검증해요.
  - `[preflight] manual_only = true`: 위치가 무효일 때만 GO. 광류 + 거리센서 모듈을 달면 `false`로 바꾸고 params의 EKF2 줄도 함께 바꿔요.
- `configs/px4-indoor.params`: Pixhawk가 가져야 할 값. `params.sh --write --reboot`로 적용하고, preflight가 대조해요.
  - 고도는 기압계(`EKF2_HGT_REF 0`), GPS 없이 시동 가능(`COM_ARM_WO_GPS 1`), 지오펜스 동작 없음(`GF_ACTION 0`).
  - `COM_FLT_TIME_MAX 300`은 임시값이에요. 3단계 첫 호버에서 측정해서 고쳐요.

## 로그

- `logs/flight_indoor/*.jsonl`: 블랙박스
- Pixhawk SD카드 ULog: `SDLOG_MODE=1`이면 부팅부터 기록돼요

비행이 끝날 때마다 둘 다 백업하고, 이상이 있었으면 Flight Review로 확인해요.
