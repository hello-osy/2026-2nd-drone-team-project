# 3–8단계: 실내 비행

Pixhawk 6C mini + 직접 조립한 기체 + Jetson Orin Nano로 실내에서 비행해요. 단계별 절차와 통과 기준은 **[docs/checklist.md](docs/checklist.md)**에 있어요.

비행 전에 남은 하드웨어 작업 4가지(RC 수신기, Jetson 전원 납땜, TELEM2 통신선, Jetson·카메라 장착)는 **[docs/hardware.md](docs/hardware.md)**를 따라 해요.

[← 프로젝트 README](../../README.md) · [이전: HITL](../HITL/README.md) · [다음: 실외 비행](../flight_outdoor/README.md)

## 실내 비행의 전제

- **실내에는 GPS가 없어요.** Position 모드, Hold, 미션, OFFBOARD는 모두 위치 추정이 필요하므로 **옵티컬 플로우 + 하방 거리센서**를 달아야 해요 (`configs/px4-indoor.params`의 EKF2 설정).
- 위치 추정이 무효하면 결과는 이렇게 돼요.
  - `preflight`가 NO-GO를 내요.
  - 감독자가 OFFBOARD에 동의하지 않아요.
  - 조종자는 Altitude/Stabilized 모드로만 날 수 있어요.
- 그물망, 프롭가드, 사람과 1.5 m 이상 거리를 확보하세요. 처음에는 낮은 고도(1–1.5 m)로만 날아요.

## 역할

| 역할 | 담당 | 하는 일 |
|---|---|---|
| 조종자 (L1) | 김서경 | RC로 시동·이륙·착륙, OFFBOARD 스위치, 이상 시 즉시 Position으로 전환 / 킬스위치 |
| 지상국 | 오상영 | Jetson 터미널(SSH), QGC 감시, 스크립트 실행 |
| 안전 관찰 | 이훈행 | 사람 접근 통제, 비행 기록, 고장 주입 판정 |

## 연결

```
RC 송신기 ─무선─ RC 수신기 → Pixhawk RC IN
QGC 노트북 ─텔레메트리 무선─ Pixhawk TELEM1
Pixhawk TELEM2 ─UART 921600─ Jetson   (configs/stage.toml [link], 포트 확인 필요)
Jetson Wi-Fi → 노트북: SSH, 영상 http://<Jetson IP>:8080   (안전 사슬과 무관)
```

Jetson은 별도 강압 레귤레이터로, Pixhawk는 전원 모듈로 전원을 분리해서 받아요.

## 스크립트 (Jetson에서 실행)

| 명령 | 언제 |
|---|---|
| `bash generated/flight_indoor/scripts/test.sh` | 설정이나 코드를 바꾼 뒤, 비행 당일 처음에 |
| `bash generated/flight_indoor/scripts/preflight.sh` | **매 배터리마다** 시동 전에. GO가 나와야 감독자가 시작돼요 (15분 유효) |
| `bash generated/flight_indoor/scripts/supervisor.sh` | preflight GO 직후. 비행 내내 실행 |
| `bash generated/flight_indoor/scripts/mission.sh` | 5단계: 웨이포인트 비행 |
| `bash generated/flight_indoor/scripts/tracker.sh` | 6–7단계: 공 추적 + 영상 송출 |
| `bash generated/flight_indoor/scripts/faults.sh` | 8단계: 제어 계층 테스트 (관찰자 연결 없음, 화면 안내를 따름) |

- 이 단계에는 가상 조종자(`pilot.sh`)가 없어요. 공통 실행기로 강제로 실행해도 거부돼요.
- `preflight.sh`와 `supervisor.sh`는 같은 시리얼 포트를 쓰니까 **순서대로** 실행해요.

## 설정

- `configs/stage.toml`: 감독자 제한값과 카메라 설정
  - 실내용으로 엄격하게 잡았어요: 0.3 m/s, 펜스 ±2.5 m, 고도 1–2 m
  - `rotation_deg`는 6단계 섀도 모드에서 반드시 검증해요.
- `configs/px4-indoor.params`: Pixhawk가 가져야 할 값. QGC에서 입력하고, preflight가 대조해요.
  - **`TODO` 항목은 직접 측정해서 채우기 전까지 항상 FAIL이에요**: 전원 모듈 보정, 셀 수, 비행시간 상한.
  - 이 덕분에 0단계 보정을 건너뛸 수 없어요.

## 로그

- `logs/flight_indoor/*.jsonl`: 블랙박스
- Pixhawk SD카드 ULog: `SDLOG_MODE=1`이면 부팅부터 기록돼요

비행이 끝날 때마다 둘 다 백업하고, 이상이 있었으면 Flight Review로 확인해요.
