# 6–11단계: 실외 비행

실내 단계(수동 비행 + 섀도 모드)를 통과한 같은 기체와 같은 코드로 실외(GPS)에서 비행해요. **OFFBOARD(감독자가 기체를 움직이는 비행)는 실외 8단계에서 처음 해요.** 단계별 절차와 통과 기준은 **[docs/checklist.md](docs/checklist.md)**에 있어요.

[← 프로젝트 README](../../README.md) · [이전: 실내 비행](../flight_indoor/README.md)

## 비행 전 준비

- **비행 승인**: 드론원스톱 민원서비스에서 비행 승인과 (필요하면) 촬영 승인을 받아요. 서울은 승인이 필요한 구역이 많아요.
- **보험**, 기체 신고 대상인지 확인
- **장소 규칙**
  - 경기장 밖 사이드라인에 안전 구역을 정하고 **반드시 그 자리에서 시동**을 걸어요. 그 위치가 Home(RTL 복귀 지점)이 돼요.
  - 관중과 선수 위로 비행하지 않아요.
- 풍속을 확인하고, 강풍이면 비행하지 않아요.
- 하드웨어를 바꿨으면 실내 단계로 돌아가요. 예: GPS/나침반 위치 변경, 카메라 장착 변경.
- 실내용 파라미터가 들어가 있으면 실외용으로 바꿔요: `bash generated/flight_outdoor/scripts/params.sh --write --reboot`

## 실내와 달라지는 점

| 항목 | 실내 | 실외 |
|---|---|---|
| 위치 추정 | 없음 (기압계 고도만, 수동 비행 전용) | GPS (`COM_ARM_WO_GPS=0`: GPS 없으면 시동 불가) |
| OFFBOARD | 불가 (섀도 모드) | 가능 (8단계부터) |
| RC 상실 | Land | **Return** (사이드라인 Home으로) |
| 지오펜스 이탈 | 동작 안 함 (위치 없음, 그물망/줄로 대신) | **Return**, 반경 25 m / 높이 12 m |
| 배터리 Critical | Land | **Return**, Emergency에서 Land |
| 복귀 고도 | – | `RTL_RETURN_ALT=8` (기본값처럼 수십 m로 올라가지 않음) |
| 감독자 | 0.3 m/s, ±2.5 m, 1–2 m | 0.7 m/s, N±6 / E±8 m, 3–6 m |

## 스크립트 (Jetson에서 실행)

| 명령 | 언제 |
|---|---|
| `bash generated/flight_outdoor/scripts/test.sh` | 비행 당일 처음에 |
| `bash generated/flight_outdoor/scripts/preflight.sh` | **매 배터리마다** 시동 전에. GPS 위성 10개 이상, RC, 파라미터, 펜스 포함 관계를 확인 |
| `bash generated/flight_outdoor/scripts/supervisor.sh` | preflight GO 직후 |
| `bash generated/flight_outdoor/scripts/mission.sh` | 8단계 |
| `bash generated/flight_outdoor/scripts/tracker.sh` | 9–10단계 |
| `bash generated/flight_outdoor/scripts/faults.sh` | 11단계 |

## 설정

- `configs/stage.toml`: 처음에는 좁은 펜스로 시작해요. 체크리스트를 통과한 뒤에만 넓혀요.
  - 넓히면 `preflight`가 PX4 지오펜스와의 포함 관계를 다시 확인해요.
  - `rotation_deg`는 실내에서 검증한 값을 그대로 써요.
- `configs/px4-outdoor.params`: 전원 보정(`BAT1_V_DIV 18.50`)은 끝났고, 비행시간 상한(`COM_FLT_TIME_MAX 300`)은 임시값이에요. 실내 호버에서 측정한 값으로 고치고, 바람 때문에 짧아질 수 있으니 6단계에서 다시 측정해요.
