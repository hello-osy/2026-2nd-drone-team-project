# AI 기반 자율 풋살 중계 드론 (3조)

> 공만 보면 따라가는 드론. 축구 경기를 촬영하며 공을 추적하고, 실시간으로 중계하는 PD 드론.

2026-2학기 드론의이해와응용 · 3조

김서경 / 이훈행 / 오상영

## 프로젝트 목표

1. **공 추적**: 하방 카메라 + YOLO로 공을 찾고, 공이 화면 중앙 30% 유지 구간을 벗어나면 그쪽으로 천천히(최대 0.7 m/s) 이동
2. **실시간 중계**: 전방 카메라 영상을 웹으로 송출
3. **안전**: 제어 명령의 우선순위를 단순하게 관리하고, 이중·삼중 안전장치로 **"통제 불능, 원인 불명"인 상황을 만들지 않는 것**이 이번 프로젝트의 핵심 목표

하드웨어: Pixhawk 6C mini (PX4 v1.16) + 직접 조립한 쿼드콥터 + Jetson Orin Nano devkit

## 안전 설계: 5단계 제어 우선순위

```
L0  물리      RC 킬스위치 · 프롭가드 · 안전거리       ← 소프트웨어와 무관
L1  조종자    RC 모드 스위치 · 스틱 오버라이드         ← 항상 최우선
L2  PX4       지오펜스 · 배터리 · RC/offboard 상실 · 속도 상한   (Pixhawk)
L3  감독자    명령 검증·제한, 이상 시 제동 후 "침묵"   (Jetson, common/pd_safety)
L4  추적기    YOLO → 속도 "요청"만, MAVLink 접근 불가  (Jetson, common/pd_tracker)
```

**원칙: 위 계층은 요청만 할 수 있고, 아래 계층은 위 계층 없이도 안전해야 한다.**

- 어느 계층이 고장 나도 할 일은 "명령을 멈추는 것" 하나예요. 그러면 바로 아래 계층이 받아서 처리해요.
- 실기체에서 코드는 **시동·이륙·착륙·모드 변경을 하지 않아요.** 조종자가 Position 모드로 이륙한 뒤 RC 스위치로 OFFBOARD를 켰을 때만 개입해요.
- 조종자가 스위치를 내리거나 스틱을 움직이면 감독자는 래치를 걸어요. **그 비행에서는 다시 명령을 보내지 않아요.**
- 비행 범위는 겹겹이 둬요: 감독자 펜스 < PX4 지오펜스 < 실제 공간. 비행 전 점검(`preflight`)이 이 포함 관계를 자동으로 확인해요.
- 모든 상태 전이와 거절된 명령은 이유와 함께 블랙박스(JSONL)에 남고, PX4 ULog와 시간을 맞춰 볼 수 있어요.

자세한 구조: [common/README.md](common/README.md)

## 단계별 계획

각 단계의 **통과 기준을 만족해야 다음 단계로** 넘어가요. 기준을 통과하지 못하면 이전 단계로 돌아가요.

| # | 단계 | 장소 | 핵심 확인 | 문서 |
|---|---|---|---|---|
| 0 | 개념 설계 | PC | 시뮬레이터에서 공 추적 가능성 확인 (완료) | [concept_design](concept_design/README.md) |
| 1 | **SITL** | PC | 감독자·추적기·미션·고장 주입 전체를 시뮬레이터에서 | [SITL](SITL/README.md) |
| 2 | **HITL** | PC + Pixhawk + Jetson | 실제 FC 파라미터·실제 Jetson 링크로 같은 시험 | [HITL](HITL/README.md) |
| 3 | 실내 호버링 | 실내 | 0단계 기체 점검 + Position 모드 1분 안정 호버 | [flight_indoor](flight_indoor/README.md) |
| 4 | 실내 RC 조종 | 실내 | 수동 비행 숙련, 킬스위치·모드 스위치 | 〃 |
| 5 | 실내 mission flight & RC 통제권 확인 | 실내 | 웨이포인트 비행 중 RC로 언제든 조종권 회수 | 〃 |
| 6 | 실내 축구공 추적 비행 | 실내 | 섀도 모드로 방향 검증 → 저속 추적 | 〃 |
| 7 | 실내 추적 + 실시간 영상 송출 | 실내 | 송출 부하·Wi-Fi 끊김이 비행에 영향 없음 | 〃 |
| 8 | 실내 제어 계층 테스트 | 실내 | 고장 주입: 각 고장을 정해진 계층이 잡는지 | 〃 |
| 9 | 실외 호버링 | 실외 | GPS·바람 속 안정 호버, 비행시간 측정 | [flight_outdoor](flight_outdoor/README.md) |
| 10 | 실외 RC 조종 | 실외 | 수동 비행, RTL 동작 확인 | 〃 |
| 11 | 실외 mission flight & RC 통제권 확인 | 실외 | 웨이포인트 + RC 회수 + 지오펜스 | 〃 |
| 12 | 실외 축구공 추적 비행 | 실외 | 실제 공·잔디에서 추적 | 〃 |
| 13 | 실외 추적 + 실시간 영상 송출 | 실외 | 중계 품질, 통신 끊김 대응 | 〃 |
| 14 | 실외 제어 계층 테스트 | 실외 | 고장 주입 최종 확인 | 〃 |

## 폴더 구성

| 폴더 | 내용 |
|---|---|
| [common/](common/README.md) | 모든 단계가 공유하는 코드: 감독자(L3), 추적기(L4), 비행 전 점검, 미션, 고장 주입, 테스트 |
| [concept_design/](concept_design/README.md) | 개념 설계 (Gazebo 축구장·공·드론 모델, PX4/Gazebo 설치). SITL이 이 자산을 재사용 |
| [SITL/](SITL/README.md) | 1단계: PX4 SITL + Gazebo |
| [HITL/](HITL/README.md) | 2단계: Jetson-in-the-loop, Pixhawk HITL |
| [flight_indoor/](flight_indoor/README.md) | 3–8단계: 실내 비행 설정·체크리스트 |
| [flight_outdoor/](flight_outdoor/README.md) | 9–14단계: 실외 비행 설정·체크리스트 |

각 단계 폴더의 구조는 같아요.

- `configs/stage.toml`: 그 단계의 제한값(속도·펜스·고도), 연결 포트, 카메라, 미션
- `configs/px4-*.params`: 그 단계에서 Pixhawk가 가져야 할 파라미터 (preflight가 대조)
- `scripts/*.sh`: 실행 스크립트
- `logs/`: 블랙박스 로그 (git 제외)

**안전 코드는 `common/` 한 곳에만 있어요.** SITL에서 검증한 바로 그 코드가 실외에서도 돌고, 단계마다 바뀌는 것은 설정 파일뿐이에요.

## 빠른 시작 (SITL)

```bash
bash concept_design/setup.sh
```

```bash
bash SITL/scripts/setup.sh
```

```bash
bash SITL/scripts/test.sh
```

이후 실행 순서는 [SITL/README.md](SITL/README.md)를 보세요.
