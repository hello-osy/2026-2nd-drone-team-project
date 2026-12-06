# AI 기반 자율 풋살 중계 드론 (3조)

> 공만 보면 따라가는 드론. 축구 경기를 촬영하며 공을 추적하고, 실시간으로 중계하는 PD 드론.

2026-2학기 드론의이해와응용 · 3조

김서경 / 이훈행 / 오상영

## 프로젝트 목표

1. **공 추적**: 하방 카메라 + YOLO로 공을 찾고, 공이 화면 중앙 30% 유지 구간을 벗어나면 그쪽으로 천천히(최대 0.7 m/s) 이동
2. **실시간 중계**: 같은 하방 카메라 영상을 웹으로 송출 (카메라 1대를 추적기가 열고, 영상은 추적기 웹 서버에서 나눠 줘요)
3. **안전**: 제어 명령의 우선순위를 단순하게 관리하고, 이중·삼중 안전장치로 **"통제 불능, 원인 불명"인 상황을 만들지 않는 것**이 이번 프로젝트의 핵심 목표

하드웨어: Pixhawk 6C mini (PX4 v1.16) + 직접 조립한 쿼드콥터 + Jetson Orin Nano devkit

## 다층 안전 아키텍처

```
┌──────────────── Jetson Orin Nano (MC) ────────────────┐
│ L4  추적기 / 미션    YOLO, 공 추적, 웨이포인트         │  일반 테스트
│        │ 속도 "요청"만 (UDP, NED)                      │
│ L3  안전 감독자      판단: Dafny로 증명된 SafetyCore   │  Dafny 형식 검증
│                      입출력: 손으로 쓴 얇은 Python     │  pytest + 고장 주입
└────────┬───────────────────────────────────────────────┘
         │ MAVLink (TELEM2)
┌────────▼──────── Pixhawk 6C mini (FC) ─────────────────┐
│ L2  PX4 자체 안전    지오펜스, failsafe, 배터리, 통신 상실 │  params 대조 + SITL/HITL
│     EKF / PID / 모터 제어                               │
└────────┬───────────────────────────────────────────────┘
         ▼ ESC / 모터
 L1  조종자 RC (Jetson과 무관한 독립 경로)                    RC 오버라이드 시험
 L0  킬스위치 · 프롭가드 · 안전거리
```

**원칙: 위 계층은 요청만 할 수 있고, 아래 계층은 위 계층 없이도 안전해야 한다.**

- Jetson(MC)과 Pixhawk(FC)는 물리적으로 분리돼 있어요. Jetson이 느려지거나 죽어도 Pixhawk는 혼자 비행을 제어하고 failsafe를 실행해요.
- 실기체에서 코드는 **시동·이륙·착륙·모드 변경을 하지 않아요.** 조종자가 RC 스위치로 OFFBOARD를 켰을 때만 개입해요.
- 어느 계층이 고장 나도 할 일은 "명령을 멈추는 것" 하나예요. 감독자가 멈추면 setpoint가 끊기고, PX4가 1초 뒤 Hold로 전환해요.

## Dafny로 증명한 안전 속성

[SafetyCore.dfy](safety_critical_dafny_supported/common/src/pd_core/SafetyCore.dfy)의 `Step`(감독자 한 주기)에 대해 증명했어요.

| 속성 | 증명한 내용 | 위치 |
|---|---|---|
| Velocity Limit | 보내는 모든 명령: 수평 속력 ≤ `max_xy_speed`, 수직 ≤ `max_z_speed` | `StepProps` (`VelocityOk`) |
| Geofence | 바깥 방향 속도는 제동거리(v²/2a)가 소프트 펜스 안에서 끝나도록 제한 | `StepProps` (`GeofenceOk`) |
| Altitude Limit | 상한 이상에서 상승 명령 없음, 하한 이하에서 하강 명령 없음 | `StepProps` (`AltitudeOk`) |
| State Transition | 허용된 전이만 발생 (예: ACTIVE→STANDBY, BRAKING→ACTIVE, LATCHED→ACTIVE 불가) | `StepProps` (`Allowed`) |
| Emergency Latch | 시동이 켜져 있는 동안 LATCHED에서 나오지 않고 아무것도 보내지 않음 | `LatchIsSticky`, `RunLatchHolds` |
| Command Freshness | ACTIVE에서 보내는 명령은 유효기간 안의 요청에서만 나옴 | `StepProps` |
| Telemetry Validation | 위치를 쓰는 명령은 신선하고 범위 안인 텔레메트리일 때만 나옴 | `StepProps` (`TelemetryValid`) |
| Active ⇒ Healthy | ACTIVE면 조종자 OFFBOARD, 텔레메트리 정상, 비행 중, 배터리 정상, 하드 펜스·고도 대역 안. `Health()`와 따로 적어서 검사 하나가 빠지면 증명이 깨짐 | `StepProps` (`ActiveHealthy`), `HealthyWhenNoProblem` |
| Battery | 배터리 값이 기준 미만, PX4 배터리 경고, **값을 모르거나 5초 넘게 안 옴**(`require_battery`) → ACTIVE 불가 | `BatteryOk`, `ActiveHealthy` |
| No Consent | 건강하지 않은데 OFFBOARD가 켜지면 즉시 LATCHED, 0 setpoint도 안 보냄 | `NoConsentLatches` |
| GNSS Gate | `[gnss] required`(실외)면 3D 이상 fix·위성 수·정확도·나이가 기준 안일 때만 ACTIVE. 위치 유효 플래그만 약하게 만들므로 위 속성이 그대로 유지됨 | `GnssGate.StepGProps`, `RunGSafe`, `NoFixNeverActive` |
| Command Arbitration | 안전 조건이 걸리면 요청 내용은 결과에 영향을 주지 못함 | `ArbitrationSafetyWins` |
| Configuration Validation | 설정값 모순 검사, 감독자 범위가 PX4 한계 안에 들어감 | `ProblemsEmptyIffValid`, `NestedFenceInsideCircle` |
| Loop Invariant | 감독자 루프를 **임의의 입력 순서**로 돌려도 위 속성이 매 주기 성립 | `SafetyTrace.RunSafe`, `RunLatchHolds` |

**증명하지 않은 것**
- 실제 기체가 펜스를 넘지 않는다는 것: 관성, 위치 추정 오차, 통신 지연은 PX4 지오펜스(L2)와 시험으로 다뤄요. 여유값 계산: [fence-margin.md](not_safety_critical/common/docs/fence-margin.md).
- 실시간성: 시간은 입력값으로만 다루고, 주기와 지연은 [tests/timing](tests/timing/README.md)에서 실험으로 측정해요.
- 입출력 Python, pymavlink, OS: 얇게 유지하고 시험으로 확인하는 신뢰 기반(TCB)이에요.

장시간 실험(SITL 반복, soak, 변이, 증명 안정성, 퍼징, 부하 타이밍) 결과: [safety-experiments-2026-11-29.md](not_safety_critical/common/docs/safety-experiments-2026-11-29.md).

## 폴더 구성

| 폴더 | 내용 | 신뢰 근거 |
|---|---|---|
| [safety_critical_dafny_supported/](safety_critical_dafny_supported/common/src/pd_core) | `.dfy`만 있음. 감독자 판단 로직과 증명 | Dafny 증명 |
| [safety_critical_dafny_NOT_supported/](safety_critical_dafny_NOT_supported) | 안전에 중요하지만 증명 불가: Dafny 코어 연결부, MAVLink 송수신, 감독자 루프, preflight, 단계별 설정(`stage.toml`, PX4 params) | 코드 검토 + 테스트 |
| [not_safety_critical/](not_safety_critical) | 추적기, 영상 송출, 미션, 가상 조종자, 고장 주입 도구, 시뮬레이터 자산, 스크립트, 문서 | 일반 테스트 (틀려도 L3가 막음) |
| `generated/` | **빌드 결과 (수정 금지)**. 위 세 폴더로 만든 실행본, `legacy/`와 같은 구조 | 해시 목록 + CI |
| [tests/](tests) | unit, integration, fault_injection, timing, SITL, HITL | – |
| `legacy/` | Dafny 이전의 Python 구현 (참고용, 수정 안 함) | – |
| [build.sh](build.sh) | Dafny 증명 → Python 변환 → 조립 → 해시 목록 → 읽기 전용 | – |

**`generated/` 보호 장치**
1. 파일마다 맨 위에 "수정 금지" 경고 문구
2. 읽기 전용 권한
3. 해시 목록 (`MANIFEST.sha256`)
4. 커밋 훅: 손으로 고쳤거나 오래된 빌드면 커밋 거부
5. CI: GitHub에서 처음부터 다시 빌드해서 커밋된 것과 비교
6. 실행 전 검사: 해시가 안 맞으면 어떤 스크립트도 실행 거부
7. GitHub에서 생성 파일로 표시 (`.gitattributes`)
8. Claude 편집 차단 (`.claude/settings.json`)

## 작업 흐름

```bash
./build.sh
```

```bash
tests/run.sh
```

- `build.sh`는 Dafny 4.11.0이 필요해요. 증명이 하나라도 실패하면 아무것도 생성하지 않아요.
- `tests/run.sh`는 `generated/`를 대상으로 unit, integration, fault_injection, timing 테스트를 돌려요.
- `main`은 보호돼 있어요. 브랜치에서 작업하고 Pull Request로 합쳐요. CI(증명 + 재빌드 비교 + 테스트)가 통과해야 merge돼요.

## 단계별 계획

각 단계의 **통과 기준을 만족해야 다음 단계로** 넘어가요. 실행은 항상 `generated/<단계>/scripts/`에서 해요.

| # | 단계 | 장소 | 핵심 확인 | 문서 |
|---|---|---|---|---|
| 0 | 개념 설계 | PC | 시뮬레이터에서 공 추적 가능성 확인 (완료) | [concept_design](not_safety_critical/concept_design/README.md) |
| 1 | **SITL** | PC | 감독자·추적기·미션·고장 주입 전체를 시뮬레이터에서 | [SITL](not_safety_critical/SITL/README.md), [tests/SITL](tests/SITL/README.md) |
| 2 | **HITL** | PC + Pixhawk + Jetson | 실제 FC 파라미터·실제 Jetson 링크로 같은 시험 | [HITL](not_safety_critical/HITL/README.md), [tests/HITL](tests/HITL/README.md) |
| 3 | 실내 호버링 | 실내 | 하드웨어 통합 + Altitude 모드(수동) 1분 호버, 비행시간 측정 | [flight_indoor](not_safety_critical/flight_indoor/README.md) |
| 4 | 실내 RC 조종 & 비상 정지 | 실내 | 수동 비행, 킬스위치·RC 상실·텔레메트리 비상 정지 | 〃 |
| 5 | 실내 섀도 모드 추적 + 영상 송출 | 실내 | 추적기가 공 쪽으로 가려 하는지 (기체는 움직이지 않음), Wi-Fi 끊김 무영향 | 〃 |
| 6 | 실외 호버링 | 실외 | GPS·바람 속 안정 호버, 비행시간 측정 | [flight_outdoor](not_safety_critical/flight_outdoor/README.md) |
| 7 | 실외 RC 조종 | 실외 | 수동 비행, RTL·RC 상실·지오펜스 확인 | 〃 |
| 8 | 실외 mission flight & RC 통제권 확인 | 실외 | **첫 OFFBOARD**: 웨이포인트 비행 중 RC로 언제든 조종권 회수 | 〃 |
| 9 | 실외 축구공 추적 비행 | 실외 | 정지한 공 → 저속 공 → 드리블 순서로 실제 추적 | 〃 |
| 10 | 실외 추적 + 실시간 영상 송출 | 실외 | 중계 품질, 통신 끊김 대응 | 〃 |
| 11 | 실외 제어 계층 테스트 | 실외 | 고장 주입: 각 고장을 정해진 계층이 잡는지 | 〃 |

실내 단계는 수동 비행 전용이에요. 실내에는 위치 추정(GPS, 광류 센서)이 없어서 OFFBOARD가 필요한 시험은 모두 실외에서 해요.

## 시험 체계

| 도구 | 목적 | 위치 |
|---|---|---|
| Dafny | 감독자 논리의 안전성 증명 | `./build.sh` (CI에서도 실행) |
| unit | 컴파일된 코어를 무작위 수만 주기로 재확인, 단위 변환, 설정 파일 | [tests/unit](tests/unit) |
| integration | 가짜 PX4 ↔ 실제 감독자 프로세스 종단 시험 | [tests/integration](tests/integration) |
| fault_injection | 요청자 정지·종료, 이상 요청, 조종자 개입, heartbeat·위치 상실, 펜스, 배터리, 감독자 종료 | [tests/fault_injection](tests/fault_injection) |
| timing | setpoint 주기, stress-ng 부하, cyclictest | [tests/timing](tests/timing/README.md) |
| SITL / HITL | 실제 PX4 failsafe까지 포함한 절차 시험 | [tests/SITL](tests/SITL/README.md), [tests/HITL](tests/HITL/README.md) |
