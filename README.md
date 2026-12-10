# AI 기반 자율 풋살 중계 드론 (3조)

> 공만 보면 따라가는 드론. 축구 경기를 촬영하며 공을 추적하고, 실시간으로 중계하는 PD 드론.

2026-2학기 드론의이해와응용 · 3조

## 상태 기계 (FSM)

L3 안전 감독자(Jetson)의 상태는 [SafetyCore.dfy](safety_critical_dafny_supported/common/src/pd_core/SafetyCore.dfy)의 `Phase`이고, 전이는 `Allowed`로 증명돼 있어요. 감독자는 **시동·모드 변경을 하지 않아요.** 조종자와 PX4가 모드를 바꾸면, 감독자는 그걸 보고 setpoint를 보낼지 말지만 정해요.

### 실외 (GPS, OFFBOARD 가능)

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Disarmed
    Disarmed --> Standby: 시동 ON
    Standby --> Standby: 건강 검사 (NotReady / Ready, Ready면 0 setpoint만)
    Standby --> Active: Ready였던 다음 주기에 조종자 OFFBOARD ON + 모두 정상
    Standby --> Latched: OFFBOARD ON인데 비정상 (NoConsent) / Ready를 거치지 않음 (EngagedBeforeReady)
    Active --> Active: 신선한 요청 → 제한된 속도 전달
    Active --> Braking: 건강 이상 / 요청 끊김
    Braking --> Latched: 제동 시간 끝
    Active --> Latched: 조종자 OFFBOARD OFF / heartbeat 상실
    Braking --> Latched: 조종자 OFFBOARD OFF / heartbeat 상실
    Latched --> Latched: 아무것도 안 보냄
    Latched --> Standby: 조종자 OFFBOARD OFF + 3초 경과 (allow_reengage, 실외만 켜짐)
    Standby --> Disarmed: 시동 OFF
    Active --> Disarmed: 시동 OFF
    Braking --> Disarmed: 시동 OFF
    Latched --> Disarmed: 시동 OFF
```

| PX4 쪽 (L2) | 동작 |
|---|---|
| setpoint 끊김 1 s (`COM_OF_LOSS_T`) | Position (`COM_OBL_RC_ACT 0`): 스틱이 바로 살아 있음 |
| RC 상실 0.5 s | Return (`NAV_RCL_ACT 2`) |
| 지오펜스 이탈 | Return (`GF_ACTION 3`) |
| 배터리 위험 / 비상 | Return / Land (`COM_LOW_BAT_ACT 3`) |
| 텔레메트리(QGC) 상실 10 s | Return (`NAV_DLL_ACT 2`) |
| 조종자 모드 스위치 | 언제든 즉시 OFFBOARD를 빼앗음 |
| 조종자 스틱 (OFFBOARD 중) | 스로틀: 유지 고도를 올리고 내림. 롤·피치·요 30 % 초과: 감독자가 즉시 침묵 → 약 1초 뒤 Position. PX4 1.16은 스로틀만 예외로 둘 수 없어 스틱 오버라이드는 껐음 (`COM_RC_OVERRIDE 0`) |
| 조종자 스틱 (Return·Hold·Land 중) | 무시. Return을 선택하면 스틱을 건드려도 취소되지 않음. 빠져나오려면 모드 스위치를 다른 위치로 옮기거나 킬 스위치 |

### 실내 (GPS·광류 없음, 수동 비행 전용)

위치 추정이 없어서 건강 검사가 항상 `PosInvalid`예요. 그래서 감독자는 **Standby(NotReady)에서 벗어나지 않고**, Active·Braking은 도달할 수 없어요. 추적기는 방향만 보여 주는 섀도 모드예요. 비행은 조종자가 PX4 모드로 직접 해요.

```mermaid
stateDiagram-v2
    direction LR
    state "감독자 (L3)" as L3 {
        [*] --> Disarmed
        Disarmed --> Standby: 시동 ON
        Standby --> Standby: NotReady(PosInvalid), 아무것도 안 보냄
        Standby --> Latched: OFFBOARD ON (NoConsent, PX4도 위치 없어서 거부)
        Standby --> Disarmed: 시동 OFF
        Latched --> Disarmed: 시동 OFF
    }
    state "PX4 + 조종자 (L2 / L1)" as PX4 {
        [*] --> 대기
        대기 --> Altitude: 게임패드 시동 (Altitude / Stabilized)
        Altitude --> Land: 조종 입력 끊김 0.5 s (NAV_RCL_ACT 3, 위치 없음 → 수직 하강)
        Altitude --> Land: 배터리 위험 (COM_LOW_BAT_ACT 2)
        Altitude --> 대기: 스로틀 내려 착륙 → 자동 시동 OFF
        Land --> 대기: 착지 → 시동 OFF
        Altitude --> 대기: QGC Emergency Stop (즉시 모터 정지)
        Land --> 대기: QGC Emergency Stop
    }
```

지금은 RC 송신기가 없어서 QGC 게임패드로 조종해요 (`COM_RC_IN_MODE 1`, `stage.toml`의 `pilot_input = "joystick"`). 게임패드 입력과 Emergency Stop이 **둘 다 433 MHz 텔레메트리 무선**으로 가기 때문에, 무선이 끊기면 자동 하강만 남아요. 그물이나 테더는 필수예요. RC가 생기면 `COM_RC_IN_MODE 0`, `RC_MAP_KILL_SW >0`, `pilot_input = "rc"`로 되돌려요.

김서경 / 이훈행 / 오상영

## 프로젝트 목표

1. **공 추적**: 하방 카메라 + YOLO로 공을 찾고, 공이 화면 중앙 30% 유지 구간을 벗어나면 그쪽으로 천천히(최대 0.7 m/s) 이동
2. **실시간 중계**: 같은 하방 카메라 영상을 H.264/H.265(RTP/UDP)로 QGC에 송출 (카메라 1대를 추적기가 열고 직접 인코딩해서 보내요)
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
- 어느 계층이 고장 나도 할 일은 "명령을 멈추는 것" 하나예요. 감독자가 멈추면 setpoint가 끊기고, PX4가 1초 뒤 실외는 Position(스틱이 살아 있는 호버링), 그 외는 설정된 모드로 전환해요.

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
| Standby First | ACTIVE는 직전 주기가 "STANDBY·Ready"(조종자 조종 중, 0 setpoint 송신)였을 때만 진입. 감독자가 OFFBOARD 도중에 (재)시작되거나 시동 직후 OFFBOARD면 LATCHED | `ActiveOnlyAfterReady`, `OutEngagedBeforeReady` |
| GNSS Gate | `[gnss] required`(실외)면 3D 이상 fix·위성 수·정확도·나이가 기준 안일 때만 ACTIVE. 위치 유효 플래그만 약하게 만들므로 위 속성이 그대로 유지됨 | `GnssGate.StepGProps`, `RunGSafe`, `NoFixNeverActive` |
| Command Arbitration | 안전 조건이 걸리면 요청 내용은 결과에 영향을 주지 못함 | `ArbitrationSafetyWins` |
| Configuration Validation | 설정값 모순 검사, 감독자 범위가 PX4 한계 안에 들어감 | `ProblemsEmptyIffValid`, `NestedFenceInsideCircle` |
| Loop Invariant | 감독자 루프를 **임의의 입력 순서**로 돌려도 위 속성이 매 주기 성립 | `SafetyTrace.RunSafe`, `RunLatchHolds` |

### 기능 명세: "안전하지만 쓸모없는 구현"도 걸러내기

위 표는 전부 "하지 않는 것"이라, 아무것도 안 보내거나 항상 0을 내는 구현도 통과해요. 그래서 "무엇을 하는지"도 증명했어요 (기준: 모든 결과를 다루는가, 출력을 입력과 연결하는가, 상수·no-op 구현이 통과하는가, 구체적인 예로 확인했는가).

| 대상 | 증명한 내용 | 위치 |
|---|---|---|
| FSM 결과표 | 단계·입력의 **모든 조합 17가지**에 대해 출력과 다음 상태 전체를 정확히 명시. 빠진 경우 없음 | `OutLinkLost` … `OutReengage`, `OutcomeTableComplete` |
| 송신 조건 | 명령을 보낼지 말지는 기체·상태만으로 결정 (요청 내용과 무관). 0이 아닌 명령은 ACTIVE에서만 | `CommandsExactly`, `MotionOnlyWhenActive` |
| 제동 시간 | BRAKING은 `brake_time` 창 안에서만 유지, 창은 연장 불가. 시계가 뒤로 가도 끝남 | `EndsBraking`, `SafetyTrace.RunBrakingBounded` |
| 지오펜스 | 한계 안의 속도는 **그대로** 통과, 줄일 땐 허용되는 **최대** 속도, 소프트 펜스 밖에선 바깥쪽 0·안쪽 자유, 제동거리가 실제로 펜스 안에서 끝남 | `FenceAxisExact`, `FenceAxisMaximal`, `FenceAxisBlocksOutward`, `FenceStopsInside` |
| 명령 계산 | 한계 안의 요청은 그대로 전달, 방향이 뒤집히지 않음, 한 주기에 가속 한 스텝 이하, 요청 0이면 감속만, yaw는 잠근 값 | `ComputeCmdExact`, `ComputeCmdShape` |
| 고도 유지(호버) | 목표는 대역 안으로 클램프, 수직 명령은 항상 목표 쪽, 목표에서 정확히 0 | `ComputeCmdAltitude` |
| 고도 잠금·스로틀 | OFFBOARD로 넘긴 순간의 고도를 유지(설정 고도로 가지 않음). 스로틀 중앙(±20 %)이면 안 움직이고, 스틱 방향으로만 움직이며, 대역을 벗어나지 않음. 풀 스틱 = `max_z_speed` | `OutEngage`, `LockStepProps`, `PilotClimbProps` |
| 조종자 스틱 인계 | ACTIVE에서 롤·피치·요가 30 %를 넘으면 그 주기에 LATCHED, 아무것도 안 보냄. 스틱 데이터가 끊기면 제동 | `OutPilotSteers`, `OutEngageSteering`, `HealthExact` (`StickStale`) |
| 속도 제한 | 한계 안이면 그대로, 줄여도 한계의 15/16 이상 유지, 0으로 만들지 않음 | `LimitNorm`, `LimitNormTight`, `LimitNormKeepsMoving` |
| Health / 설정 / GNSS | 문제가 없을 때만 정상, 보고한 이유가 실제 원인. 설정 문제 이름이 해당 규칙과 1:1. 좋은 fix는 반드시 통과하고 게이트가 결과를 바꾸지 않음 | `HealthExact`, `ProblemsExact`, `GoodIsOk`, `GoodFixIsStep` |
| YOLO → 이동 방향 | [Guidance.dfy](safety_critical_dafny_supported/common/src/pd_core/Guidance.dfy): 공 없음·화면 밖·고도 없음·잘못된 설정 → 정지, 유지 구역 → 정지, 그 외엔 공 쪽으로(축별 부호), 속력 ≤ 최대, 한계 안에선 정확히 gain × 지면 오차, 0이 되지 않음. `pd_tracker/control.py`는 단위 변환만 함 | `GuideNoBall`, `GuideRejects`, `GuideDeadZone`, `GuideDirection`, `GuideExact`, `GuideMoves` |
| 증명으로 쓴 테스트 | 실내 설정값으로 한 비행 전체(대기→ACTIVE→전달→제동→LATCHED→시동 끔), 거부 사례, 펜스·방향 계산의 구체적 숫자. 명세만으로 값이 하나로 정해지는지 확인 | [SafetyExamples.dfy](safety_critical_dafny_supported/common/src/pd_core/SafetyExamples.dfy) |

`tests/long/dafny_mutation.py`에 "항상 0", "항상 LATCHED", "부호 반대" 같은 변이를 넣어 위 명세가 실제로 잡아내는지 확인해요.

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
