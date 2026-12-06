# 펜스 여유값(`fence_margin`)을 정하는 방법

Dafny가 증명하는 것은 **명령**에 대한 성질입니다. 바깥으로 향하는 속도 명령은 제동거리 v²/2a가
소프트 펜스(하드 펜스에서 `fence_margin`만큼 안쪽) 안에서 끝나도록 줄어듭니다 (`GeofenceOk`).
실제 기체가 그 자리에서 멈춘다는 것은 증명 범위 밖입니다. 그 차이를 메우는 것이 `fence_margin`입니다.

## 규칙

```
fence_margin  >=  e_pos  +  v_max × t_lat  +  k × v_max² / (2 a)
```

| 항 | 의미 | 값의 출처 |
|---|---|---|
| `e_pos` | 위치 추정 오차. 감독자가 "펜스 안"이라고 믿을 때 실제로 바깥에 있을 수 있는 거리 | 실외: GNSS 게이트가 허용하는 최대값 `[gnss].max_h_acc` (그보다 나쁘면 ACTIVE 불가). 실내: 광류 + 거리센서 드리프트 가정 0.3 m. 지금 실내는 광류 센서 없이 수동 비행 전용(`manual_only`)이라 감독자가 OFFBOARD를 할 수 없어서, 이 값은 광류 센서를 달 때 다시 확인해요 |
| `t_lat` | 텔레메트리 나이 + 감독자 주기 + PX4 setpoint 반영 지연 | 0.15 s (telemetry 30 Hz, 감독자 20 Hz, 링크 지연). tests/timing으로 재확인 |
| `k × v²/2a` | 명령은 v²/2a에서 멈추라고 하지만 PX4 속도 제어기가 따라오는 동안 더 밀림 | SITL 실측: v = 0.7 m/s, a = 1.0 m/s² (v²/2a = 0.245 m)에서 소프트 펜스를 0.31–0.44 m 넘어감 → k ≈ 1.8. 여유를 두어 **k = 2** |

시뮬레이션 단계(SITL, HITL)는 위치가 참값에 가까워 `e_pos ≈ 0`이므로 이 규칙을 적용하지 않습니다.
실기체 단계(`flight_*`)는 `tests/unit/test_bridge_and_configs.py`의 `test_fence_margin_budget`이 매 빌드마다 확인합니다.

## 현재 값

| 단계 | e_pos | v_max | a | 필요 | 설정 | 남는 여유 |
|---|---|---|---|---|---|---|
| flight_indoor | 0.30 (광류 가정) | 0.3 | 0.5 | 0.30 + 0.045 + 0.18 = **0.53 m** | 0.7 m | 0.17 m |
| flight_outdoor | 1.00 (`max_h_acc`) | 0.7 | 1.0 | 1.00 + 0.105 + 0.49 = **1.60 m** | 2.0 m | 0.40 m |

flight_outdoor는 원래 1.5 m였지만 위 규칙으로는 부족해서 2.0 m로 늘렸고, GNSS 게이트의 `max_h_acc`를 1.0 m로 묶었습니다.
`max_h_acc`를 늘리려면 `fence_margin`도 같이 늘려야 합니다(시험이 막습니다).

## 하드 펜스 바깥

하드 펜스를 넘으면 감독자는 BRAKING → LATCHED로 조종자/PX4에 넘깁니다(`OutsideFence`).
그 바깥은 PX4 지오펜스(`GF_MAX_HOR_DIST`, `GF_ACTION`)가 맡습니다. 감독자 펜스 전체가 PX4 원 안에 있는지는
`SafetyConfig.NestedInPx4`(Dafny)와 `test_nested_with_own_params`가 확인합니다.

## 다시 재야 하는 것

1. 실기체에서 `fence_push` 시험(flight_indoor 체크리스트)으로 실제 넘어간 거리를 재서 `k`를 갱신합니다.
2. 실내 광류 드리프트: 정지 호버 3분 동안 위치 추정값과 바닥 표시의 차이를 기록해 `e_pos`를 갱신합니다.
3. 값이 바뀌면 이 문서의 표와 `test_fence_margin_budget`의 상수를 함께 고칩니다.
