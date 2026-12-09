# 실외 비행 체크리스트 (6–11단계)

[← flight_outdoor README](../README.md)

실내 체크리스트의 [매 비행 공통](../../flight_indoor/docs/checklist.md#매-비행-공통-배터리마다) 항목을 똑같이 지키고, 아래를 추가로 확인해요.

## 매 비행 공통 (실외 추가)

- [ ] 비행 승인 범위(장소, 시간, 고도) 안인지
- [ ] 풍속, 강수 확인
- [ ] 사이드라인 안전 구역에서 시동 → QGC에서 Home 위치 확인
- [ ] 경기장 안 사람 통제 (시험 단계에서는 선수 없이)
- [ ] `preflight.sh` **GO** (GPS 위성 10개 이상, RC, 펜스 포함 관계)

---

## 6. 실외 호버링

- [ ] Position 모드로 이륙, 4 m 호버 2분 (바람 속 위치 유지)
- [ ] GPS/나침반 상태 확인 (QGC 경고 없음, 기수 방향이 실제와 일치)
- [ ] 실외 호버 비행시간 측정 → `COM_FLT_TIME_MAX` 재설정

**통과 기준**: 바람 속에서 안정적으로 위치를 유지하고 나침반 경고가 없음

## 7. 실외 RC 조종

- [ ] Position 모드로 펜스 범위(N±6 / E±8 m) 안을 이동하고 정지
- [ ] **RTL 확인**: 낮은 고도에서 RTL 스위치/명령 → `RTL_RETURN_ALT`(8 m)까지 상승 → Home으로 복귀 → 착륙
- [ ] RC 송신기 끄기 → `NAV_RCL_ACT`(Return) 동작 (조종자는 즉시 다시 켤 준비)
- [ ] **지오펜스 확인**: 조종자가 천천히 `GF_MAX_HOR_DIST` 쪽으로 이동 → 경계에서 Return

**통과 기준**: RTL, RC 상실, 지오펜스가 의도대로 동작하고 ULog에 기록됨

## 8. 실외 mission flight & RC 통제권 확인 (첫 OFFBOARD)

이 기체로 하는 **첫 OFFBOARD 비행**이에요. 실내에서는 위치 추정이 없어 OFFBOARD를 못 했어요. 넓은 곳에서, 낮은 속도로, 조종자가 스위치에 손을 올린 채로 시작해요.

```bash
bash generated/flight_outdoor/scripts/supervisor.sh
```

```bash
bash generated/flight_outdoor/scripts/mission.sh
```

- [ ] 조종자가 Position 모드로 이륙 → 4 m 호버 → 감독자가 `STANDBY: ready` 상태인지 확인
- [ ] OFFBOARD 스위치 → 감독자 `ACTIVE` → 4 m 사각형 웨이포인트를 0.5 m/s로 비행
- [ ] **RC 통제권 확인 1**: 비행 중 모드 스위치 → Position → 감독자 즉시 `LATCHED`, 기체가 그 자리에 정지
- [ ] **RC 통제권 확인 2**: (새 비행) OFFBOARD 중 롤/피치/요 스틱을 30 % 넘게 움직이면 QGC에 `Supervisor LATCHED: PilotSticks`, 약 1초 뒤 Position. 모드 스위치는 즉시 Position
- [ ] **고도 조절**: OFFBOARD로 넘긴 고도를 유지하는지, 스로틀을 올리고 내리면 2.5~6 m 안에서 따라 움직이는지, 중앙에 두면 멈추는지
- [ ] **RC 통제권 확인 3**: `mission.sh`를 Ctrl+C로 종료 → BRAKING → LATCHED → PX4 Position
- [ ] LATCHED 후 OFFBOARD 스위치를 그대로 두면 다시 진입하지 않는지 확인. Position으로 바꾸고 3초 뒤 QGC에 `Supervisor READY`가 뜬 다음 OFFBOARD로 바꾸면 다시 진입하는지 확인 (`allow_reengage = true`)
- [ ] 바람 속에서 웨이포인트 정확도 확인 (`accept_radius` 0.4 m)

**통과 기준**: 세 가지 회수 방법 모두 1초 안에 조종권이 넘어오고, 블랙박스에 이유가 기록됨

## 9. 실외 축구공 추적 비행

```bash
bash generated/flight_outdoor/scripts/tracker.sh
```

- [ ] 섀도 모드로 화살표 방향 재확인 (실외 카메라 노출과 잔디 배경에서). 실내 5단계에서 검증한 `rotation_deg`를 그대로 써요
- [ ] 정지한 공 위에서 OFFBOARD → 기체가 공 위로 천천히 이동 → 유지 구간 안에서 정지
- [ ] 공을 치우기 → SEARCH(정지) → `search_timeout` 후 GIVE_UP → BRAKING → LATCHED
- [ ] 정지한 공 → 저속으로 굴리는 공 → 사람이 드리블하는 공 순서로 추적
- [ ] 실제 잔디에서 YOLO 검출률 기록. 낮으면 실외 영상으로 재학습
- [ ] 공이 펜스 밖으로 나가면 → 소프트 펜스에서 정지 → 공이 돌아오면 다시 추적

**통과 기준**: 발표 검증 지표 측정 — 공 검출률, 화면 유지율, 중심 오차, 움직임 안정성

## 10. 실외 추적 + 실시간 영상 송출

- [ ] QGC 비디오 창에서 하방 영상(H.264/H.265, UDP 5600, `tracker.sh --stream-host <노트북 IP>`)을 보면서 추적. 녹화는 QGC 녹화 버튼으로 해요(카메라를 직접 열지 않기)
- [ ] 통신 거리에 따른 영상 끊김 확인. 영상이 끊겨도 비행은 정상이어야 해요
- [ ] 고정 카메라와 같은 공 경로로 비교 촬영 (발표 자료용)

**통과 기준**: 경기 구간 촬영 시연 가능 (배터리 1개 분량)

## 11. 실외 제어 계층 테스트

감독자 `ACTIVE` + 추적기 또는 미션이 실행 중인 상태에서 진행해요. 같은 시나리오를 SITL과 HITL A에서 먼저 통과했어요.

```bash
bash generated/flight_outdoor/scripts/faults.sh
```

시나리오가 끝날 때마다 조종자가 화면 안내에 따라 다시 OFFBOARD로 전환해요. 실외는 재진입이 켜져 있어요: Position으로 바꾸고 `Supervisor READY`를 본 뒤 다시 OFFBOARD로 전환해요.

| 시나리오 | 기대 결과 | 판정 |
|---|---|---|
| `bogus_request` | 명령 ≤ `max_xy_speed` | 자동 |
| `fence_push` | 하드 펜스 안에서 정지. 바람 속 제동거리가 소프트 펜스 여유(1.5 m) 안 | 자동 + 육안 |
| `pilot_override` | 조종자가 Position으로 → 즉시 LATCHED | 자동 |
| `tracker_freeze`, `tracker_kill` | BRAKING → LATCHED → PX4 Position | 자동 + QGC 모드 확인 |
| `supervisor_kill` (따로 실행) | 1초 후 PX4 Position | QGC 모드 확인 + ULog |
| `supervisor_freeze` (따로 실행) | 1초 후 PX4 Position, 재개 후에도 명령 없음 | QGC 모드 확인 + ULog |

`gps_loss`, `rc_loss`, `kill_switch`는 SITL에서만 자동으로 시험해요. RC 상실과 킬스위치는 실내 4단계에서 수동으로 확인했어요.

추가로 수동으로 시험해요 (낮은 고도, 조종자 대기).

- [ ] TELEM2 케이블 분리 → PX4 Position
- [ ] Jetson 전원 분리 → PX4 Position, Pixhawk는 계속 동작
- [ ] 텔레메트리 비상 정지(QGC)가 비행 중에도 들어가는지는 **실제로 누르지 말고** 링크 상태(RSSI, 지연)만 기록
- [ ] 배터리 경고: 실제 저전압까지 날지 말고, `BAT_LOW_THR` 동작은 비행 기록으로 확인
- [ ] 모든 결과를 블랙박스와 ULog로 정리 → 최종 발표 자료

**통과 기준**: 모든 고장이 정해진 계층에서 잡히고, 원인이 로그로 설명됨
