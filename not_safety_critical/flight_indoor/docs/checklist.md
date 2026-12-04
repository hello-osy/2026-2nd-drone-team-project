# 실내 비행 체크리스트 (3–8단계)

[← flight_indoor README](../README.md)

**규칙**

- 각 단계의 통과 기준을 만족해야 다음 단계로 가요.
- 이상이 생기면 그 즉시 비행을 멈춰요. 블랙박스와 ULog로 원인을 찾기 전에는 다시 날지 않아요.
- 조종자는 언제든지 **Position 스위치 → 그래도 이상하면 킬스위치** 순서로 대응해요.

## 매 비행 공통 (배터리마다)

- [ ] 프롭 고정 상태, 프레임 균열, 배선 확인
- [ ] 배터리 만충, 전압 확인
- [ ] 사람 위치와 안전거리 확인, 그물망/프롭가드 확인
- [ ] RC 송신기 켜기 → 기체 전원 → QGC 연결 → 경고 없음
- [ ] Jetson SSH 접속:

    ```bash
    bash generated/flight_indoor/scripts/preflight.sh
    ```

    **GO**가 나와야 해요.
- [ ] 비행 후: 블랙박스(`logs/`)와 ULog 백업, 특이사항 기록

---

## 3. 실내 호버링 (0단계 기체 점검 포함)

**0단계 기체 점검** (프롭 제거 상태)

- [ ] [하드웨어 통합 4가지](hardware.md) 완료 (BEC 벤치 시험으로 V_fail 측정 포함)

- [ ] 기체(airframe) 설정, 모터 순서·회전 방향 (QGC Motor Test)
- [ ] ESC 캘리브레이션, 가속도·자이로·나침반 캘리브레이션
- [ ] 전원 모듈 보정 → `px4-indoor.params`의 `BAT1_*` TODO를 실제 값으로 채우기
- [ ] 옵티컬 플로우 + 거리센서 장착, 데이터 확인 (QGC MAVLink Inspector)
- [ ] RC 캘리브레이션, 모드 스위치(Position / Hold / Offboard) + 킬스위치 배정
- [ ] **킬스위치 시험**: 프롭 없이 시동 → 킬스위치 → 모터 즉시 정지
- [ ] `px4-indoor.params`의 나머지 값을 QGC에서 입력하고 재부팅

**비행**

- [ ] Position 모드로 이륙, 고도 1 m 호버 1분
- [ ] ULog 진동 확인 (Flight Review의 Vibration 항목)
- [ ] 호버 비행시간 측정 → `COM_FLT_TIME_MAX` TODO 채우기 (측정값의 약 60%)

**통과 기준**

- 1분 동안 위치 유지 오차가 작고(눈으로 봐서 ±0.3 m 이내) 진동이 정상 범위
- `preflight.sh` GO (TODO 없음)

## 4. 실내 RC 조종

- [ ] Position 모드: 전후좌우 이동, 정지, 회전
- [ ] Altitude 모드 비상 연습: 위치 추정이 없을 때를 대비
- [ ] 모드 스위치 전환 연습: Position ↔ Hold
- [ ] RC 송신기 끄기 → `NAV_RCL_ACT`(Land) 동작 확인 (낮은 고도에서)

**통과 기준**: 조종자가 펜스 범위(±2.5 m) 안에서 원하는 위치에 정지할 수 있음

## 5. 실내 mission flight & RC 통제권 확인

```bash
bash generated/flight_indoor/scripts/supervisor.sh
```

```bash
bash generated/flight_indoor/scripts/mission.sh
```

- [ ] 조종자가 Position 모드로 이륙 → 1.5 m 호버 → 감독자가 `STANDBY: ready` 상태인지 확인
- [ ] OFFBOARD 스위치 → 감독자 `ACTIVE` → 1 m 사각형 웨이포인트를 0.2 m/s로 비행
- [ ] **RC 통제권 확인 1**: 비행 중 모드 스위치 → Position → 감독자 즉시 `LATCHED`, 기체가 그 자리에 정지
- [ ] **RC 통제권 확인 2**: (새 비행) 비행 중 스틱을 움직이면 조종권이 넘어옴 (`COM_RC_OVERRIDE`)
- [ ] **RC 통제권 확인 3**: `mission.sh`를 Ctrl+C로 종료 → BRAKING → LATCHED → PX4 Hold
- [ ] LATCHED 후 OFFBOARD 스위치를 다시 올려도 진입하지 않는지 확인 (재진입 금지)

**통과 기준**: 위 세 가지 회수 방법 모두 1초 안에 조종권이 넘어오고, 블랙박스에 이유가 기록됨

## 6. 실내 축구공 추적 비행

```bash
bash generated/flight_indoor/scripts/tracker.sh
```

- [ ] **섀도 모드**: 조종자가 Position 모드로 공 위를 날아다니는 동안 노트북 영상(`http://<Jetson>:8080`)의 회색 화살표가 **공 쪽을** 가리키는지 확인
    - 반대면 `rotation_deg` / `flip`을 고치고 다시 확인
    - **이 확인 전에는 OFFBOARD 금지**
- [ ] 정지한 공 위에서 OFFBOARD → 기체가 공 위로 천천히 이동 → 유지 구간 안에서 정지
- [ ] 공을 천천히 굴리기 → 추적 → 공을 치우기 → SEARCH(정지) → 8초 후 GIVE_UP → BRAKING → LATCHED
- [ ] 실내 조명에서 실제 공 검출률 확인. 낮으면 실제 공 영상으로 YOLO 재학습

**통과 기준**: 정지·저속 공을 화면 안에 유지, RUNAWAY 없음

## 7. 실내 추적 + 실시간 영상 송출

- [ ] 노트북에서 전방·하방 영상을 동시에 보면서 추적 (`inference_ms`, 영상 지연 기록)
- [ ] 영상 시청 중 **Wi-Fi 끊기** (노트북 Wi-Fi 끄기) → 비행·추적에 영향 없는지 확인 (안전 사슬과 무관해야 함)
- [ ] 송출 부하로 YOLO 지연이 늘어나서 `max_detection_age`를 넘는지 확인 (넘으면 SEARCH로 정지)

**통과 기준**: 송출 중에도 6단계 성능 유지, Wi-Fi가 끊겨도 비행에 영향 없음

## 8. 실내 제어 계층 테스트

감독자 `ACTIVE` + 추적기 또는 미션이 실행 중인 상태에서 진행해요.

```bash
bash generated/flight_indoor/scripts/faults.sh
```

시나리오가 끝날 때마다 조종자가 화면 안내에 따라 다시 OFFBOARD로 전환해요. 실기체는 재진입이 금지돼 있어서, 착륙·시동 끄기 후 다시 이륙해야 할 수도 있어요.

| 시나리오 | 기대 결과 | 판정 |
|---|---|---|
| `bogus_request` | 명령 ≤ 0.3 m/s | 자동 |
| `fence_push` | 하드 펜스(±2.5 m) 안에서 정지 | 자동 + 육안 |
| `pilot_override` | 조종자가 Position으로 → 즉시 LATCHED | 자동 |
| `tracker_freeze`, `tracker_kill` | BRAKING → LATCHED → PX4 Hold | 자동 + QGC 모드 확인 |
| `supervisor_kill` (따로 실행) | 1초 후 PX4 Hold | QGC 모드 확인 + ULog |
| `supervisor_freeze` (따로 실행) | 1초 후 PX4 Hold, 재개 후에도 명령 없음 | QGC 모드 확인 + ULog |

`gps_loss`, `rc_loss`, `kill_switch`는 SITL에서만 자동으로 시험해요. 실기체에서는 비행 전에 **프롭을 분리하고** 벤치에서 PX4 쪽만 확인해요.
- 시동 상태에서 조종기를 끄면 QGC에 RC 상실 failsafe(`NAV_RCL_ACT`)가 0.5초(`COM_RC_LOSS_T`) 안에 뜨는지
- 시동 상태에서 킬스위치(`RC_MAP_KILL_SW`)를 올리면 모터 출력이 즉시 0이 되는지 (PX4 킬스위치는 시동을 바로 끄지 않고 출력만 끊어요. SITL의 `kill_switch`는 그보다 강한 공중 강제 disarm이에요)

추가로 수동으로 시험해요 (낮은 고도, 조종자 대기).

- [ ] TELEM2 케이블 분리 → PX4 Hold
- [ ] Jetson 전원 분리 → PX4 Hold, Pixhawk는 계속 동작
- [ ] 배터리 경고: 실제 저전압까지 날지 말고, `BAT_LOW_THR` 동작은 비행 기록으로 확인

**통과 기준**: 모든 시나리오 PASS, 각 이벤트가 블랙박스와 ULog에 시간순으로 기록됨 → 실외 단계로
