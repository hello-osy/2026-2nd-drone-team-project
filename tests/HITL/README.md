# HITL 시험 절차

실제 Pixhawk 6C mini와 실제 Jetson을 루프에 넣어서 SITL과 같은 시험을 반복해요. 절차와 배선은 [generated/HITL/README.md](../../generated/HITL/README.md)에 있어요.

**Jetson에서 실행** (관찰자 연결 없음: PX4 쪽 결과는 QGC로 확인)

```bash
bash tests/HITL/run_faults.sh
```

**사람이 직접 하는 고장 주입** (프롭 제거)

| 고장 | 기대 결과 |
|---|---|
| RC 모드 스위치 → Position | 감독자 즉시 LATCHED, 송신 0 |
| 스틱 조작 (`COM_RC_OVERRIDE`) | 조종권 이동, 감독자 LATCHED |
| TELEM2 케이블 분리 | PX4 1 s 안에 Hold |
| Jetson 전원 분리 | PX4 1 s 안에 Hold, Pixhawk 계속 동작 |
| RC 송신기 끄기 | `NAV_RCL_ACT` (Return) |

**통과 기준**
- 모든 항목이 기대대로 동작
- ULog(Flight Review)에서 이벤트가 시간순으로 확인됨
