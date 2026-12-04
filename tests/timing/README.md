# timing: 감독자 루프 시간 검증 (실험)

형식 검증(UPPAAL, WCET 분석)은 하지 않아요. 대신 **"감독자가 늦거나 멈춰도 PX4가 받쳐준다"**를 실험으로 확인해요.

| 측정 | 방법 | 통과 기준 |
|---|---|---|
| setpoint 주기 | `tests/run.sh timing`: 가짜 PX4에 도착한 setpoint 간격 | 중앙값 50±15 ms, p99 < 150 ms, 최대 < 400 ms |
| 부하 상태의 주기 | `tests/timing/stress.sh 60` (stress-ng: 전 CPU + 메모리 50%) | 위와 같음 |
| OS 스케줄링 지연 | `stress.sh`가 cyclictest도 함께 실행 (설치돼 있으면) | 최대 지연 기록 (Jetson 기준값으로 보관) |
| 감독자 정지 시 | fault_injection의 `test_supervisor_killed`, `test_requester_frozen` | setpoint가 즉시 끊김 → PX4 `COM_OF_LOSS_T`(1 s)가 처리 |

**왜 이 정도로 충분한가**
- 최대 간격 400 ms라는 기준은 PX4 offboard 상실 판정 시간(1 s)보다 훨씬 짧아요.
- 감독자가 그보다 더 오래 멈추면, 그건 PX4가 Hold로 받아야 하는 고장이에요. 그 처리는 fault_injection과 SITL/HITL에서 확인해요.

**측정 해상도**
가짜 PX4가 20 ms마다 수신을 확인하기 때문에 간격이 40/60 ms 단위로 기록돼요 (중앙값 약 40 ms). 실제 주기는 50 ms예요.

**Jetson에서 할 일**
1. 15W 모드에서 `stress.sh 60`을 실행하고 YOLO 추적기를 함께 돌려요.
2. 출력된 숫자를 이 표에 기록해요.
