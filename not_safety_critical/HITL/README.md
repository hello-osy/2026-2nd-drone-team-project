# 2단계: HITL

실제 하드웨어를 하나씩 루프에 넣어서 SITL과 같은 시험을 반복해요. 두 가지 방식이 있고 **A → B 순서**로 진행해요.

[← 프로젝트 README](../../README.md) · [이전: SITL](../SITL/README.md) · [다음: 실내 비행](../flight_indoor/README.md)

| 방식 | 실물 | 시뮬레이션 | 무엇을 검증하나 |
|---|---|---|---|
| **A. Jetson-in-the-loop** | Jetson (감독자 + 추적기) | PC의 PX4 SITL + Gazebo (카메라 포함) | Jetson의 소프트웨어 스택 그대로: GPU YOLO, 네트워크, 성능 |
| **B. Pixhawk HITL** | Pixhawk 6C mini + Jetson(TELEM2) + **실제 RC** | PC의 jMAVSim 물리 | 실제 FC 파라미터, TELEM2 링크, RC 오버라이드·킬스위치 |

## 공통 준비 (Jetson)

```bash
bash generated/common/scripts/setup_jetson.sh
```

```bash
bash generated/HITL/scripts/test.sh
```


## A. Jetson-in-the-loop

PC에서 다음을 실행해요. SITL 1~2번 터미널과 같아요.

```bash
bash generated/SITL/scripts/sim.sh
```

```bash
bash generated/SITL/scripts/bridge.sh
```

```bash
bash generated/HITL/scripts/relay.sh
```

```bash
bash generated/HITL/scripts/camserver.sh
```

- `relay.sh`: PX4 :14540 ↔ Jetson 중계
- `camserver.sh`: 카메라를 `http://PC:8090/down.mjpg`로 내보내기

`HITL/configs/stage-jil.toml`은 PC가 `192.168.100.2`(USB-LAN), Jetson이 `192.168.100.10`이라고 가정해요. 다르면 그 파일의 주소를 바꾼 뒤 Jetson에서 다음을 실행해요.

```bash
export PD_CONFIG=$PWD/generated/HITL/configs/stage-jil.toml
```

```bash
bash generated/HITL/scripts/supervisor.sh
```

```bash
bash generated/HITL/scripts/tracker.sh
```

그다음 PC에서 가상 조종자로 이륙하고 OFFBOARD로 전환해요. 먼저 PC 터미널 하나에서 지상국 역할을 켜 두세요. QGC를 띄워 둬도 돼요. 지상국이 없으면 이륙 명령이 끝난 뒤 PX4가 "Connection to ground station lost"로 Hold → Return failsafe를 걸어요.

```bash
bash generated/SITL/scripts/pilot.sh gcs
```

```bash
bash generated/SITL/scripts/pilot.sh takeoff
```

```bash
bash generated/SITL/scripts/pilot.sh offboard
```

영상은 QGC(UDP 5600, `tracker.sh --stream-host <PC IP>`)에서 봐요. 고장 주입은 Jetson에서 실행해요. 관찰자 연결이 없으니 PX4 쪽 결과는 PC의 `pilot.sh status`나 QGC로 확인해요.

```bash
bash generated/HITL/scripts/faults.sh
```

**통과 기준**

- SITL과 같은 추적 성능
- Jetson 추론 지연 (`/health`의 `inference_ms`)
- 모든 고장 주입 시나리오 PASS

## B. Pixhawk HITL

### 하드웨어

**프롭은 반드시 제거하세요.** HITL 모드에서도 실수로 모터가 돌 수 있어요.

```
PC ──USB── Pixhawk 6C mini ──TELEM2── Jetson (UART 또는 USB-TTL)
              └── RC IN ── RC 수신기
```

### Pixhawk 설정 (QGC)

1. 기체(airframe)를 **HIL Quadcopter X**로 설정해요.
2. `configs/px4-hitl.params`의 값을 입력하고 재부팅해요 (`SYS_HITL=1`, TELEM2 MAVLink, failsafe 값).
3. RC 캘리브레이션을 하고, 모드 스위치(Position / Hold / Offboard)와 킬스위치를 배정해요.
4. QGC를 닫아요. jMAVSim이 USB를 써요.

> 참고: PX4 v1.16에서 HITL이 지원하는 시뮬레이터(jMAVSim / Gazebo Classic)는 PX4 문서에서 먼저 확인하세요.

### 실행

PC에서 jMAVSim을 띄워요. QGC는 이후 UDP로 다시 연결해도 돼요.

```bash
bash generated/HITL/scripts/jmavsim.sh /dev/ttyACM0
```

Jetson에서 실행해요. 시리얼 포트는 `configs/stage.toml`의 `[link]`에서 확인하세요.

```bash
bash generated/HITL/scripts/preflight.sh
```

```bash
bash generated/HITL/scripts/supervisor.sh
```

```bash
bash generated/HITL/scripts/mission.sh
```

그다음 조종자가 이륙하고 OFFBOARD로 전환해요. 실제 RC로 해도 되고, PC의 `bash generated/HITL/scripts/pilot.sh takeoff`, `bash generated/HITL/scripts/pilot.sh offboard`로 해도 돼요.

### 확인할 것 (통과 기준)

1. `preflight.sh`가 **GO**: 파라미터, 펜스 포함 관계, RC, GPS(시뮬)
2. 미션 비행 중 **실제 RC 모드 스위치**를 Position으로 → 감독자 즉시 `LATCHED`
3. 미션 비행 중 **스틱을 움직이면** (`COM_RC_OVERRIDE`) 조종권이 넘어오고 `LATCHED`
4. 고장 주입 (Jetson):

    ```bash
    bash generated/HITL/scripts/faults.sh
    ```

    `pilot_override`는 화면 안내에 따라 실제 RC로 해요.
5. **TELEM2 케이블을 뽑으면** PX4가 1초 안에 Hold로 전환해요 (QGC나 jMAVSim에서 확인).
6. **Jetson 전원을 뽑으면** 같은 결과가 나와요.
7. **RC 송신기를 끄면** `NAV_RCL_ACT` 동작(Return)이 실행돼요.
8. ULog를 Flight Review로 열어서 위 이벤트들이 시간순으로 보이는지 확인해요.

### 끝나면

`SYS_HITL=0`으로 되돌리고, 실제 기체 airframe과 `flight_indoor/configs/px4-indoor.params`를 적용해요.
