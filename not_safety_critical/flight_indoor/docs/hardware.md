# 하드웨어 통합 (실내 비행 전 마지막 4가지)

[← flight_indoor README](../README.md) · [체크리스트](checklist.md)

**현재 구성**

```
3S LiPo 5000mAh ─XT60─ PM02 ─┬─ Pixhawk 6C mini POWER1   (전원 + 전압/전류 감지)
                             └─ PDB-HEX ─┬─ ESC x4
                                         └─ Vx (BEC, 12V 점퍼) ─▶ Jetson Orin Nano DC 잭 (9–19V)
SBUS 수신기 ─▶ Pixhawk RC IN
Pixhawk TELEM2 ─UART─ Jetson
USB 카메라 2대 ─▶ Jetson
```

Pixhawk는 PM02에서, Jetson은 PDB-HEX BEC에서 전원을 받아요. **두 레귤레이터가 서로 달라서**, Jetson 쪽 문제가 생겨도 Pixhawk 전원은 유지돼요.

**모든 작업은 프롭을 뺀 상태로** 해요.

---

## 1. RC 수신기 ↔ Pixhawk 6C mini

**SBUS 수신기 → Pixhawk RC IN 포트.** RC IN 포트가 수신기에 5V 전원도 주기 때문에 선 하나로 끝나고, PX4가 SBUS를 자동으로 인식해요.

- [ ] 수신기의 **SBUS 출력 핀**에 연결했는지 확인 (PWM 채널 핀이 아니라)
- [ ] 송신기와 수신기 바인딩
- [ ] QGC Radio 캘리브레이션
- [ ] 모드 스위치 배정: Position / Hold / **Offboard**
- [ ] 킬스위치 배정 (`RC_MAP_KILL_SW`)
- [ ] **수신기 failsafe 설정**: "No pulses"(출력 중단)로 하거나, SBUS failsafe 플래그를 보내는 모드로 해요
    - **절대 쓰면 안 되는 모드**: 신호가 끊겼을 때 미리 정한 스틱 값(custom/preset)을 정상 신호처럼 내보내는 모드. 이러면 PX4가 RC 상실을 모르고 L1이 사라져요.
- [ ] **최종 판정**: 송신기를 껐을 때 QGC에 RC 상실 경고가 뜨는지 확인. 설정 이름보다 이 시험 결과를 믿어요.
- [ ] 확인 (Jetson):

    ```bash
    bash generated/flight_indoor/scripts/preflight.sh
    ```

    `RC receiver` 줄이 OK인지 봐요.

## 2. PDB-HEX ↔ Jetson 전원

### BEC 출력 전압 고르기

PDB-HEX의 BEC는 강압 전용이에요. 그래서 출력 전압이 배터리 전압을 넘을 수 없어요. 3S 배터리 전압은 12.6V(만충) → 11.1V(평균) → 약 9.9V(거의 다 씀)이고, 모터를 세게 돌리면 순간적으로 더 떨어져요.

Jetson Orin Nano devkit의 DC 입력 범위는 **9–19V, 최대 5A**예요.

| 점퍼 | 3S에서 실제 출력 | 판단 |
|---|---|---|
| 9V (연속 4A) | 9V 고정. 배터리 후반에는 9V 아래로 떨어짐 | **쓰지 않아요.** Jetson 최소 전압과 똑같아서, BEC 오차나 선의 전압 강하가 조금만 있어도 만충 배터리에서도 9V 아래로 내려가요 |
| **12V (연속 4A)** | 12V를 못 만들고 "배터리 전압 − 약간"이 나옴 | **이걸 써요.** 대부분의 구간에서 9V보다 1–3V 높게 나와요. 배터리 후반에만 9V에 가까워지는데, 그 전에 PX4가 복귀시켜요 |

- 12V 점퍼를 3S에 쓰면 레귤레이터가 안정화를 못 하는 상태로 동작해요. 그래서 아래 벤치 시험에서 **Vx가 출렁이지 않는지**도 같이 확인해요.
- 출력이 불안정하면 계획 B로 가요: 별도 승강압 레귤레이터(출력 12V 고정, 40W 이상)를 써요.
- 전류는 문제없어요. 15W 모드 + 카메라 2대면 약 10–11V에서 2–2.5A라서, BEC 연속 4A와 Jetson 최대 5A 안에 들어가요.

### 벤치 시험 (납땜 직후, 기체에 올리기 전)

가변 전원 장치를 PDB 배터리 패드에 연결해요. ESC나 모터는 없어도 돼요.

1. Vx 출력을 멀티미터로 측정해요. 점퍼를 바꿨으면 Jetson을 꽂기 전에 먼저 측정해요.
2. **극성 확인**: 플러그 중앙이 +인지 확인해요. 잭은 보통 5.5×2.5mm인데, 실제 플러그에 맞춰 확인하세요.
3. Jetson을 15W 모드로 놓고, YOLO 추적기와 카메라 2대를 실행해서 부하를 걸어요.
4. 입력 전압을 12.6V에서 0.2V씩 내리면서 아래 표를 채워요.
5. Jetson에 저전압 경고, 성능 제한, 재부팅이 생기는지 `sudo tegrastats`와 `sudo dmesg -w`로 지켜봐요.

| 입력 V | V/셀 | Vx (V) | Jetson 상태 |
|---|---|---|---|
| 12.6 | 4.20 | | |
| 11.1 | 3.70 | | |
| 10.5 | 3.50 | | |
| 10.0 | 3.33 | | |
| … | | | |

표에서 Jetson이 **처음으로 불안정해진 입력 전압을 V_fail**이라고 부를게요.

### 일찍 RTL 하게 만드는 규칙

params 파일에는 `BAT_LOW_THR 0.40 / BAT_CRIT_THR 0.30 / BAT_EMERGEN_THR 0.15`를 이미 넣어뒀어요. 그리고 비행 중에 아래를 확인해요.

- [ ] **Critical(복귀 시작)이 V_fail보다 셀당 0.3V 이상 높은 곳에서 걸리는지 확인**
    - 첫 호버 ULog에서 배터리 % 와 전압 기록을 보면 돼요.
    - 부족하면 `BAT_CRIT_THR`를 올려요.
- [ ] 모터 부하로 순간 전압이 떨어질 때도 V_fail 아래로 내려가지 않는지 확인
    - ULog에서 급상승 구간의 최저 전압을 봐요.
- [ ] `COM_FLT_TIME_MAX`도 짧게 잡아요. 잔량 추정이 틀려도 시간 상한은 틀리지 않아요.

감독자도 배터리 50%(`min_battery_pct`)에서 추적을 멈추고 조종권을 넘겨요. PX4의 Low 경고(40%)보다 먼저예요.

### 납땜

- [ ] Vx와 G 패드에 20AWG 선 → DC 플러그. 수축튜브로 마감하고, 잡아당겨도 빠지지 않게 고정해요.
- [ ] 선은 GPS/나침반에서 멀리 두고 꼬아서 정리해요.

### Jetson 전력 모드 15W 고정

```bash
sudo nvpmodel -q
```

```bash
grep -n "POWER_MODEL" /etc/nvpmodel.conf
```

```bash
sudo nvpmodel -m <15W 모드 번호>
```

- 모드 번호는 JetPack과 기판(Super 여부)마다 달라서 `/etc/nvpmodel.conf`에서 확인해요.
- `nvpmodel` 설정은 재부팅 후에도 유지되지만, 재부팅한 뒤 `nvpmodel -q`로 한 번 더 확인하세요.

## 3. Jetson ↔ Pixhawk 통신선 (TELEM2)

TELEM2 커넥터는 JST-GH 6핀이에요: 1 VCC(5V) · 2 TX · 3 RX · 4 CTS · 5 RTS · 6 GND.

| Pixhawk TELEM2 | Jetson 40핀 헤더 (UART) |
|---|---|
| 2 TX | 10 RX |
| 3 RX | 8 TX |
| 6 GND | 6 GND |
| 1 VCC (5V) | **연결하지 않음**. Jetson 핀에 5V가 들어가면 망가져요 |
| 4, 5 (흐름 제어) | 연결하지 않음 |

- 신호 전압은 둘 다 3.3V라서 직결해도 돼요.
- 대안: 3.3V USB-TTL 어댑터를 쓰면 `/dev/ttyUSB0`이 돼요. 커넥터가 튼튼해서 진동에 강해요.

### 케이블 납땜 (JST-GH 6핀 케이블 + 점퍼선)

1. **핀 번호를 멀티미터로 확인해요. 선 색깔은 믿지 마세요.**
    - Pixhawk 전원을 켠 상태로 케이블을 TELEM2에 꽂아요.
    - 멀티미터로 각 선과 6번(GND) 사이 전압을 재요. **약 5V가 나오는 선이 1번(VCC)**이에요.
    - 커넥터 방향을 기준으로 2번(TX)과 3번(RX)을 표시해요. 매직이나 마스킹 테이프로 적어두세요.
2. Pixhawk에서 케이블을 뽑은 뒤 반대쪽 끝을 잘라요.
3. **2번(TX), 3번(RX), 6번(GND)** 세 선에만 암 점퍼선(Dupont)을 납땜하고, 이음매마다 수축튜브를 씌워요.
4. **1번(VCC 5V), 4번, 5번 선은 끝을 하나씩 따로 수축튜브로 막아요.**
    - 그냥 잘라두면 5V 선 끝이 Jetson 핀이나 금속에 닿을 수 있어요.
    - 가장 확실한 방법은 1번 선을 커넥터 근처에서 짧게 잘라내는 거예요.
5. 점퍼선 끝에 Jetson 쪽 이름표를 붙여요 (`→ pin10 RX`, `→ pin8 TX`, `→ pin6 GND`).
6. **도통 검사**: 멀티미터로 JST 커넥터의 각 핀과 해당 점퍼 끝이 연결됐는지, 이웃한 선끼리 붙지 않았는지 확인해요.
7. **연결**: TX와 RX는 서로 엇갈려요.
    - Pixhawk 2번(TX) → Jetson 10번(RX)
    - Pixhawk 3번(RX) → Jetson 8번(TX)
    - Pixhawk 6번(GND) → Jetson 6번(GND)
8. **진동 대책**: 점퍼선은 비행 진동에 빠지기 쉬워요.
    - 2×3 하우징으로 묶거나 핫글루로 고정해요.
    - 케이블은 프레임에 타이로 묶어서 커넥터에 힘이 걸리지 않게 해요.
- [ ] Jetson에서 장치 이름 확인:

    ```bash
    ls -l /dev/ttyTHS* /dev/ttyUSB*
    ```

    확인한 이름을 `configs/stage.toml`의 `[link].connection`에 써요.
- [ ] 시리얼 권한: `dialout` 그룹. `common/scripts/setup_jetson.sh`가 확인해줘요.
- [ ] Pixhawk 설정: `MAV_1_CONFIG=102`, `MAV_1_MODE=2`, `SER_TEL2_BAUD=921600`, `UXRCE_DDS_CFG=0` → 재부팅
- [ ] 확인:

    ```bash
    bash generated/flight_indoor/scripts/preflight.sh
    ```

    `PX4 heartbeat` OK가 나오고 파라미터 목록이 읽히면 링크가 정상이에요.

## 4. Jetson과 카메라 2대 장착

- [ ] **무게중심**: Jetson은 방열판 포함 수백 g이에요. 무게중심이 프레임 중앙에 오게 배치하고, 배터리 위치로 미세 조정해요.
- [ ] **진동**: Jetson은 고무 스탠드오프나 방진 패드 위에 올려요. 하방 카메라는 단단하게 고정해서 흔들리는 영상이 나오지 않게 해요.
- [ ] **냉각**: Jetson 팬의 공기 흐름을 막지 않고, 프롭 바람이 닿는 곳에 둬요.
- [ ] **GPS 간섭**: USB 3.0 포트와 케이블은 GPS 대역에 잡음을 내는 것으로 알려져 있어요.
    - 실외에서는 카메라를 **USB 2.0 포트**에 꽂거나 차폐 케이블을 쓰고, GPS 마스트에서 최대한 멀리 둬요.
    - 장착 후 실외에서 위성 수와 잡음 수준을 QGC로 비교해요.
- [ ] **카메라 경로 고정**: `/dev/video0`, `/dev/video1` 번호는 재부팅하면 **서로 바뀔 수 있어요.** 하방과 전방이 바뀌면 추적기가 엉뚱한 영상으로 명령을 만들어요.

    ```bash
    ls -l /dev/v4l/by-id/
    ```

    여기 나온 고정 경로를 `stage.toml`의 `down_source`와 `front_source`에 써요.
- [ ] **하방 카메라 방향**: 화면 위쪽이 기체 앞쪽이 되도록 달아요. 못 맞추면 `rotation_deg`와 `flip`으로 보정하고, 6단계 섀도 모드에서 반드시 확인해요.
- [ ] **화각**: 실제 렌즈의 수평 화각(라디안)을 `hfov_rad`에 써요. 이 값이 틀리면 이동 속도 계산이 틀려져요.
- [ ] 장착 후 **나침반 재캘리브레이션**. 전선과 Jetson이 늘어나서 자기장 환경이 바뀌었어요.

---

4가지가 끝나면 [체크리스트 3단계(실내 호버링)](checklist.md#3-실내-호버링-0단계-기체-점검-포함)로 넘어가요.
