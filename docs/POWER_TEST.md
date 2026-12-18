# 전원 구성 비교 테스트 (APP_MODE_POWER)

같은 펌웨어로 두 가지 배터리 전원 구성을 시험하고, 모터 부하가 걸렸을 때 보드가 리셋되거나 센서·LCD 통신이 깨지는지 비교한다.
설계 결정은 `docs/DECISIONS.md` D-27~D-34에 있다.

---

## 1. 두 구성

공통 조건:
- 배터리는 2셀 리튬(공칭 7.4V, 만충 8.4V)을 쓴다.
- 모든 GND를 한 점으로 묶는다(배터리 -, L298N GND, 보드 GND, LM2596 GND).
- **JP5는 E5V 위치**에 둔다.
- USB는 로그(ST-Link 가상 COM)용으로만 쓴다.

> JP5=E5V이면 USB는 ST-Link 쪽만 살리고 타깃 MCU에는 전원을 주지 않는다.
> 그래서 타깃이 리셋돼도 PC 터미널 연결은 유지되고, 부팅 배너가 다시 찍히는 것으로 리셋을 볼 수 있다.

### 구성 1: 배터리 → L298N + 보드 VIN (병렬)
```
배터리 + ──┬── L298N +12V 단자
           └── Nucleo VIN (CN7-24)
배터리 - ──┬── L298N GND
           └── Nucleo GND (CN7-20 등)
JP5 = E5V 위치. VIN 입력은 보드 레귤레이터(LD1117 5V)를 거친다.
```
> 실제 보드에서 VIN 입력에 JP5 설정이 필요한지는 UM1724 Nucleo 전원 장(6.3)을 확인할 것.
> 보드 리비전에 따라 VIN 사용 시 JP5를 E5V에 두라고 적혀 있다.

### 구성 2: 배터리 → L298N, 보드는 LM2596 5.0V → E5V
```
배터리 + ──┬── L298N +12V 단자
           └── LM2596 IN+
LM2596 OUT+ (5.0V) ── Nucleo E5V (CN7-6)
배터리 - / L298N GND / LM2596 IN-, OUT- / Nucleo GND ── 공통
JP5 = E5V
```

### 선택: 전압 측정 분압 (권장)

VREFINT로 잰 VDD(3.3V)는 레귤레이터 두 단을 거치므로, 배터리가 상당히 떨어지기 전까지 거의 변하지 않는다(D-29).
배터리와 5V 레일을 직접 보려면 아래 분압을 단다.

| 측정 대상 | 핀 | 분압 | 최대 입력 → 핀 전압 | 설정 |
|---|---|---|---|---|
| 배터리 | PC2 (ADC1_IN12, CN7-35) | 위 20k / 아래 10k (1/3) | 8.4V → 2.80V | `POWER_VBAT_CH_EN 1` |
| 보드 5V 레일 | PC3 (ADC1_IN13, CN7-37) | 위 10k / 아래 10k (1/2) | 5.25V → 2.63V | `POWER_V5_CH_EN 1` |

- 각 ADC 핀과 GND 사이에 **100nF**를 단다. 출력 임피던스(약 6.7k, 5k)에서 480사이클 샘플링이 정확해진다.
- 5V 레일은 Nucleo의 **5V 핀(CN7-18)** 에서 잰다. 구성 1에서는 LD1117 출력이고, 구성 2에서는 E5V 입력이다.
- 분압을 달면 CubeMX ADC 랭크도 추가해야 한다(4장).
  - 랭크 순서는 Vrefint → IN12 → IN13이다.
  - 켠 채널만 넣되 순서는 유지한다.

---

## 2. 안전 주의

1. **LM2596 출력은 연결 전에 멀티미터로 5.0V에 맞춘다.**
   - 출하 상태의 출력 전압은 모듈마다 다르고, 입력 전압 그대로 나오기도 한다.
   - E5V 허용 범위는 4.75~5.25V이다.
2. **VIN에 5V를 넣지 않는다.**
   - VIN은 7~12V 입력이다. 5V를 넣으면 LD1117이 드롭아웃 상태가 되어 보드 5V가 약 3.9V 이하로 떨어진다.
3. **VIN과 E5V를 동시에 연결하지 않는다.**
   - 구성을 바꿀 때는 이전 구성의 선을 먼저 뺀다.
4. **L298N의 5V 단자(레귤레이터 출력)를 보드 5V/E5V에 연결하지 않는다.**
   - L298N의 78M05는 모터 전원과 GND를 공유해서 노이즈가 크다.
   - 이 테스트는 보드 전원을 분리해서 비교하는 것이 목적이다.
5. **켤 때는 외부 전원(배터리) 먼저, USB는 나중에 꽂는다. 끌 때는 반대 순서로 한다.**
   - E5V 모드에서 USB를 먼저 꽂으면 ST-Link가 타깃 전원 없음 상태로 잡힌다.
6. **STALL(바퀴를 잡은 상태)은 2초를 넘기지 않는다.**
   - N20 스톨 전류와 L298N 발열 때문이다. 손가락이 기어에 끼지 않게 바퀴 바깥쪽을 잡는다.
7. **바퀴는 바닥에서 띄운 상태로 시작한다.**
8. **배터리 셀당 3.3V(2셀 6.6V) 미만이면 중지하고 충전한다.**
   - 과방전은 리튬 셀을 손상시킨다. 분압 채널이 있으면 CSV `vbat_min_mv`로 확인한다.

---

## 3. 펌웨어 준비

### 3.1 CubeMX 설정 (GUI에서 수정 후 Generate)

**ADC1**
- Mode: **Vrefint Channel** 체크
  - 분압 사용 시 IN12(PC2), IN13(PC3)도 체크
- Parameter Settings:

| 항목 | 값 |
|---|---|
| Clock Prescaler | PCLK2 divided by 4 (25MHz) |
| Resolution | 12 bits |
| Data Alignment | Right |
| Scan Conversion Mode | Disabled (외부 채널을 쓰면 Enabled) |
| Continuous Conversion Mode | **Enabled** |
| Discontinuous Conversion Mode | Disabled |
| DMA Continuous Requests | **Enabled** |
| End Of Conversion Selection | EOC flag at the end of all conversions |
| External Trigger | Regular Conversion launched by software |
| Number Of Conversion | 1 (외부 채널 수만큼 추가, 최대 3) |
| Rank 1 | Channel **Vrefint**, Sampling Time **480 Cycles** |
| Rank 2 / 3 (선택) | IN12 / IN13, 480 Cycles |

**DMA Settings** (ADC1 탭)
- Add → **ADC1**, Stream **DMA2 Stream 0**
- Direction: Peripheral To Memory
- Mode: **Circular**
- Increment: Memory 켬
- Data Width: **Half Word / Half Word**
- Priority: Low

**NVIC**
- DMA2 stream0 global interrupt: **켬**, Preemption Priority **4**
- ADC1 global interrupt: **끔** (DMA 반/완료 콜백만 쓴다)

Generate 후 `stm32f4xx_hal_conf.h`에 `HAL_ADC_MODULE_ENABLED`가 켜졌는지 확인한다.
ADC를 켜지 않아도 빌드는 된다. 이 경우 부팅 로그에 `# INIT vmon FAIL`이 나오고 VDD 칸이 비어 있다.

### 3.2 모드 선택
`Core/App/app_config.h`:
```c
#define APP_MODE  APP_MODE_POWER    /* 배선·센서 테스트로 돌아가려면 APP_MODE_TEST */
#define POWER_CFG_DEFAULT 1         /* 시작 구성 번호. 실행 중에는 B1로 1<->2 전환 */
#define POWER_VBAT_CH_EN  0         /* 분압을 달았으면 1 (CubeMX 랭크와 일치) */
#define POWER_V5_CH_EN    0
```

---

## 4. 조작과 시퀀스

| 버튼 | 동작 |
|---|---|
| BTN1 | 시퀀스 시작 (대기 중) |
| BTN3 | **즉시 정지**: 듀티 0, 지금까지의 요약 출력 |
| B1 | 구성 번호 1↔2 (대기 중). 백업 레지스터에 저장되어 리셋 후에도 유지 |

런 1회는 약 26초이고, `POWER_RUNS`(기본 3)번 반복한다.

| 단계 | 내용 | 기본값 |
|---|---|---|
| STEP | 0% (1초 기준선) → 10%씩 100%까지 | 단계당 1초, 총 11초 |
| HOLD | 100% 유지 | 3초 |
| REV | -100% ↔ +100% 급반전 | 0.5초 × 6회 |
| SWAIT | 모터 정지, `# >>> STALL in 3s: GRAB BOTH WHEELS <<<` 안내, LCD `GRAB WHEELS!` | 3초 |
| STALL | **양쪽 바퀴를 잡은 채** 100% | 2초 |
| COOL | 0%. 마지막 1초 동안 엔코더가 움직이면 이상값 | 2초 |

LED 표시:
- 상태 LED: 모터 듀티가 0이 아닐 때 켜짐
- 경고 LED: 시퀀스 중 오류 카운트가 늘었거나 VDD가 기준 아래로 내려가면 켜지고, 다음 시작까지 유지
- LD2: 0.5초 깜빡임(멈추면 펌웨어가 멈춘 것)

---

## 5. 절차

1. 3장 설정 후 빌드하고 플래시한다. **바퀴를 띄운다.**
2. **구성 1**로 배선하고 2장 순서대로 전원을 켠다. 시리얼 터미널(115200)에서 로그를 파일로 저장한다.
3. 부팅 로그를 확인한다: `# RESET`, `# BOOT`, `# BOR`, `# INIT ...`.
   - B1을 눌러 `cfg=1`인지 확인한다.
4. BTN1으로 시작한다. SWAIT 안내가 나오면 양쪽 바퀴를 잡는다.
5. 3런이 끝나면 `# RESULT TOTAL cfg=1: ...` 줄을 기록한다.
6. 전원을 끄고 **구성 2**로 배선을 바꾼다.
   - LM2596 출력이 5.0V인지 다시 확인한다.
   - 전원을 켜고 B1으로 `cfg=2`를 맞춘 뒤 4~5를 반복한다.
7. 두 구성을 아래 표에 정리한다.

### 리셋이 났을 때 로그

```
# ==== Auto_Balancing_Robot POWER test ====
# RESET cause=BROWNOUT CSR=0x...
# BOOT session=continued boots=2 seq_resets=1 cfg=1
# !!! RESET DURING SEQUENCE: cfg=1 run=2 phase=STALL duty=+100% cause=BROWNOUT
# RESULT attempt cfg=1: FAIL (reset during sequence)
```

- 직전에 어느 런·단계·듀티에서 리셋됐는지는 백업 레지스터의 브레드크럼으로 찍힌다.
- `boots`와 `seq_resets`는 **전원이 완전히 꺼지면 0으로 돌아간다**. Nucleo는 VBAT가 VDD에 연결되어 있기 때문이다.
  - 전원이 완전히 꺼질 만큼 떨어졌다면 원인은 `POWER_ON`으로 나오고, 브레드크럼도 사라진다.
  - 이 경우에도 터미널에서 배너가 다시 나오고 `session=new`가 찍힌다. **시퀀스 도중 배너가 다시 나오면 무조건 FAIL**로 본다.

리셋 원인 해석:

| cause | 의미 |
|---|---|
| POWER_ON | 전원 투입. 시퀀스 중이었다면 VDD가 POR(약 1.7V) 아래까지 떨어진 것 |
| BROWNOUT | BOR 레벨 아래로 VDD가 떨어짐. BOR OFF면 거의 안 나옴 (6장) |
| PIN(NRST) | 리셋 버튼, 디버거, 또는 **NRST 라인 노이즈** |
| IWDG/WWDG | 워치독 (현재 미사용이므로 나오면 이상) |
| SOFTWARE | 소프트웨어 리셋 (HardFault 처리 등) |

---

## 6. BOR (읽기만 함, 변경은 제안)

부팅 시 `# BOR ...`로 현재 옵션 바이트 값을 출력한다. **펌웨어는 옵션 바이트를 바꾸지 않는다.**

**제안: BOR Level 3 (약 2.7V)**
- 현재 클럭은 100MHz이고 FLASH_LATENCY_3이다. 이 대기 상태는 **VDD 2.7~3.6V에서만 보장**된다(RM0383 표 6).
- 출고 기본값은 보통 BOR OFF다. 이 경우 VDD가 약 1.7V(PDR)까지 내려가야 리셋된다.
  - 그 사이 구간(1.7~2.7V)에서는 플래시를 잘못 읽어 **엉뚱한 코드가 실행될 수 있다.**
  - 깨끗한 리셋 대신 이상 동작, 모터 폭주가 생길 수 있다.
- Level 3이면 2.7V 아래에서 확실히 리셋되고, 원인도 `BROWNOUT`으로 구분된다.
- 변경 방법: STM32CubeProgrammer → 연결 → **OB(Option Bytes)** → User Configuration → `BOR_LEV` = `BOR Level 3` → Apply.
  - 되돌리기도 같은 화면에서 한다. 플래시 내용은 지워지지 않는다.

---

## 7. 측정 항목

CSV (10Hz):
```
t_ms,cfg,run,phase,duty_pct,vdd_min_mv,vdd_avg_mv,vbat_min_mv,v5_min_mv,boots,seq_resets,imu_err,lcd_err,enc_err
```

- `vdd_*`: VREFINT로 계산한 VDD.
  - 100ms 구간의 최소/평균이다. 1채널 기준으로 약 50k샘플/s, 즉 약 20µs 간격이다.
  - **20µs보다 짧은 스파이크는 놓칠 수 있다.**
- `vbat_min_mv`, `v5_min_mv`: 분압 채널. 꺼져 있으면 빈칸이다.
- `imu_err`: IMU 읽기 실패 누적.
  - 5회 연속 실패하면 I2C를 재초기화하고 `# IMU recover`를 찍는다.
- `lcd_err`: LCD 쓰기 실패 누적.
  - 실패하면 2초 후 재초기화하고 `# LCD reinit`을 찍는다.
- `enc_err`: 엔코더 이상값. 두 경우를 센다.
  - 속도가 ±25000 count/s를 넘는 경우(물리 최대 약 14000)
  - COOL 마지막 1초에 50 count 넘게 움직인 경우

요약 (`#` 줄): 런마다, 그리고 마지막에 단계별 표와 판정.
```
# ==== RUN 1/3 (cfg 1) ====
# phase     ms vdd_min vdd_avg vbat_min v5_min imu lcd enc
# STEP   11000    3291    3302        -      -   0   0   0
...
# RESULT RUN 1/3 cfg=1: PASS
```

---

## 8. 판정 기준과 근거

| 항목 | 기준 | 근거 |
|---|---|---|
| 시퀀스 중 리셋 | **0회** | 밸런싱 중 리셋은 곧 넘어짐 |
| VDD min | **≥ 3.00V** | 플래시 3WS@100MHz 보장 하한 2.7V(RM0383)에 0.3V 여유 |
| 5V 레일 min (분압 시) | **≥ 4.75V** | Nucleo E5V/5V 허용 하한(UM1724) |
| VBAT min, 구성 1 (분압 시) | **≥ 7.0V** | Nucleo VIN 입력 하한 7V (LD1117 드롭아웃 약 1.1V + 5V) |
| VBAT min, 구성 2 (분압 시) | **≥ 6.5V** | LM2596 5V 출력 유지에 약 1.5V 여유 필요 (모듈 편차 있음) |
| IMU / LCD / 엔코더 오류 | **0** | 밸런싱 200Hz 루프에서는 IMU 읽기 실패 한 번이 바로 제어 오류가 됨 |

해석 가이드:
- 오류가 STALL·REV에서만 나고 몇 회 수준이면 **전원보다 배선 노이즈**(모터선과 I2C선이 가까움, GND 루프) 가능성이 크다.
  - 모터 단자에 0.1µF 세라믹을 달고, I2C 선을 꼬거나 짧게 하고 다시 잰다.
- VDD는 그대로인데 5V 레일만 떨어지면 레귤레이터 입력 쪽 문제다(구성 1이면 배터리 처짐 → VIN 하한).
- 구성 1에서 VBAT가 7V 아래로 처지는데도 리셋이 없으면 **지금은 통과지만 여유가 없다**. 배터리가 방전되면 실패한다.

---

## 9. 결과 표

2차 시험 (2026-12-17 14:43 / 14:46, 각 3런, B1로 cfg 지정). 1차 시험(13:53, 각 1런, cfg 미지정)은 D-37에 있다.

| 항목 | 구성 1 (VIN 병렬) | 구성 2 (LM2596 → E5V) |
|---|---|---|
| 날짜 / 로그 | 2026-12-17 14:43 (`261217_14_43_X.dat`) | 2026-12-17 14:46 (`261217_14_46.dat`) |
| 배터리 시작 전압 | 미기록 | 미기록 |
| BOR 레벨 | OFF (출고값) | OFF (출고값) |
| 시퀀스 중 리셋 (원인) | 0 (부팅 원인 PIN/NRST) | 0 (부팅 원인 PIN/NRST) |
| VDD min / avg [mV] | 3295 / 3306 | 3260 / 3270 |
| VBAT min [mV] (STALL) | 측정 안 함 (분압 미장착) | 측정 안 함 (분압 미장착) |
| 5V min [mV] | 측정 안 함 | 측정 안 함 |
| IMU err / recover | 0 / 0 | 0 / 0 |
| LCD err / reinit | 0 / 0 | 0 / 0 |
| ENC err | 0 | 0 |
| 판정 | **PASS** (3/3런) | **PASS** (3/3런) |
| 메모 | STALL 6회 동안 VDD 변동 없음 | VDD가 구성 1보다 약 36mV 낮지만 시험 내내 일정(±7mV) |

단계별 VDD min [mV] (3런 합계):

| 단계 | 구성 1 | 구성 2 |
|---|---|---|
| STEP (33s) | 3295 | 3260 |
| HOLD (9s) | 3297 | 3260 |
| REV (9s) | 3297 | 3263 |
| SWAIT (9s) | 3297 | 3263 |
| STALL (6s) | 3297 | 3260 |
| COOL (6s) | 3300 | 3263 |

**결론**: 두 구성 모두 이 시험 범위(배터리 충전 상태, 최대 2초 스톨)에서는 차이가 없다. 구성 2(벅)를 채택한다(D-42). 이유는 배터리가 방전돼 7V 아래로 내려가는 상황에서 생기는 여유 때문이다.