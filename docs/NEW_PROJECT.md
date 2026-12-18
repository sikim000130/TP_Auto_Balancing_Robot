# 새 밸런싱 프로젝트 이관 가이드

이 테스트 프로젝트(`Auto_Balancing_Robot`)에서 확인한 드라이버, 설정, 측정값을 새 STM32CubeIDE 프로젝트로 옮기기 위한 문서다.
새 프로젝트의 첫 세션은 이 문서와 `CLAUDE.md`, `docs/DECISIONS.md`만 읽고 시작할 수 있어야 한다.

작성: 2026-12-17 · 기준 결정: D-01 ~ D-44

---

## 1. 프로젝트 만들기 (권장: .ioc 복사)

CubeMX 설정을 처음부터 다시 하면 TS-01처럼 빠뜨리기 쉽다. **검증이 끝난 .ioc를 복사해서 시작한다.**

1. 새 폴더를 만들고 `Auto_Balancing_Robot.ioc`를 새 이름(예: `Balance_Robot.ioc`)으로 복사한다.
2. STM32CubeIDE: **File → New → STM32 Project from an Existing STM32CubeMX Configuration File (.ioc)** → 복사한 .ioc를 선택한다.
3. CubeMX가 열리면 아래 2장 표와 다른 점이 없는지 확인하고 **Generate Code**를 실행한다.
4. ADC1(VREFINT)은 전원 테스트 전용이다. 밸런싱 앱에서 쓰지 않으면 꺼도 된다. 끄면 `vmon` 드라이버는 빌드는 되지만 측정은 하지 않는다(스텁). 배터리 감시를 나중에 하려면 남겨 둔다(PC2 분압, D-29).

## 2. CubeMX 설정 (검증 완료값)

| 항목 | 설정 | 근거 |
|---|---|---|
| 클럭 | HSE 8MHz bypass, PLLM 4 / PLLN 100 / PLLP 2 → SYSCLK 100MHz, APB1 50MHz, 타이머 클럭 100MHz | 사양 |
| 디버그 | Serial Wire (PB3은 I2C2 SDA) | 사양 |
| TIM1 | PWM CH1 PA8(왼쪽), CH2 PA9(오른쪽), PSC 4, ARR 9999 → **2kHz** (처음 적은 20kHz는 오기, D-45) | D-35, D-45 |
| TIM3 / TIM4 | Encoder TI1&TI2, ARR 65535, 입력 필터 **6** (양쪽 같게) | D-09 |
| TIM5 | PSC 99, ARR 4999 → 200Hz, 업데이트 인터럽트 켬 (밸런싱 제어 주기) | 사양, D-10 |
| I2C1 | PB8 SCL / PB9 SDA, **400kHz**, MPU-6050 | 사양 |
| I2C2 | PB10 SCL / PB3 SDA, 100kHz, LCD | 사양 |
| USART2 | PA2/PA3, 115200, **TX DMA (DMA1 Stream6, Normal)** | D-04 |
| GPIO 출력 | PA4/PB0 (왼쪽 IN1/IN2), PC1/PC0 (오른쪽 IN3/IN4), PA1 TRIG, PB5/PB4/PA5 LED | 사양 |
| GPIO 입력 | PC10/11/12 풀업 (BTN1~3), PC13 B1 (**EXTI 아님**), PA10 입력 (MPU INT 예약, 미사용) | D-07, D-08 |
| EXTI | PA0 ECHO 양쪽 엣지 (EXTI0) | D-21 |
| ADC1 (선택) | Vrefint 1랭크, 480 cycles, PCLK2/4, 연속, DMA2 Stream0 Circular Half Word | D-30 |

**NVIC 우선순위 (반드시 확인)**: SysTick **0** > TIM5 **1** > EXTI0 **2** > USART2·DMA1 Stream6 **3** > DMA2 Stream0 **4**. 생성 코드에서 `TICK_INT_PRIORITY 0U`인지 확인한다(D-10, TS-01).

## 3. 가져갈 파일

| 경로 | 가져감 | 비고 |
|---|---|---|
| `Core/Drv/*.h/.c` 전부 | **예** | motor, encoder, imu, ultrasonic, lcd, led, btn, log, sysinfo, vmon. 수정 없이 사용 |
| `Core/App/app_config.h` | **예** | 측정값(`BAL_*`, `ENC_*`)과 주기. 테스트·전원·데드밴드 전용 블록은 지워도 된다 |
| `Core/App/app.h/.c` | 참고용 | 초기화 순서, HAL 연결, 스케줄러 구조를 그대로 본떠 새로 쓴다 |
| `Core/App/test_deadband.*` | 선택 | 배터리나 기구가 바뀌어 데드밴드를 다시 잴 때 쓴다 |
| `Core/App/test_app.*`, `test_power.*` | 아니오 | 테스트 프로젝트에 남긴다 |
| `docs/` 전부 | **예** | DECISIONS, TROUBLESHOOTING, PORTFOLIO, POWER_TEST, 이 문서 |
| `CLAUDE.md` | **예 (수정)** | "현재 단계"와 앱 구조를 밸런싱 기준으로 고친다. 작업 규칙·기록 규칙은 그대로 둔다 |

결정 번호는 이어서 쓴다(새 프로젝트의 첫 결정은 **D-45**). 트러블슈팅은 **TS-07**부터 쓴다.

## 4. CubeIDE 경로 설정

프로젝트 우클릭 → Properties → C/C++ Build → Settings → **[All configurations]** → MCU/MPU GCC Compiler → Include paths에 두 경로를 추가한다.
- `../Core/Drv`
- `../Core/App`

소스 폴더는 `.cproject`가 `Core` 전체를 잡고 있으면 따로 추가할 필요가 없다. 파일을 복사한 뒤 프로젝트를 Refresh(F5)한다.

## 5. main.c에 넣을 것 (USER CODE 안에서만)

```c
/* USER CODE BEGIN Includes */
#include "app.h"

/* USER CODE BEGIN 2 */
App_Init();

/* while(1) 안, USER CODE BEGIN 3 */
App_Loop();

/* USER CODE BEGIN 4 : 콜백 -> 앱으로 전달만 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) { App_OnUartTxCplt(huart); }
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)  { App_OnUartError(huart); }
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)          { App_OnGpioExti(GPIO_Pin); }
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) { App_OnTimPeriod(htim); }  /* 새로 추가: TIM5 제어 주기 */
/* ADC를 남겼다면 HAL_ADC_ConvHalfCpltCallback / ConvCpltCallback / ErrorCallback도 (#ifdef HAL_ADC_MODULE_ENABLED) */
```
- TIM5 시작(`HAL_TIM_Base_Start_IT`)은 main.c가 아니라 앱 초기화가 끝난 뒤 `App_Init()` 안에서 한다. 센서가 준비되기 전에 제어 ISR이 돌지 않게 하기 위해서다.
- 타임베이스는 SysTick이므로 `HAL_TIM_PeriodElapsedCallback`에서 TIM5만 골라 처리하면 된다.

## 6. 드라이버 사용법 요약

| 드라이버 | 초기화 | 주요 함수 | 주의 |
|---|---|---|---|
| motor | `Motor_Init(id, &motor_hw_t{htim, channel, in_a, in_b})` | `Motor_SetDuty(id, -1..+1)`, `Motor_StopAll()` | 듀티 0 = 코스팅 |
| encoder | `Encoder_Init(id, &htim3/4)` | `Encoder_Update(now)` (≤20ms마다), `Encoder_GetCount`, `Encoder_GetSpeed` [count/s] | 1바퀴 = 2,800 count |
| imu | `Imu_Init(&imu_hw_t{hi2c, scl, sda}, 0x68)` | `Imu_Read`, `Imu_PitchAccelDeg`, `Imu_PitchRateDps`, `Imu_CalibrateGyro`, `Imu_Recover` | 시작 시 버스 복구 자동. `Imu_Recover`는 약 120ms 블로킹이므로 ISR 금지 |
| lcd | `Lcd_Init(&hi2c2)` | `Lcd_Print(row, text)`, `Lcd_Service(n)` (10ms마다) | 0x27/0x3F 자동 탐지 |
| log | `Log_Init(&huart2)` | `Log_Printf` | **ISR(우선순위 1)에서 부르지 말 것**: BASEPRI 잠금이 우선순위 3 이하만 막는다(D-13) |
| btn | `Btn_Init(id, port, pin, active_low, 30)` | `Btn_Update(now)` (5ms), `Btn_Pressed`, `Btn_IsDown` | |
| ultrasonic | `Us_Init(trig, echo)` | `Us_Trigger`, `Us_GetLast(&echo_us)` (다음 트리거 직전에 수거) | ECHO EXTI는 `Us_EchoIsr()`로 전달 |
| sysinfo | - | `Sys_ReadResetCause`, 백업 레지스터, `Sys_GetBorLevelRaw` | 리셋 원인은 부팅 직후 한 번만 읽는다 |

## 7. 측정값과 부호 (현재 상태)

| 항목 | 값 | 근거 |
|---|---|---|
| 엔코더 | PPR 7 확정, 바퀴 1회전 2,800 count (10회전 = 27,810) | D-44 |
| 데드밴드 유지(운동) | L+ 16, L- 17, R+ 16, R- 16 % | D-40 |
| 데드밴드 출발(정지 마찰) | L+ 24, L- 32, R+ 31, R- 23 % (중앙값, 범위 20~32) | D-40 |
| 속도-듀티 기울기 | 142~187 count/s per % (좌우·방향 차 최대 약 30%) | D-40 |
| 측정 배터리 전압 | 7.76V | D-40 |
| 모터 INVERT | 왼쪽 0, 오른쪽 0 (듀티 +에서 둘 다 앞으로, 확인 완료) | D-41 |
| 엔코더 INVERT | 왼쪽 0, **오른쪽 1** (보드 확인 완료) | D-41 |
| IMU 장착 축 | **미정**. 코드 기본값은 수평(+Z 위, +X 앞)인데, 테스트 때 센서는 +X가 위였다. 차체에 고정한 뒤 `k_up`/`k_fwd`를 정한다 | D-20 |
| 균형 각도 θ0 | **미정** (차체에서 측정) | - |
| IMU 칩 | WHO_AM_I = 0x72 (호환 칩, 동작 정상) | D-24 |
| 전원 | 배터리 → LM2596 5.0V → E5V (JP5=E5V), 배터리 → L298N | D-42 |
| BOR | OFF 유지, **해결 필요 사항** (Level 3 권장, CubeProgrammer로 변경) | D-33 |

## 8. 밸런싱 앱 시작 전 체크리스트

1. [ ] .ioc 복사 후 2장 표와 NVIC 우선순위를 확인했다.
2. [ ] 테스트 모드와 같은 방법으로 버튼, LED, LCD, 엔코더 부호(손으로 앞으로 굴리면 둘 다 +)를 다시 확인했다.
3. [ ] IMU를 차체에 고정하고 `k_up`/`k_fwd`를 맞췄다. 앞으로 기울이면 피치 +.
4. [ ] 균형 각도 θ0를 쟀다(똑바로 세웠을 때의 가속도 피치).
5. [ ] TIM5 ISR 안에서 로그를 찍지 않는다. 결과는 스냅샷 구조체로 넘기고 메인 루프에서 출력한다.
6. [ ] 기울기 40° 초과 또는 IMU 연속 실패 시 **ISR에서 즉시 모터 0**. 복구(`Imu_Recover`)는 메인 루프에서 한다(D-36).
7. [ ] 데드밴드 보상: `duty = sign(u)·(DB + (1−DB)·|u|)`, DB = `BAL_DB_*_PCT`(바퀴·방향별).
8. [ ] USB를 뺀 배터리 단독 전원으로 한 번 부팅해 본다(D-42 한계 항목).
9. [ ] 보드 뒷면 절연(볼트 단락 2회: D-26, D-35).
10. [ ] BOR 레벨: 현재 OFF 유지(보류). 해결 필요 사항이다(D-33).

## 9. 새 프로젝트에서 할 일 (계획, 순서대로)

1. 상보 필터 (`attitude.c`): τ = 0.5s, dt = 5ms → α ≈ 0.990. 필터 전후 로그(100Hz)로 포트폴리오 그래프를 만든다.
2. 제어 주기 실측: TIM5 ISR 간격과 실행 시간을 DWT로 재서 1초마다 min/avg/max를 출력한다.
3. `balance_app.c` 상태 머신: IDLE → READY(±5°, 1초) → RUN(PD) → FALLEN / FAULT.
4. 실행 중 게인 조절: B1 항목 선택(Kp → Kd → θ0), BTN1 +, BTN2 −, BTN3 시작/정지. LCD에 표시하고, 백업 레지스터에 저장해 리셋 뒤에도 유지한다.
5. 속도(위치) 루프: 엔코더로 바퀴 속도를 피드백하고 좌우 차이를 보정한다(D-35, D-40의 기울기 차이).

## 10. 남은 위험과 열린 항목

| 항목 | 상태 | 대응 |
|---|---|---|
| IMU I2C 락업 (TS-05) | 1회 발생 후 재현 안 됨. 복구 코드 구현 완료 (D-43) | 실제 발생 시 `BusFix`와 `IMU recover (bus n)` 로그를 남긴다 |
| 좌우 모터 기울기 차 (약 30%) | 허용, 보정 예정 | 속도 루프 / 바퀴별 이득 |
| 정지 마찰 (출발 20~32%) | 측정 완료 | 필요하면 속도 0일 때만 KICK |
| 배터리 방전 시 데드밴드 변화 | 미측정 | 배터리 감시(PC2 분압)를 넣으면 듀티를 전압으로 보정할 수 있다 |
| BOR OFF (해결 필요) | 보류 | VDD가 1.7~2.7V에 머물면 리셋 없이 오작동할 수 있다. CubeProgrammer로 Level 3 (D-33) |
| IMU 400kHz 노이즈 내성 | 미확인 | 문제가 생기면 100kHz로 낮추는 것을 검토한다 (사양 변경이므로 결정 필요) |
