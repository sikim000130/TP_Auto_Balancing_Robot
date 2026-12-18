# TP_Auto_Balancing_Robot — STM32 NUCLEO-F411RE 셀프 밸런싱 로봇 (밸런싱 앱)

STM32CubeIDE 프로젝트. 시험 프로젝트 `Auto_Balancing_Robot`(D-01~D-44)에서 드라이버를 그대로 가져왔다(이관: `docs/NEW_PROJECT.md`).
현재 단계: **밸런싱 1차 구현 완료 (D-48, θ0 = 0, 기본 게인, 보드 시험 전)**. 다음: 모터 점검(MTEST) → IMU 축 확인(`# ATT g=`) → 게인 튜닝.
밸런싱 작업 순서: ① 이관·뼈대 → ② `attitude.c` 상보 필터 + DWT 주기 실측 → ③ `bal_ctrl.c` PD + 데드밴드 보상 → ④ `balance_app.c` 상태 머신·안전 정지 → ⑤ 속도 루프·좌우 보정.
**현재 하드웨어 (D-47)**: 엔코더 모터 2 + L298N + MPU-6050 + 버튼 1개(BTN1 PC10, 보드 B1도 같은 기능). LCD·초음파 미연결(`APP_USE_LCD 0`). 게인 시작값은 `app_config.h`, 실행 중 조정은 UART 명령(`kp 0.3`, `get` 등, D-54). 상태 확인은 UART 로그와 LED.

## 작업 규칙
- 코드 작성 전에 `TP_Auto_Balancing_Robot.ioc`와 `Core/Src/main.c`를 읽고, 아래 핀맵·타이머·클럭 사양과 다른 점이 있으면 먼저 알린다.
- CubeMX 생성 파일(`main.c`, `stm32f4xx_it.c`, `stm32f4xx_hal_msp.c`, `main.h` 등)은 `/* USER CODE BEGIN ... */` ~ `/* USER CODE END ... */` 안에서만 수정한다.
- `main.c`에는 `App_Init()` / `App_Loop()` 호출과 HAL 콜백 연결(콜백 → 앱/드라이버 함수로 전달)만 넣는다. 로직은 넣지 않는다.
- 한 번에 다 만들지 않고 모듈 하나씩 만든다. 파일 수정 전에 계획을 먼저 보여 주고, 무엇을 왜 그렇게 했는지 짧게 설명한다.
- 새 폴더를 만들면 CubeIDE에 추가해야 할 include 경로·소스 폴더 설정을 정확히 알린다.
- 모든 설계 결정은 `docs/DECISIONS.md`에 기록한다. 작은 결정도 포함한다 (버퍼 크기, 상수값, 방식 선택, 사양과 다르게 간 이유 등).
  - 형식: 번호(D-xx) · 날짜 · 상태(확정/제안/대체됨) · 결정 · 이유 · 검토한 대안 · 영향
  - 결정을 바꿀 때는 기존 항목을 지우지 않고 `대체됨 → D-yy`로 표시하고 새 항목을 추가한다.
  - 모듈을 하나 끝낼 때마다 그 모듈에서 내린 결정을 같은 턴에 기록한다.
- **모든 기록은 포트폴리오에 쓸 수 있게 남긴다** (사용자 요청).
  - 트러블슈팅은 `docs/TROUBLESHOOTING.md`에 TS-xx로 **같은 턴에** 기록한다. 형식: 증상(측정값·조건) → 가설과 검증 표(**틀린 가설도 남김**) → 원인 → 해결(전후 데이터) → 배운 점 → 포트폴리오 한 줄.
  - 이정표(모듈 완성, 시험 완료, 문제 해결)마다 `docs/PORTFOLIO.md`를 갱신한다(설계 하이라이트, 트러블슈팅 요약, 수치).
  - 측정값, 로그, 수치는 요약하지 말고 표로 남긴다.

## 폴더 구조
- `Core/Drv/` — 하드웨어 드라이버. 모듈마다 `.h/.c` 한 쌍: motor, encoder, imu, ultrasonic, lcd, led, btn, log, sysinfo, vmon.
  - HAL 핸들은 `Xxx_Init()`에서 인자로 받는다 (extern 전역 핸들 직접 참조 금지).
  - 앱 로직(모드, 버튼 해석, 표시 형식 등)은 넣지 않는다.
  - 배선 방향 보정은 드라이버 안의 `*_INVERT` 상수 하나로만 한다.
- `Core/App/` — 앱 코드.
  - `app.h/.c`: 초기화, `HAL_GetTick()` 기반 논블로킹 메인 루프 스케줄, HAL 콜백 라우팅, TIM5 시작(App_Init 맨 끝).
  - `app_config.h`: 주기·한계값·측정값(`BAL_*`)·부호 규칙·공용 타입(`app_hw_status_t`).
  - `attitude.c`(상보 필터), `bal_ctrl.c`(PD·데드밴드 보상, HAL 없는 순수 계산), `balance_app.c`(상태 머신·ISR 본체·버튼·LED·로그, D-48), `tune.c`(UART 게인 명령, D-54).
  - 테스트 앱(test_app/test_power/test_deadband)은 원본 프로젝트에만 있다. 데드밴드 재측정은 원본에서 한다.
- **실행 문맥 규칙 (D-46)**: `Imu_Read`·`Encoder_Update`·`Motor_SetDuty`는 TIM5 ISR에서만, 로그·LCD·버튼·`Imu_Recover`는 메인 루프에서만.

## 하드웨어 사양
- SYSCLK 100MHz (HSE 8MHz bypass, PLLM 4 / PLLN 100 / PLLP 2), APB1 50MHz, 타이머 클럭 100MHz.
- 모터: CH-N20-3 100:1 엔코더 모터 x2, L298N (ENA/ENB에 PWM, 5V 점퍼 유지), 7.4V 2셀. GND 공통.
- 보드 전원: 배터리 → LM2596 5.0V → Nucleo E5V (JP5=E5V), 배터리는 L298N에도 직접 연결 (D-42).
- 엔코더 PPR 7 확정 (바퀴 10회전 = 27,810 count, D-44). 바퀴 1회전 = 2,800 count.

| 기능 | 핀 | 설정 |
|---|---|---|
| 왼쪽 모터 PWM | PA8 | TIM1_CH1 |
| 오른쪽 모터 PWM | PA9 | TIM1_CH2 |
| 왼쪽 IN1 / IN2 | PA4 / PB0 | GPIO 출력 |
| 오른쪽 IN3 / IN4 | PC1 / PC0 | GPIO 출력 |
| 왼쪽 엔코더 A/B | PA6 / PA7 | TIM3 Encoder TI1&TI2, ARR 65535 |
| 오른쪽 엔코더 A/B | PB6 / PB7 | TIM4 Encoder TI1&TI2, ARR 65535 |
| MPU-6050 (0x68) | PB8 SCL / PB9 SDA | I2C1 400kHz, INT PA10 예약(미사용) |
| LCD 16x2 PCF8574 (0x27/0x3F 자동 탐지) | PB10 SCL / PB3 SDA | I2C2 100kHz |
| HC-SR04 TRIG / ECHO | PA1 / PA0 | GPIO 출력 / EXTI0 양쪽 엣지, DWT로 펄스 폭 측정 |
| LED 상태 / 경고 / LD2 | PB5 / PB4 / PA5 | GPIO 출력 |
| BTN1 / BTN2 / BTN3 / B1 | PC10 / PC11 / PC12 / PC13 | 입력 풀업, 누르면 GND (B1은 보드 풀업) |
| 로그 UART | PA2 TX / PA3 RX | USART2 115200, TX DMA |
| 디버그 | PA13 / PA14 | Serial Wire (PB3은 I2C2) |

## 타이머 / 인터럽트
- TIM1: PSC 4, ARR 9999 → **2kHz** PWM (의도된 값, D-45. 데드밴드 D-40도 2kHz 기준)
- TIM5: PSC 99, ARR 4999 → 200Hz (밸런싱 제어 주기, 업데이트 인터럽트)
- 우선순위: SysTick 0 > TIM5 1 > EXTI0 2 > USART2/DMA1 Stream6 3 > DMA2 Stream0(ADC) 4. 버튼은 폴링.

## 부호 규칙
- 피치 +: 앞으로 기울어짐 / 모터 듀티 +: 앞으로 (-1.0 ~ +1.0) / 엔코더 +: 앞으로 굴러감

## 테스트 앱 요구사항 (원본 프로젝트 기록, 이 프로젝트에는 없음)
1. 모터: BTN1 +5%, BTN2 -5%, BTN3 정지+엔코더 0, B1 대상 바퀴 양쪽→왼쪽→오른쪽 (데드밴드 탐색)
2. 엔코더: 누적 카운트, 속도(count/s)
3. IMU: 원시 가속도·자이로, 가속도 기반 피치, 자이로 영점 보정
4. 초음파: 거리(cm), 70ms 간격
5. LCD 5Hz: 1줄 듀티·대상 바퀴, 2줄 피치·거리
6. LED: 상태=모터 회전 중, 경고=20cm 이내, LD2=0.5초 깜빡임
7. UART 10Hz CSV 로그
- 버튼 30ms 디바운스. 각 모듈 Init 실패 시 UART로 실패 모듈(I2C 응답 여부 포함) 출력.
- 전원 부하 테스트 모드(`APP_MODE_POWER`, `test_power.c`, ADC1 VREFINT, `sysinfo`/`vmon` 드라이버): 절차는 `docs/POWER_TEST.md`, 결정은 D-27~D-34.

## 밸런싱 앱(`balance_app.c`) 작성 시 반드시 먼저 적용할 것
밸런싱 앱 작업을 시작하면 아래 항목을 먼저 확인하고 적용한다. 자세한 내용은 `docs/DECISIONS.md`의 해당 항목에 있다.
1. **IMU I2C 버스 락업 복구 (D-36)** — 가장 먼저. **imu.c에 구현 완료 (D-43)**: 새 프로젝트로 imu.c/h를 가져가고, 아래 운용 규칙만 앱에서 지킨다.
   - `Imu_Init()` 시작 시, 그리고 `Imu_Recover()`에서 SCL 9클럭 + STOP + `I2C_CR1_SWRST` 버스 복구를 실행한다.
   - `Imu_Init()`은 SCL/SDA 핀을 인자로 받는다(D-14).
   - 연속 실패하면 모터를 즉시 정지하고, 복구는 ISR이 아니라 메인 루프에서 한다.
2. **모터 좌우 차이 (D-35)**
   - 같은 듀티에서도 좌우 출력이 다르다(60%에서 1.54V / 0.65V).
   - 엔코더 기반 바퀴별 보정(데드밴드, 이득, 좌우 속도 차이 피드백)을 넣는다.
   - 필요하면 slow decay 구동 또는 PWM 주파수 낮추기를 검토한다(배선이나 CubeMX 변경이 필요하므로 사용자 확인).
3. **데드밴드 (D-40 측정값, Vbat 7.76V)**: 유지(운동) 16~17%, 출발(정지 마찰) 20~32%. `duty = sign(u)·(DB + (1−DB)·|u|)`에 바퀴·방향별 `BAL_DB_*_PCT`(유지값)를 쓰는 것을 제안. 처음 추정한 40~50%는 틀린 값이다.
6. **오른쪽 엔코더 부호 (D-41, 해결)**: 바퀴는 정상이고 오른쪽 엔코더만 반대여서 `ENC_RIGHT_INVERT = 1`로 고쳤다. 밸런싱 시작 전 테스트 모드에서 양쪽 엔코더가 앞으로 굴릴 때 +인지 한 번 더 확인한다.
4. **BOR (D-33) — 해결 필요 사항**: 사용자가 OFF 유지(보류)로 결정했다. Level 3 변경은 사용자가 CubeProgrammer로 한다. 펌웨어는 옵션 바이트를 바꾸지 않는다.
5. **보드 뒷면 절연 확인**: 볼트 단락으로 PC10~12 오동작(D-26)과 PA8 손상(D-35)을 겪었다.
