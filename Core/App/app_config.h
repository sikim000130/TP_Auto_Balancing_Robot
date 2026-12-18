/**
 * @file    app_config.h
 * @brief   밸런싱 앱 공용 설정: 주기, 한계값, 측정값, 부호 규칙, 공용 타입.
 *
 * 드라이버(Core/Drv)는 이 파일을 include하지 않는다. (의존 방향: App -> Drv, D-11)
 * 배선 방향 보정(*_INVERT)은 각 드라이버 .c 파일 상단에 있다 (D-12).
 *
 * 부호 규칙 (모든 모듈 공통)
 *   - 피치   + : 로봇이 앞으로 기울어짐
 *   - 듀티   + : 바퀴가 로봇을 앞으로 보냄 (-1.0 ~ +1.0)
 *   - 엔코더 + : 바퀴가 앞으로 굴러감
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* ---------- 연결된 장치 (D-47) ----------
 * 현재 차체: 엔코더 모터 2 + L298N + MPU-6050 + 버튼 1개. LCD·초음파는 연결하지 않음.
 * LCD를 연결하면 1로 바꾼다. 0이면 Lcd_Init도 부르지 않는다 (빈 I2C2 버스 스캔으로 부팅이 수 초 멈추는 것 방지).
 * 버튼: 외부 버튼은 BTN1(PC10)에 연결. 보드 B1(PC13)도 같은 기능 (시작/정지).
 */
#ifndef APP_USE_LCD
#define APP_USE_LCD          0
#endif

/* ---------- 공용 타입 ---------- */
/** 모듈 초기화 결과. app.c가 채우고 앱 모듈이 읽는다. */
typedef struct {
    bool led, log, btn, motor, enc, imu, lcd;
    int8_t imu_bus;   /* 부팅 시 IMU 버스 복구 결과 (IMU_BUS_*, D-43) */
} app_hw_status_t;

/* ---------- 제어 주기 (TIM5, CubeMX: PSC 99 / ARR 4999) ---------- */
#define CTRL_HZ              200u
#define CTRL_DT_S            (1.0f / (float)CTRL_HZ)   /* 5ms */

/* ---------- 메인 루프 스케줄 주기 [ms] ---------- */
#define PERIOD_BTN_MS        5u     /* 버튼 샘플링 */
#define BTN_DEBOUNCE_MS      30u
#define PERIOD_LCD_MS        200u   /* LCD 내용 갱신 5Hz */
#define PERIOD_LCD_SVC_MS    10u    /* LCD diff 전송 (D-22) */
#define LCD_CHARS_PER_CALL   8u     /* Lcd_Service 1회 최대 글자 수 (약 4ms) */
#define PERIOD_STAT_MS       1000u  /* 상태 로그 1Hz */
#define PERIOD_LD2_MS        250u   /* 하트비트 0.5s 주기 */

/* ---------- 초기화 ---------- */
#define GYRO_CAL_SAMPLES     500u   /* 자이로 영점 보정 샘플 수 (약 0.75s, D-20) */

/* ---------- 엔코더 환산 (D-44) ---------- */
#define ENC_PPR              7u     /* 확정: 바퀴 10회전 = 27,810 count */
#define ENC_GEAR_RATIO       100u   /* CH-N20-3 100:1 */
#define ENC_QUAD             4u     /* TI1&TI2 4체배 */
#define ENC_COUNTS_PER_REV   (ENC_PPR * ENC_GEAR_RATIO * ENC_QUAD)  /* 2,800 */

/* ---------- 데드밴드 측정 결과 (D-40, Vbat 7.76V, 바퀴 띄움, TIM1 2kHz, D-45) ----------
 * HOLD = 계속 도는 최저 듀티 (5회 중앙값). 보상식 duty = sign(u)·(DB + (1−DB)·|u|)의 DB 후보 (D-40 제안).
 * KICK = 정지 상태에서 출발하는 듀티 (5회 중앙값, 20~32%로 편차 큼).
 */
#define BAL_DB_L_FWD_PCT       16
#define BAL_DB_L_REV_PCT       17
#define BAL_DB_R_FWD_PCT       16
#define BAL_DB_R_REV_PCT       16
#define BAL_KICK_L_FWD_PCT     24
#define BAL_KICK_L_REV_PCT     32
#define BAL_KICK_R_FWD_PCT     31
#define BAL_KICK_R_REV_PCT     23
#define BAL_DB_MEAS_VBAT_MV    7760u

/* ================= 밸런싱 튜닝 (D-48) =================
 * 게인 조정은 이 값을 고쳐 다시 빌드한다 (D-47). 부팅 로그 "# GAIN"에 현재 값이 찍힌다.
 * 처음 값은 측정 근거 없는 시작점이다. 튜닝 순서: KD=0, KV=0에서 KP를 올려 흔들릴 때까지 → KD로 흔들림 감쇠 → KV.
 */
#define BAL_THETA0_DEG         0.705f      /* 균형 각도 (측정 전 임시 0) */
#define BAL_KP                 0.3f   /* [duty/deg]  선형 P (D-55: 0.25 -> 0.10, 작은 각도 부드럽게) */
#define BAL_KP2                0.000f   /* [duty/deg^2] 비선형 P (D-55): 1° 14%, 2° 36%, 3° 66%, 4° 104% */
#define BAL_KD                 0.01f   /* [duty/(deg/s)] 100dps에서 80% (D-53: KD/KP 약 0.03s 유지) */
#define BAL_KI                 0.00f      /* [duty/(deg·s)] 각도 적분: θ0 오차 자동 보정 (D-54, 시작 0) */
#define BAL_KV                 0.000f      /* [duty/(count/s)] 바퀴 속도 피드백 (D-54, 시작 0). 2800 cps = 1 rev/s */
#define BAL_KX                 0.0f      /* [duty/count] 바퀴 위치 피드백 (D-54, 시작 0). 2800 count = 1 rev */
/* 좌우 보정 (D-57). 왼쪽 = u − w, 오른쪽 = u + w, w = KW·(enc_l − enc_r) + KWD·(v_l − v_r) */
#define BAL_GAIN_L             1.00f     /* 정적 보정: 바퀴별 출력 배율 */
#define BAL_GAIN_R             0.90f     /*   MTEST 40%: L 2208 / R 2871 count (TS-07) */
#define BAL_KW                 0.0f      /* [duty/count] 위치 차이 보정, 시작 0. 2800 count = 1 rev */
#define BAL_KWD                0.0f      /* [duty/(count/s)] 속도 차이 보정, 시작 0 */
#define BAL_I_MAX              0.30f     /* 적분항 한계 [duty] (와인드업 방지) */
#define BAL_U_MAX              1.00f     /* PD 출력 한계 (D-52: 0.90 -> 1.00, 힘 부족) */
#define BAL_U_MIN              0.005f    /* |u|가 이보다 작으면 듀티 0 */
#define BAL_USE_DEADBAND       1         /* 0: 데드밴드 보상 끔 (비교 시험용). D-55: 램프 적용 후 다시 1 */
#define BAL_KICK_SPEED_CPS     0.0f    /* 바퀴 속도가 이보다 느리고 (D-52, 0.1 rev/s, 0이면 KICK 끔) */
#define BAL_KICK_MIN_U         0.15f     /*   |u|가 이 이상일 때만 KICK 듀티 사용 (D-55) */
#define BAL_DB_RAMP_U          0.10f     /* |u|가 이보다 작으면 데드밴드를 비례해서 깔기 (D-55, 0이면 항상 전부) */

/* 자세 추정 */
#define ATT_TAU_S              0.5f      /* 상보 필터 시정수 -> α = 0.990 */

/* 상태 머신 */
#define BAL_START_WINDOW_DEG   2.0f      /* READY -> RUN: |pitch − θ0| < 2° 이고 (D-58: 5 -> 2) */
#define BAL_START_RATE_DPS     10.0f     /*   |각속도| < 10°/s 인 상태가 (D-58) */
#define BAL_START_HOLD_MS      1000u     /*   1초 유지되면 시작 */
#define BAL_FALL_DEG           40.0f     /* RUN 중 |pitch − θ0| > 40° -> FALLEN, 모터 0 */
#define IMU_FAIL_LIMIT         3u        /* IMU 읽기 연속 실패 -> FAULT, 모터 0 (D-36) */
#define BTN_LONG_MS            1500u     /* IDLE에서 1.5초 누르면 모터 점검 */

/* 모터 점검 (바퀴를 띄우고 실행): 왼쪽 앞/뒤, 오른쪽 앞/뒤 순서 */
#define MTEST_DUTY             0.40f     /* 출발 듀티(KICK) 최대 32%보다 높게 */
#define MTEST_STEP_MS          800u
#define MTEST_GAP_MS           400u
#define MTEST_MIN_COUNTS       100       /* 이보다 적게 돌면 FAIL (40%·0.8s면 보통 수천) */

/* 로그 */
#define PERIOD_BAL_LOG_MS      50u       /* 로그 태스크 주기 (RUN 중 기록 링을 비움) */
#define BAL_REC_DIV            2u        /* RUN 중 CSV: 200Hz / 2 = 100Hz (D-56). 1이면 200Hz(UART 한계 넘음) */
#define PERIOD_ATT_LOG_MS      200u      /* 그 외 상태에서 자세 로그 5Hz */
#define PERIOD_LED_MS          50u
#define PERIOD_TUNE_MS         10u       /* UART 명령 처리 (D-54) */

#endif /* APP_CONFIG_H */
