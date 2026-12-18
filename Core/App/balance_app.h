/**
 * @file    balance_app.h
 * @brief   밸런싱 상태 머신, TIM5 ISR 본체, 버튼·LED·로그.
 *
 * 상태: IDLE -(짧게 누름)-> READY -(|θ−θ0|<5° 1초)-> RUN -(>40°)-> FALLEN
 *       IMU 연속 실패 -> FAULT (메인 루프가 복구 후 IDLE)
 *       IDLE에서 1.5초 누름 -> MTEST (바퀴 띄우고 모터·엔코더 방향 점검)
 * 실행 문맥 (D-46): Bal_ControlIsr만 TIM5 ISR, 나머지는 메인 루프.
 */
#ifndef BALANCE_APP_H
#define BALANCE_APP_H

#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"
#include "bal_ctrl.h"

/** 실행 중 바꿀 수 있는 튜닝 값 (D-54). 시작값은 app_config.h. */
typedef struct {
    bal_gain_t g;
    float      theta0;   /* 균형 각도 [deg] */
    bool       use_db;   /* 데드밴드 보상 사용 */
    float      kw;       /* 좌우 위치 차이 보정 [duty/count] (D-57) */
    float      kwd;      /* 좌우 속도 차이 보정 [duty/(count/s)] (D-57) */
    float      gain_l;   /* 정적 좌우 보정: 바퀴별 출력 배율 (D-57) */
    float      gain_r;
} bal_params_t;

void Bal_Init(const app_hw_status_t *hw);

/* 튜닝·명령 (메인 루프 전용, tune.c가 쓴다) */
void Bal_GetParams(bal_params_t *out);
void Bal_SetParams(const bal_params_t *in);   /* 다음 제어 주기부터 적용 */
void Bal_LogGains(void);                      /* "# GAIN ..." 한 줄 */
bool Bal_CmdStart(void);                      /* IDLE/FALLEN에서만 true */
void Bal_CmdStop(void);
bool Bal_CmdMtest(void);                      /* IDLE에서만 true */
/** TIM5 업데이트 ISR (200Hz). IMU 읽기 -> 자세 -> 제어 -> 모터. 로그 금지. */
void Bal_ControlIsr(void);

/* 메인 루프 태스크 */
void Bal_TaskButton(uint32_t now_ms);   /* Btn_Update 뒤에 호출, FAULT 복구도 여기서 */
void Bal_TaskLog(uint32_t now_ms);
void Bal_TaskStat(uint32_t now_ms);
void Bal_TaskLed(uint32_t now_ms);

#endif /* BALANCE_APP_H */
