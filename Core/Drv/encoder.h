/**
 * @file    encoder.h
 * @brief   타이머 엔코더 모드(TI1&TI2, 4체배) 드라이버.
 *
 * 16비트 하드웨어 카운터를 32비트 누적값으로 넓힌다. Encoder_Update()는
 * 카운터가 반 바퀴(32767) 넘게 돌기 전에 불러야 한다 (20ms 주기면 충분).
 * 엔코더 + = 바퀴가 앞으로. 반대면 encoder.c의 ENC_*_INVERT만 바꾼다.
 */
#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ENC_LEFT = 0,   /* TIM3 */
    ENC_RIGHT,      /* TIM4 */
    ENC_COUNT
} enc_id_t;

bool    Encoder_Init(enc_id_t id, TIM_HandleTypeDef *htim);
/** 누적 카운트와 속도를 갱신한다. 속도 = 직전 호출 이후 변화량 / 경과 시간. */
void    Encoder_Update(uint32_t now_ms);
int32_t Encoder_GetCount(enc_id_t id);
/** [count/s] */
float   Encoder_GetSpeed(enc_id_t id);
void    Encoder_Reset(enc_id_t id);

#endif /* ENCODER_H */
