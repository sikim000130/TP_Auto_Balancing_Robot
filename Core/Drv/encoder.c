/**
 * @file    encoder.c
 */
#include "encoder.h"

/* 배선/장착 방향 보정: 바퀴를 앞으로 굴렸는데 카운트가 줄면 1로 바꾼다. */
#define ENC_LEFT_INVERT   0
#define ENC_RIGHT_INVERT  1   /* D-41: 오른쪽 엔코더가 앞으로 굴러갈 때 -로 셌다 (데드밴드 스윕에서 발견) */

static const bool k_invert[ENC_COUNT] = { ENC_LEFT_INVERT, ENC_RIGHT_INVERT };

typedef struct {
    TIM_HandleTypeDef *htim;
    uint16_t last_cnt;
    int32_t  count;
    int32_t  count_prev;   /* 속도 계산용 */
    uint32_t t_prev;
    float    speed;
    bool     ready;
} enc_t;

static enc_t s_enc[ENC_COUNT];

bool Encoder_Init(enc_id_t id, TIM_HandleTypeDef *htim)
{
    if (id >= ENC_COUNT || htim == NULL) {
        return false;
    }
    enc_t *e = &s_enc[id];
    e->htim  = htim;
    e->ready = false;
    if (HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL) != HAL_OK) {
        return false;
    }
    e->last_cnt   = (uint16_t)__HAL_TIM_GET_COUNTER(htim);
    e->count      = 0;
    e->count_prev = 0;
    e->t_prev     = HAL_GetTick();
    e->speed      = 0.0f;
    e->ready      = true;
    return true;
}

void Encoder_Update(uint32_t now_ms)
{
    for (int i = 0; i < ENC_COUNT; i++) {
        enc_t *e = &s_enc[i];
        if (!e->ready) {
            continue;
        }
        uint16_t cnt = (uint16_t)__HAL_TIM_GET_COUNTER(e->htim);
        int16_t  d   = (int16_t)(uint16_t)(cnt - e->last_cnt);   /* 랩어라운드 처리 */
        e->last_cnt  = cnt;
        e->count    += k_invert[i] ? -(int32_t)d : (int32_t)d;

        uint32_t dt = now_ms - e->t_prev;
        if (dt > 0u) {
            e->speed      = (float)(e->count - e->count_prev) * 1000.0f / (float)dt;
            e->count_prev = e->count;
            e->t_prev     = now_ms;
        }
    }
}

int32_t Encoder_GetCount(enc_id_t id)
{
    return (id < ENC_COUNT) ? s_enc[id].count : 0;
}

float Encoder_GetSpeed(enc_id_t id)
{
    return (id < ENC_COUNT) ? s_enc[id].speed : 0.0f;
}

void Encoder_Reset(enc_id_t id)
{
    if (id >= ENC_COUNT) {
        return;
    }
    s_enc[id].count      = 0;
    s_enc[id].count_prev = 0;
    s_enc[id].speed      = 0.0f;
}
