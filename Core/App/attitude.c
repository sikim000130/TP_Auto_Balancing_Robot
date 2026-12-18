/**
 * @file    attitude.c
 * @brief   상보 필터 (attitude.h 참고).
 */
#include "attitude.h"

void Att_Init(att_t *a, float tau_s, float dt_s)
{
    a->dt_s  = dt_s;
    a->alpha = tau_s / (tau_s + dt_s);   /* τ 0.5s, dt 5ms -> 0.990 */
    Att_Reset(a);
}

void Att_Reset(att_t *a)
{
    a->pitch_deg = 0.0f;
    a->primed    = false;
}

float Att_Update(att_t *a, float acc_deg, float rate_dps)
{
    if (!a->primed) {
        /* 첫 샘플: 0에서 시작하면 τ(0.5s) 동안 틀린 값이 나오므로 가속도 각도로 채운다 */
        a->pitch_deg = acc_deg;
        a->primed    = true;
        return a->pitch_deg;
    }
    a->pitch_deg = a->alpha * (a->pitch_deg + rate_dps * a->dt_s)
                 + (1.0f - a->alpha) * acc_deg;
    return a->pitch_deg;
}
