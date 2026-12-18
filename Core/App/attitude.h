/**
 * @file    attitude.h
 * @brief   상보 필터로 피치를 추정한다 (HAL 없음, 순수 계산).
 *
 * pitch = α·(pitch + rate·dt) + (1−α)·acc,  α = τ / (τ + dt)
 * 자이로는 빠른 변화, 가속도는 느린 기준(드리프트 제거)을 맡는다.
 */
#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>

typedef struct {
    float alpha;       /* 필터 계수 (Att_Init에서 τ, dt로 계산) */
    float dt_s;
    float pitch_deg;   /* 필터 출력 */
    bool  primed;      /* 첫 샘플을 가속도 각도로 채웠는지 */
} att_t;

void  Att_Init(att_t *a, float tau_s, float dt_s);
/** 다음 갱신 때 가속도 각도로 다시 시작한다 (IMU 복구 후 등). */
void  Att_Reset(att_t *a);
/** acc_deg: 가속도 피치, rate_dps: 피치 각속도. 새 피치를 돌려준다. */
float Att_Update(att_t *a, float acc_deg, float rate_dps);

#endif /* ATTITUDE_H */
