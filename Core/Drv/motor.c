/**
 * @file    motor.c
 */
#include "motor.h"

/* 배선 방향 보정: 듀티 +를 줬는데 바퀴가 뒤로 가면 해당 값을 1로 바꾼다. */
#define MOTOR_LEFT_INVERT   1   /* D-50: 차체 조립 후 왼쪽 모터가 반대로 돌아 뒤집음 */
#define MOTOR_RIGHT_INVERT  0

static const bool k_invert[MOTOR_COUNT] = { MOTOR_LEFT_INVERT, MOTOR_RIGHT_INVERT };

typedef struct {
    motor_hw_t hw;
    float      duty;    /* 부호 규칙 기준 (INVERT 적용 전) */
    bool       ready;
} motor_t;

static motor_t s_motor[MOTOR_COUNT];

static void apply(motor_t *m, float duty_hw)
{
    TIM_HandleTypeDef *htim = m->hw.htim;
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(htim) + 1u;   /* CCR = period -> 100% */
    float mag = (duty_hw >= 0.0f) ? duty_hw : -duty_hw;
    uint32_t ccr = (uint32_t)(mag * (float)period + 0.5f);
    if (ccr > period) {
        ccr = period;
    }

    GPIO_PinState a = GPIO_PIN_RESET;
    GPIO_PinState b = GPIO_PIN_RESET;
    if (ccr != 0u) {
        if (duty_hw > 0.0f) {
            a = GPIO_PIN_SET;
        } else {
            b = GPIO_PIN_SET;
        }
    }
    HAL_GPIO_WritePin(m->hw.in_a_port, m->hw.in_a_pin, a);
    HAL_GPIO_WritePin(m->hw.in_b_port, m->hw.in_b_pin, b);
    __HAL_TIM_SET_COMPARE(htim, m->hw.channel, ccr);
}

bool Motor_Init(motor_id_t id, const motor_hw_t *hw)
{
    if (id >= MOTOR_COUNT || hw == NULL || hw->htim == NULL ||
        hw->in_a_port == NULL || hw->in_b_port == NULL) {
        return false;
    }
    motor_t *m = &s_motor[id];
    m->hw    = *hw;
    m->duty  = 0.0f;
    m->ready = false;
    apply(m, 0.0f);
    if (HAL_TIM_PWM_Start(hw->htim, hw->channel) != HAL_OK) {
        return false;
    }
    m->ready = true;
    return true;
}

void Motor_SetDuty(motor_id_t id, float duty)
{
    if (id >= MOTOR_COUNT || !s_motor[id].ready) {
        return;
    }
    if (duty > 1.0f) {
        duty = 1.0f;
    } else if (duty < -1.0f) {
        duty = -1.0f;
    }
    s_motor[id].duty = duty;
    apply(&s_motor[id], k_invert[id] ? -duty : duty);
}

float Motor_GetDuty(motor_id_t id)
{
    return (id < MOTOR_COUNT) ? s_motor[id].duty : 0.0f;
}

void Motor_StopAll(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        Motor_SetDuty((motor_id_t)i, 0.0f);
    }
}
