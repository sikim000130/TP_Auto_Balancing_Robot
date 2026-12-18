/**
 * @file    motor.h
 * @brief   L298N DC 모터 드라이버 (EN=PWM, IN 2개=방향).
 *
 * 듀티 +는 "로봇이 앞으로". 실제 회전 방향이 반대면 motor.c의 MOTOR_*_INVERT만 바꾼다.
 * 듀티 0이면 IN 둘 다 LOW + PWM 0 -> 프리런(코스팅).
 */
#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"
#include <stdbool.h>

typedef enum {
    MOTOR_LEFT = 0,
    MOTOR_RIGHT,
    MOTOR_COUNT
} motor_id_t;

typedef struct {
    TIM_HandleTypeDef *htim;      /* PWM 타이머 (TIM1) */
    uint32_t           channel;   /* TIM_CHANNEL_x */
    GPIO_TypeDef      *in_a_port; /* 듀티 + 일 때 HIGH가 되는 핀 (IN1 / IN3) */
    uint16_t           in_a_pin;
    GPIO_TypeDef      *in_b_port; /* 듀티 - 일 때 HIGH가 되는 핀 (IN2 / IN4) */
    uint16_t           in_b_pin;
} motor_hw_t;

/** PWM을 0으로 시작한다. 인자 오류나 HAL_TIM_PWM_Start 실패 시 false. */
bool  Motor_Init(motor_id_t id, const motor_hw_t *hw);
/** duty: -1.0 ~ +1.0 (범위 밖은 자름). */
void  Motor_SetDuty(motor_id_t id, float duty);
float Motor_GetDuty(motor_id_t id);
void  Motor_StopAll(void);

#endif /* MOTOR_H */
