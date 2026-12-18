/**
 * @file    ultrasonic.h
 * @brief   HC-SR04 드라이버. TRIG = GPIO, ECHO = EXTI 양쪽 엣지, 펄스 폭 = DWT 사이클 카운터.
 *
 * 사용 순서 (주기 >= 60ms 권장):
 *   Us_GetLast()로 직전 측정 결과를 읽고 -> Us_Trigger()로 다음 측정 시작.
 * ECHO EXTI 콜백에서 Us_EchoIsr()를 불러 줘야 한다.
 */
#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    US_NONE = 0,    /* 아직 측정 결과 없음 */
    US_OK,          /* 정상 측정 */
    US_TIMEOUT,     /* 에코 없음 또는 너무 김 (범위 밖 / 배선 문제) */
} us_status_t;

/** DWT 사이클 카운터가 동작하지 않으면 false. */
bool        Us_Init(GPIO_TypeDef *trig_port, uint16_t trig_pin,
                    GPIO_TypeDef *echo_port, uint16_t echo_pin);
/** 10us 트리거 펄스 (블로킹 10us). 직전 측정이 안 끝났으면 TIMEOUT으로 처리한다. */
void        Us_Trigger(void);
/** ECHO 핀 EXTI 콜백에서 호출. */
void        Us_EchoIsr(void);
/** 마지막으로 끝난 측정. US_OK일 때 echo_us에 에코 펄스 폭 [us]. */
us_status_t Us_GetLast(uint32_t *echo_us);

#endif /* ULTRASONIC_H */
