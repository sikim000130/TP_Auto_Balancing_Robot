/**
 * @file    led.h
 * @brief   GPIO LED 드라이버. 핀은 Init에서 받는다.
 */
#ifndef LED_H
#define LED_H

#include "main.h"
#include <stdbool.h>

typedef enum {
    LED_STATUS = 0,   /* PB5 */
    LED_WARN,         /* PB4 */
    LED_BOARD,        /* PA5 (보드 LD2) */
    LED_COUNT
} led_id_t;

/** active_high=true면 1을 쓸 때 켜진다. 실패(인자 오류) 시 false. */
bool Led_Init(led_id_t id, GPIO_TypeDef *port, uint16_t pin, bool active_high);
void Led_Set(led_id_t id, bool on);
void Led_Toggle(led_id_t id);
bool Led_Get(led_id_t id);

#endif /* LED_H */
