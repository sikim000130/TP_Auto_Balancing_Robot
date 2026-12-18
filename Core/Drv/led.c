/**
 * @file    led.c
 */
#include "led.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    bool          active_high;
    bool          on;
} led_t;

static led_t s_led[LED_COUNT];

static void write_pin(const led_t *l)
{
    bool level = l->active_high ? l->on : !l->on;
    HAL_GPIO_WritePin(l->port, l->pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool Led_Init(led_id_t id, GPIO_TypeDef *port, uint16_t pin, bool active_high)
{
    if (id >= LED_COUNT || port == NULL || pin == 0u) {
        return false;
    }
    s_led[id].port        = port;
    s_led[id].pin         = pin;
    s_led[id].active_high = active_high;
    s_led[id].on          = false;
    write_pin(&s_led[id]);
    return true;
}

void Led_Set(led_id_t id, bool on)
{
    if (id >= LED_COUNT || s_led[id].port == NULL) {
        return;
    }
    if (s_led[id].on != on) {
        s_led[id].on = on;
        write_pin(&s_led[id]);
    }
}

void Led_Toggle(led_id_t id)
{
    if (id >= LED_COUNT) {
        return;
    }
    Led_Set(id, !s_led[id].on);
}

bool Led_Get(led_id_t id)
{
    return (id < LED_COUNT) ? s_led[id].on : false;
}
