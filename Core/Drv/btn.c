/**
 * @file    btn.c
 */
#include "btn.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    bool          active_low;
    uint32_t      debounce_ms;
    bool          raw;        /* 마지막으로 읽은 레벨 (눌림=true) */
    bool          stable;     /* 디바운스된 상태 */
    uint32_t      t_change;   /* raw가 바뀐 시각 */
    bool          pressed;    /* 눌림 엣지 래치 */
} btn_t;

static btn_t s_btn[BTN_COUNT];

static bool read_down(const btn_t *b)
{
    bool high = (HAL_GPIO_ReadPin(b->port, b->pin) == GPIO_PIN_SET);
    return b->active_low ? !high : high;
}

bool Btn_Init(btn_id_t id, GPIO_TypeDef *port, uint16_t pin, bool active_low, uint32_t debounce_ms)
{
    if (id >= BTN_COUNT || port == NULL || pin == 0u) {
        return false;
    }
    btn_t *b = &s_btn[id];
    b->port        = port;
    b->pin         = pin;
    b->active_low  = active_low;
    b->debounce_ms = debounce_ms;
    b->raw         = read_down(b);
    b->stable      = b->raw;
    b->t_change    = HAL_GetTick();
    b->pressed     = false;
    return true;
}

void Btn_Update(uint32_t now_ms)
{
    for (int i = 0; i < BTN_COUNT; i++) {
        btn_t *b = &s_btn[i];
        if (b->port == NULL) {
            continue;
        }
        bool raw = read_down(b);
        if (raw != b->raw) {
            b->raw      = raw;
            b->t_change = now_ms;
        } else if (raw != b->stable && (now_ms - b->t_change) >= b->debounce_ms) {
            b->stable = raw;
            if (raw) {
                b->pressed = true;
            }
        }
    }
}

bool Btn_IsDown(btn_id_t id)
{
    return (id < BTN_COUNT) ? s_btn[id].stable : false;
}

bool Btn_GetRaw(btn_id_t id)
{
    return (id < BTN_COUNT) ? s_btn[id].raw : false;
}

bool Btn_Pressed(btn_id_t id)
{
    if (id >= BTN_COUNT || !s_btn[id].pressed) {
        return false;
    }
    s_btn[id].pressed = false;
    return true;
}
