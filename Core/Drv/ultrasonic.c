/**
 * @file    ultrasonic.c
 */
#include "ultrasonic.h"

#define US_TRIG_US        10u
#define US_MAX_ECHO_US    30000u   /* 약 5.1m. 이보다 길면 TIMEOUT (물체 없음 시 HC-SR04는 ~38ms) */

typedef enum { ST_IDLE = 0, ST_WAIT_RISE, ST_WAIT_FALL } us_state_t;

static GPIO_TypeDef *s_trig_port;
static uint16_t      s_trig_pin;
static GPIO_TypeDef *s_echo_port;
static uint16_t      s_echo_pin;
static uint32_t      s_cyc_per_us;

static volatile us_state_t  s_state;
static volatile uint32_t    s_t_rise;
static volatile uint32_t    s_last_us;
static volatile us_status_t s_last_status;

bool Us_Init(GPIO_TypeDef *trig_port, uint16_t trig_pin,
             GPIO_TypeDef *echo_port, uint16_t echo_pin)
{
    if (trig_port == NULL || echo_port == NULL) {
        return false;
    }
    s_trig_port   = trig_port;
    s_trig_pin    = trig_pin;
    s_echo_port   = echo_port;
    s_echo_pin    = echo_pin;
    s_cyc_per_us  = SystemCoreClock / 1000000u;
    s_state       = ST_IDLE;
    s_last_status = US_NONE;
    s_last_us     = 0u;
    HAL_GPIO_WritePin(trig_port, trig_pin, GPIO_PIN_RESET);

    /* DWT 사이클 카운터 켜기 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    uint32_t c0 = DWT->CYCCNT;
    for (volatile int i = 0; i < 100; i++) { }
    return (DWT->CYCCNT != c0) && (s_cyc_per_us != 0u);
}

static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * s_cyc_per_us;
    while ((DWT->CYCCNT - start) < ticks) { }
}

void Us_Trigger(void)
{
    if (s_trig_port == NULL) {
        return;
    }
    if (s_state != ST_IDLE) {
        /* 직전 측정이 끝나지 않음: 에코가 안 왔거나 끝 엣지를 놓침 */
        s_last_status = US_TIMEOUT;
    }
    s_state = ST_WAIT_RISE;
    HAL_GPIO_WritePin(s_trig_port, s_trig_pin, GPIO_PIN_SET);
    delay_us(US_TRIG_US);
    HAL_GPIO_WritePin(s_trig_port, s_trig_pin, GPIO_PIN_RESET);
}

void Us_EchoIsr(void)
{
    if (s_echo_port == NULL) {
        return;   /* EXTI0은 MX_GPIO_Init에서 켜지므로 Us_Init 전에 들어올 수 있다 */
    }
    uint32_t now  = DWT->CYCCNT;
    bool     high = (HAL_GPIO_ReadPin(s_echo_port, s_echo_pin) == GPIO_PIN_SET);

    if (high) {
        if (s_state == ST_WAIT_RISE) {
            s_t_rise = now;
            s_state  = ST_WAIT_FALL;
        }
    } else if (s_state == ST_WAIT_FALL) {
        uint32_t us = (now - s_t_rise) / s_cyc_per_us;
        if (us > US_MAX_ECHO_US) {
            s_last_status = US_TIMEOUT;
        } else {
            s_last_us     = us;
            s_last_status = US_OK;
        }
        s_state = ST_IDLE;
    }
}

us_status_t Us_GetLast(uint32_t *echo_us)
{
    __disable_irq();   /* 값과 상태를 한 쌍으로 읽기 (수 사이클) */
    us_status_t st = s_last_status;
    uint32_t    us = s_last_us;
    __enable_irq();
    if (echo_us != NULL) {
        *echo_us = us;
    }
    return st;
}
