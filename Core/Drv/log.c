/**
 * @file    log.c
 * @brief   UART TX DMA 링 버퍼 로그. 설계 근거: docs/DECISIONS.md D-04, D-05, D-13.
 */
#include "log.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define LOG_RING_SIZE   4096u   /* 링 버퍼 크기 [byte]. 전원 테스트 요약(~1.5KB 한꺼번에) 때문에 2048 -> 4096 (D-32) */
#define LOG_LINE_MAX    192u    /* Log_Printf 한 번의 최대 길이 */

/* 이 우선순위(숫자) 이상인 인터럽트만 잠시 막는다. TIM5(1), EXTI0(2)는 계속 동작한다. */
#define LOG_LOCK_PRIO   3u

static UART_HandleTypeDef *s_huart;
static uint8_t            s_ring[LOG_RING_SIZE];
static volatile uint32_t  s_head;     /* 다음에 쓸 위치 (생산자) */
static volatile uint32_t  s_tail;     /* DMA가 보낼 시작 위치 (소비자) */
static volatile uint32_t  s_tx_len;   /* 전송 중인 바이트 수, 0이면 유휴 */
static volatile uint32_t  s_dropped;

/* 수신 (D-54): ISR(USART2, 우선순위 3)이 쓰고 메인 루프가 읽는 단일 생산자·단일 소비자 링 */
#define LOG_RX_SIZE     64u
static uint8_t            s_rx_byte;
static uint8_t            s_rx_ring[LOG_RX_SIZE];
static volatile uint32_t  s_rx_head;
static volatile uint32_t  s_rx_tail;
static volatile uint32_t  s_rx_errors;
static bool               s_rx_on;

static inline uint32_t lock(void)
{
    uint32_t old = __get_BASEPRI();
    __set_BASEPRI(LOG_LOCK_PRIO << (8u - __NVIC_PRIO_BITS));
    __DSB();
    __ISB();
    return old;
}

static inline void unlock(uint32_t old)
{
    __set_BASEPRI(old);
}

/* lock 상태에서 호출. 유휴이면 tail부터 연속된 구간을 DMA로 보낸다. */
static void start_next_locked(void)
{
    if (s_tx_len != 0u || s_huart == NULL) {
        return;
    }
    uint32_t head = s_head;
    uint32_t tail = s_tail;
    if (head == tail) {
        return;
    }
    /* 버퍼 끝에서 감기는 경우는 끝까지만 보내고, 나머지는 다음 완료 콜백에서 보낸다. */
    uint32_t len = (head > tail) ? (head - tail) : (LOG_RING_SIZE - tail);
    if (HAL_UART_Transmit_DMA(s_huart, &s_ring[tail], (uint16_t)len) == HAL_OK) {
        s_tx_len = len;
    }
}

bool Log_Init(UART_HandleTypeDef *huart)
{
    if (huart == NULL || huart->hdmatx == NULL) {
        return false;
    }
    s_huart   = huart;
    s_head    = 0u;
    s_tail    = 0u;
    s_tx_len  = 0u;
    s_dropped = 0u;
    return true;
}

uint32_t Log_Write(const void *data, uint32_t len)
{
    if (s_huart == NULL || data == NULL || len == 0u) {
        return 0u;
    }
    const uint8_t *src = (const uint8_t *)data;
    uint32_t key = lock();

    uint32_t head = s_head;
    uint32_t free = (s_tail + LOG_RING_SIZE - head - 1u) % LOG_RING_SIZE;
    uint32_t n = (len <= free) ? len : free;
    s_dropped += len - n;

    uint32_t first = LOG_RING_SIZE - head;
    if (first > n) {
        first = n;
    }
    memcpy(&s_ring[head], src, first);
    memcpy(&s_ring[0], src + first, n - first);
    s_head = (head + n) % LOG_RING_SIZE;

    start_next_locked();
    unlock(key);
    return n;
}

void Log_Printf(const char *fmt, ...)
{
    char buf[LOG_LINE_MAX];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    if ((uint32_t)n >= sizeof(buf)) {
        n = (int)sizeof(buf) - 1;
    }
    (void)Log_Write(buf, (uint32_t)n);
}

uint32_t Log_GetDropped(void)
{
    return s_dropped;
}

void Log_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) {
        return;
    }
    uint32_t key = lock();
    s_tail   = (s_tail + s_tx_len) % LOG_RING_SIZE;
    s_tx_len = 0u;
    start_next_locked();
    unlock(key);
}

void Log_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) {
        return;
    }
    uint32_t key = lock();
    /* 전송 오류: 송신이 실제로 멈춘 경우에만(gState READY) 보내던 구간을 버리고 다음으로 넘어간다.
     * 수신 오류(오버런 등)로 불린 경우에는 진행 중인 DMA 송신을 건드리지 않는다 (D-54). */
    if (s_tx_len != 0u && huart->gState == HAL_UART_STATE_READY) {
        s_dropped += s_tx_len;
        s_tail   = (s_tail + s_tx_len) % LOG_RING_SIZE;
        s_tx_len = 0u;
    }
    start_next_locked();
    unlock(key);

    /* 수신 오류면 HAL이 수신을 멈춘다. 다시 건다. */
    if (s_rx_on && huart->RxState == HAL_UART_STATE_READY) {
        s_rx_errors++;
        (void)HAL_UART_Receive_IT(huart, &s_rx_byte, 1u);
    }
}

bool Log_StartRx(void)
{
    if (s_huart == NULL) {
        return false;
    }
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_rx_on   = true;
    return HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1u) == HAL_OK;
}

void Log_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) {
        return;
    }
    uint32_t next = (s_rx_head + 1u) % LOG_RX_SIZE;
    if (next != s_rx_tail) {            /* 가득 차면 버린다 */
        s_rx_ring[s_rx_head] = s_rx_byte;
        s_rx_head = next;
    }
    (void)HAL_UART_Receive_IT(huart, &s_rx_byte, 1u);
}

bool Log_ReadChar(char *c)
{
    uint32_t tail = s_rx_tail;
    if (tail == s_rx_head) {
        return false;
    }
    *c = (char)s_rx_ring[tail];
    s_rx_tail = (tail + 1u) % LOG_RX_SIZE;
    return true;
}

uint32_t Log_GetRxErrors(void)
{
    return s_rx_errors;
}
