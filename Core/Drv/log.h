/**
 * @file    log.h
 * @brief   UART TX DMA 기반 논블로킹 로그.
 *
 * - 문자열은 링 버퍼에 쌓이고, DMA가 백그라운드로 보낸다. 호출은 즉시 리턴한다.
 * - 버퍼가 가득 차면 기다리지 않고 넘치는 바이트를 버린다 (Log_GetDropped()로 확인).
 * - 메인 루프 또는 우선순위 3 이하(숫자 >= 3)의 ISR에서만 호출할 것.
 *   (TIM5 등 더 높은 우선순위 ISR에서 호출하면 링 버퍼가 깨질 수 있다.)
 * - HAL_UART_TxCpltCallback / HAL_UART_ErrorCallback / HAL_UART_RxCpltCallback에서
 *   Log_TxCpltCallback / Log_ErrorCallback / Log_RxCpltCallback을 불러 줘야 한다.
 */
#ifndef LOG_H
#define LOG_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/** huart는 TX DMA가 연결(hdmatx)되어 있어야 한다. 아니면 false. */
bool     Log_Init(UART_HandleTypeDef *huart);

/** 실제로 버퍼에 들어간 바이트 수를 돌려준다. */
uint32_t Log_Write(const void *data, uint32_t len);

/** printf 형식. 한 번에 최대 LOG_LINE_MAX-1 바이트. */
void     Log_Printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/** 버퍼 공간 부족으로 버린 누적 바이트 수. */
uint32_t Log_GetDropped(void);

void     Log_TxCpltCallback(UART_HandleTypeDef *huart);
void     Log_ErrorCallback(UART_HandleTypeDef *huart);

/* ---------- 수신 (D-54, 터미널 명령용) ----------
 * 1바이트씩 인터럽트로 받아 64바이트 링 버퍼에 쌓는다. 메인 루프에서 Log_ReadChar로 꺼낸다.
 * HAL_UART_RxCpltCallback에서 Log_RxCpltCallback을 불러 줘야 한다.
 * 제약: TIM5 ISR(우선순위 1, 약 0.5ms)이 도는 동안 2바이트 넘게 들어오면 오버런으로 글자가 빠질 수 있다.
 *       손으로 치는 속도는 문제없다. 붙여넣기를 하려면 터미널의 글자 간 지연을 1ms 이상으로 둔다.
 */
bool     Log_StartRx(void);
/** 받은 글자가 있으면 *c에 넣고 true. */
bool     Log_ReadChar(char *c);
/** 수신 오버런 등으로 수신을 다시 시작한 누적 횟수. */
uint32_t Log_GetRxErrors(void);
void     Log_RxCpltCallback(UART_HandleTypeDef *huart);

#endif /* LOG_H */
