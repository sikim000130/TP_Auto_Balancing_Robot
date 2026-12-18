/**
 * @file    app.h
 * @brief   앱 진입점. main.c는 이 헤더만 include한다.
 */
#ifndef APP_H
#define APP_H

#include "main.h"

void App_Init(void);
void App_Loop(void);

/* main.c의 HAL 콜백에서 그대로 넘겨받는다. */
void App_OnUartTxCplt(UART_HandleTypeDef *huart);
void App_OnUartRxCplt(UART_HandleTypeDef *huart);   /* 터미널 명령 수신 (D-54) */
void App_OnUartError(UART_HandleTypeDef *huart);
void App_OnGpioExti(uint16_t pin);
/** TIM5 200Hz 제어 주기. 우선순위 1 ISR 문맥: 로그 금지 (D-13). */
void App_OnTimPeriod(TIM_HandleTypeDef *htim);

#ifdef HAL_ADC_MODULE_ENABLED   /* CubeMX에서 ADC1을 켜면 생긴다 */
void App_OnAdcHalf(ADC_HandleTypeDef *hadc);
void App_OnAdcFull(ADC_HandleTypeDef *hadc);
void App_OnAdcError(ADC_HandleTypeDef *hadc);
#endif

#endif /* APP_H */
