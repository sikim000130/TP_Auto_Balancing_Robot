/**
 * @file    vmon.h
 * @brief   ADC1 + DMA(순환) 전압 감시. 채널 0 = VREFINT -> VDD, 채널 1.. = 외부 핀 전압.
 *
 * CubeMX 설정 (docs/POWER_TEST.md):
 *   Rank 1 = Vrefint, Rank 2.. = 외부 채널 (PC2 IN12, PC3 IN13), 모두 480 cycles,
 *   Continuous + DMA Continuous Requests, DMA2 Stream0 Circular Half Word.
 * HAL_ADC_ConvHalfCpltCallback / ConvCpltCallback / ErrorCallback에서
 * Vmon_OnHalf / Vmon_OnFull / Vmon_OnError를 불러 줘야 한다.
 *
 * 한계: 샘플 간격 약 20us(1채널) -> 그보다 짧은 스파이크는 놓칠 수 있다.
 */
#ifndef VMON_H
#define VMON_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define VMON_MAX_CH  3u

typedef struct {
    uint32_t samples;                 /* 구간 내 스캔 수 */
    uint16_t min_mv[VMON_MAX_CH];     /* [0]=VDD, [1..]=핀 전압 (분압 전 핀 기준) */
    uint64_t sum_mv[VMON_MAX_CH];
} vmon_window_t;

#ifdef HAL_ADC_MODULE_ENABLED
/** n_ch: CubeMX Number Of Conversion과 같아야 한다 (1~3). ADC+DMA를 시작한다. */
bool     Vmon_Init(ADC_HandleTypeDef *hadc, uint8_t n_ch);
void     Vmon_OnHalf(ADC_HandleTypeDef *hadc);
void     Vmon_OnFull(ADC_HandleTypeDef *hadc);
void     Vmon_OnError(ADC_HandleTypeDef *hadc);
#endif

/* 아래는 ADC가 없어도 링크되도록 항상 제공 (없으면 samples=0) */
/** 지난 호출 이후 구간 통계를 복사하고 초기화한다. samples==0이면 데이터 없음. */
void     Vmon_TakeWindow(vmon_window_t *out);
uint32_t Vmon_GetErrorCount(void);
/** 보정값 원시값 (진단용) */
uint16_t Vmon_GetVrefCal(void);

#endif /* VMON_H */
