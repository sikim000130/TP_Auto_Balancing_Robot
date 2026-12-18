/**
 * @file    vmon.c
 * @brief   근거: docs/DECISIONS.md D-29, D-30.
 */
#include "vmon.h"

#ifdef HAL_ADC_MODULE_ENABLED

#include <string.h>

/* STM32F411 데이터시트: VREFINT_CAL = 30°C, VDDA = 3.3V에서 측정한 원시값 (0x1FFF7A2A-7A2B) */
#define VREFINT_CAL_PTR     ((const uint16_t *)0x1FFF7A2Au)
#define VREFINT_CAL_MV      3300u
#define ADC_FULL_SCALE      4095u

#define SCANS_PER_HALF      64u
#define BUF_LEN_MAX         (2u * SCANS_PER_HALF * VMON_MAX_CH)

static ADC_HandleTypeDef *s_hadc;
static uint8_t            s_nch;
static uint16_t           s_vref_cal;
static uint16_t           s_buf[BUF_LEN_MAX];
static volatile uint32_t  s_err;

/* ISR이 쌓고, 메인 루프가 가져간다 */
static vmon_window_t      s_win;

static void window_reset(vmon_window_t *w)
{
    memset(w, 0, sizeof(*w));
    for (uint32_t c = 0; c < VMON_MAX_CH; c++) {
        w->min_mv[c] = 0xFFFFu;
    }
}

static void process(const uint16_t *p)
{
    for (uint32_t s = 0; s < SCANS_PER_HALF; s++, p += s_nch) {
        uint32_t raw_ref = p[0];
        if (raw_ref == 0u) {
            continue;
        }
        uint32_t vdd = (VREFINT_CAL_MV * (uint32_t)s_vref_cal) / raw_ref;
        uint32_t mv[VMON_MAX_CH];
        mv[0] = vdd;
        for (uint32_t c = 1; c < s_nch; c++) {
            mv[c] = ((uint32_t)p[c] * vdd) / ADC_FULL_SCALE;   /* 같은 스캔의 VDD로 환산 */
        }
        for (uint32_t c = 0; c < s_nch; c++) {
            if (mv[c] < s_win.min_mv[c]) {
                s_win.min_mv[c] = (uint16_t)mv[c];
            }
            s_win.sum_mv[c] += mv[c];
        }
        s_win.samples++;
    }
}

bool Vmon_Init(ADC_HandleTypeDef *hadc, uint8_t n_ch)
{
    if (hadc == NULL || n_ch == 0u || n_ch > VMON_MAX_CH) {
        return false;
    }
    s_hadc     = hadc;
    s_nch      = n_ch;
    s_vref_cal = *VREFINT_CAL_PTR;
    s_err      = 0u;
    window_reset(&s_win);
    if (s_vref_cal == 0u || s_vref_cal == 0xFFFFu) {
        return false;   /* 보정값 없음 */
    }
    HAL_Delay(1);       /* VREFINT 기동 시간 (최대 10us) 여유 */
    return HAL_ADC_Start_DMA(hadc, (uint32_t *)s_buf,
                             2u * SCANS_PER_HALF * n_ch) == HAL_OK;
}

void Vmon_OnHalf(ADC_HandleTypeDef *hadc)
{
    if (hadc == s_hadc) {
        process(&s_buf[0]);
    }
}

void Vmon_OnFull(ADC_HandleTypeDef *hadc)
{
    if (hadc == s_hadc) {
        process(&s_buf[SCANS_PER_HALF * s_nch]);
    }
}

void Vmon_OnError(ADC_HandleTypeDef *hadc)
{
    if (hadc == s_hadc) {
        s_err++;
    }
}

void Vmon_TakeWindow(vmon_window_t *out)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();               /* 구조체 복사 + 초기화 (수 us) */
    *out = s_win;
    window_reset(&s_win);
    __set_PRIMASK(primask);
}

uint32_t Vmon_GetErrorCount(void)
{
    return s_err;
}

uint16_t Vmon_GetVrefCal(void)
{
    return s_vref_cal;
}

#else  /* ADC 미설정: 빈 구현 */

#include <string.h>

void Vmon_TakeWindow(vmon_window_t *out)
{
    memset(out, 0, sizeof(*out));
}

uint32_t Vmon_GetErrorCount(void)
{
    return 0u;
}

uint16_t Vmon_GetVrefCal(void)
{
    return 0u;
}

#endif /* HAL_ADC_MODULE_ENABLED */
