/**
 * @file    sysinfo.c
 * @brief   근거: docs/DECISIONS.md D-28, D-33.
 */
#include "sysinfo.h"

#define BKP_MAGIC        0x50575254u   /* 'PWRT' */
#define BKP_IDX_MAGIC    0u
#define BKP_IDX_BOOTS    1u

static volatile uint32_t *bkp_reg(uint32_t index)
{
    return &RTC->BKP0R + index;   /* BKP0R..BKP19R는 연속 주소 */
}

sys_reset_t Sys_ReadResetCause(uint32_t *raw_csr)
{
    uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;   /* 다음 부팅을 위해 지운다 */
    if (raw_csr != NULL) {
        *raw_csr = csr;
    }
    /* F4는 전원 투입 시 POR, BOR, PIN이 함께 켜진다 -> POR을 가장 먼저 본다 */
    if (csr & RCC_CSR_PORRSTF)  { return SYS_RST_POWER_ON; }
    if (csr & RCC_CSR_BORRSTF)  { return SYS_RST_BROWNOUT; }
    if (csr & RCC_CSR_IWDGRSTF) { return SYS_RST_IWDG; }
    if (csr & RCC_CSR_WWDGRSTF) { return SYS_RST_WWDG; }
    if (csr & RCC_CSR_LPWRRSTF) { return SYS_RST_LOW_POWER; }
    if (csr & RCC_CSR_SFTRSTF)  { return SYS_RST_SOFTWARE; }
    if (csr & RCC_CSR_PINRSTF)  { return SYS_RST_PIN; }
    return SYS_RST_UNKNOWN;
}

const char *Sys_ResetName(sys_reset_t r)
{
    switch (r) {
    case SYS_RST_POWER_ON:  return "POWER_ON";
    case SYS_RST_BROWNOUT:  return "BROWNOUT";
    case SYS_RST_IWDG:      return "IWDG";
    case SYS_RST_WWDG:      return "WWDG";
    case SYS_RST_LOW_POWER: return "LOW_POWER";
    case SYS_RST_SOFTWARE:  return "SOFTWARE";
    case SYS_RST_PIN:       return "PIN(NRST)";
    default:                return "UNKNOWN";
    }
}

bool Sys_BackupInit(bool *ok)
{
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();

    bool continued = (*bkp_reg(BKP_IDX_MAGIC) == BKP_MAGIC);
    if (!continued) {
        for (uint32_t i = 0; i < SYS_BKP_COUNT; i++) {
            *bkp_reg(i) = 0u;
        }
        *bkp_reg(BKP_IDX_MAGIC) = BKP_MAGIC;
    }
    if (ok != NULL) {
        *ok = (*bkp_reg(BKP_IDX_MAGIC) == BKP_MAGIC);   /* 쓰기가 실제로 됐는지 */
    }
    return continued;
}

uint32_t Sys_BootCountIncrement(void)
{
    uint32_t n = *bkp_reg(BKP_IDX_BOOTS) + 1u;
    *bkp_reg(BKP_IDX_BOOTS) = n;
    return n;
}

uint32_t Sys_BkpRead(uint32_t index)
{
    return (index < SYS_BKP_COUNT) ? *bkp_reg(index) : 0u;
}

void Sys_BkpWrite(uint32_t index, uint32_t value)
{
    if (index >= SYS_BKP_USER_FIRST && index < SYS_BKP_COUNT) {
        *bkp_reg(index) = value;
    }
}

uint32_t Sys_GetBorLevelRaw(void)
{
    return (FLASH->OPTCR & FLASH_OPTCR_BOR_LEV_Msk) >> FLASH_OPTCR_BOR_LEV_Pos;
}

const char *Sys_BorName(uint32_t raw)
{
    /* RM0383 FLASH_OPTCR.BOR_LEV */
    switch (raw & 3u) {
    case 0u: return "Level3 (reset below ~2.7V)";
    case 1u: return "Level2 (reset below ~2.4V)";
    case 2u: return "Level1 (reset below ~2.1V)";
    default: return "OFF (POR/PDR only, ~1.7V)";
    }
}
