/**
 * @file    sysinfo.h
 * @brief   시스템 정보: 리셋 원인(RCC_CSR), 백업 레지스터, BOR 레벨(읽기 전용).
 *
 * 백업 레지스터는 리셋을 지나도 유지되지만, Nucleo는 VBAT가 VDD에 묶여 있어
 * 전원이 완전히 꺼지면 사라진다. 매직 값으로 "같은 세션인지"를 판별한다.
 * 인덱스 0, 1은 드라이버가 쓴다 (매직, 부팅 횟수). 앱은 SYS_BKP_USER_FIRST 이상을 쓴다.
 */
#ifndef SYSINFO_H
#define SYSINFO_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SYS_RST_UNKNOWN = 0,
    SYS_RST_POWER_ON,     /* POR: 전원 투입 (또는 VDD가 POR 아래까지 떨어짐) */
    SYS_RST_BROWNOUT,     /* BOR만: 전압 강하 */
    SYS_RST_IWDG,
    SYS_RST_WWDG,
    SYS_RST_LOW_POWER,
    SYS_RST_SOFTWARE,
    SYS_RST_PIN,          /* NRST 핀: 리셋 버튼, 디버거, NRST 노이즈 */
} sys_reset_t;

#define SYS_BKP_USER_FIRST  2u
#define SYS_BKP_COUNT       20u

/** RCC_CSR을 읽어 원인을 판별하고 플래그를 지운다. 부팅 후 한 번만 호출. raw_csr은 NULL 가능. */
sys_reset_t Sys_ReadResetCause(uint32_t *raw_csr);
const char *Sys_ResetName(sys_reset_t r);

/** 백업 도메인 쓰기 허용 + 매직 확인. 매직이 없었으면(새 세션) 레지스터를 0으로 만들고 false.
 *  쓰기/읽기 검증 실패 시 *ok=false. */
bool     Sys_BackupInit(bool *ok);
/** 부팅 횟수 +1 후 반환 (세션 기준). */
uint32_t Sys_BootCountIncrement(void);
uint32_t Sys_BkpRead(uint32_t index);
void     Sys_BkpWrite(uint32_t index, uint32_t value);

/** 옵션 바이트 BOR_LEV 원시값 (0=Level3, 1=Level2, 2=Level1, 3=OFF). 변경하지 않는다. */
uint32_t    Sys_GetBorLevelRaw(void);
const char *Sys_BorName(uint32_t raw);

#endif /* SYSINFO_H */
