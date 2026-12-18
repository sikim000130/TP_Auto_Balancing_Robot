/**
 * @file    btn.h
 * @brief   폴링 + 디바운스 버튼 드라이버.
 *
 * Btn_Update()를 일정 주기(예: 5ms)로 부르면, 레벨이 debounce_ms 동안 유지될 때만
 * 상태를 바꾼다. 눌림 엣지는 Btn_Pressed()로 한 번만 읽힌다.
 */
#ifndef BTN_H
#define BTN_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BTN_1 = 0,   /* PC10 */
    BTN_2,       /* PC11 */
    BTN_3,       /* PC12 */
    BTN_B1,      /* PC13 (보드 B1) */
    BTN_COUNT
} btn_id_t;

/** active_low=true면 GND로 당겨질 때 눌림. 부팅 시 이미 눌려 있으면 엣지로 보지 않는다. */
bool Btn_Init(btn_id_t id, GPIO_TypeDef *port, uint16_t pin, bool active_low, uint32_t debounce_ms);
void Btn_Update(uint32_t now_ms);
bool Btn_IsDown(btn_id_t id);
/** 마지막 호출 이후 새 눌림이 있었으면 true (읽으면 지워짐). */
bool Btn_Pressed(btn_id_t id);
/** 디바운스 전 마지막 샘플 (눌림=true). 배선 진단용. */
bool Btn_GetRaw(btn_id_t id);

#endif /* BTN_H */
