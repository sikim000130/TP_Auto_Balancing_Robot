/**
 * @file    lcd.h
 * @brief   16x2 HD44780 + PCF8574 I2C 백팩 드라이버.
 *
 * 화면 버퍼 방식: Lcd_Print()는 버퍼만 바꾸고 즉시 리턴한다.
 * Lcd_Service(n)가 바뀐 글자만 최대 n개씩 I2C로 보낸다 (100kHz에서 글자당 약 0.45ms 블로킹).
 */
#ifndef LCD_H
#define LCD_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define LCD_COLS  16u
#define LCD_ROWS  2u

/** 0x27, 0x3F 순서로 찾는다. 둘 다 응답이 없으면 false. 초기화에 약 60ms 블로킹. */
bool    Lcd_Init(I2C_HandleTypeDef *hi2c);
/** 찾은 7비트 주소 (없으면 0). */
uint8_t Lcd_GetAddr(void);
bool    Lcd_IsOk(void);
/** 동작 중 I2C 쓰기 실패 누적 횟수. 실패하면 LCD는 멈추고, Lcd_Init()을 다시 부르면 재시도한다. */
uint32_t Lcd_GetErrorCount(void);
/** Init 때 받은 핸들로 다시 초기화 (약 60ms 블로킹). 화면 버퍼는 공백으로 초기화된다. */
bool    Lcd_Reinit(void);
/** row 줄을 text로 채운다 (16자 초과는 자르고, 모자라면 공백). */
void    Lcd_Print(uint8_t row, const char *text);
/** 바뀐 글자를 최대 max_chars개 보낸다. I2C 오류가 나면 이후 동작을 멈춘다. */
void    Lcd_Service(uint32_t max_chars);

#endif /* LCD_H */
