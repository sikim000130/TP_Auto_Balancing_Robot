/**
 * @file    lcd.c
 *
 * PCF8574 비트 배치 (일반적인 백팩): P0=RS, P1=RW, P2=EN, P3=백라이트, P4..P7=D4..D7
 */
#include "lcd.h"
#include <string.h>

#define PIN_RS        0x01u
#define PIN_EN        0x04u
#define PIN_BL        0x08u
#define I2C_TIMEOUT   5u

static const uint8_t k_addr_candidates[] = { 0x27, 0x3F };

static I2C_HandleTypeDef *s_hi2c;
static uint16_t           s_addr;                    /* HAL 형식 (7비트 << 1) */
static bool               s_ok;
static char               s_want[LCD_ROWS][LCD_COLS]; /* 표시하고 싶은 내용 */
static char               s_shown[LCD_ROWS][LCD_COLS];/* 실제 LCD에 있는 내용 */
static int                s_cur_row = -1;             /* LCD 커서 위치 (-1: 모름) */
static int                s_cur_col = -1;
static uint32_t           s_scan;                     /* 다음 검사 위치 (0..31) */
static uint32_t           s_err_count;                /* I2C 쓰기 실패 누적 (Init으로 지워지지 않음) */

static bool expander_write(const uint8_t *buf, uint16_t len)
{
    if (!s_ok) {
        return false;
    }
    if (HAL_I2C_Master_Transmit(s_hi2c, s_addr, (uint8_t *)buf, len, I2C_TIMEOUT) != HAL_OK) {
        s_ok = false;   /* 이후로는 버스를 건드리지 않는다. 복구는 Lcd_Init 재호출 */
        s_err_count++;
        return false;
    }
    return true;
}

/* 상위 니블만 전송 (초기화 시퀀스용) */
static bool send_nibble(uint8_t hi)
{
    uint8_t b[2] = { (uint8_t)(hi | PIN_BL | PIN_EN), (uint8_t)(hi | PIN_BL) };
    return expander_write(b, 2);
}

static bool send_byte(uint8_t val, bool rs)
{
    uint8_t flags = PIN_BL | (rs ? PIN_RS : 0u);
    uint8_t hi = (uint8_t)(val & 0xF0u) | flags;
    uint8_t lo = (uint8_t)((val << 4) & 0xF0u) | flags;
    uint8_t b[4] = { (uint8_t)(hi | PIN_EN), hi, (uint8_t)(lo | PIN_EN), lo };
    return expander_write(b, 4);   /* I2C 1바이트(~90us)가 HD44780 명령 시간(37us)보다 길어 별도 대기 불필요 */
}

bool Lcd_Init(I2C_HandleTypeDef *hi2c)
{
    s_ok   = false;
    s_addr = 0u;
    if (hi2c == NULL) {
        return false;
    }
    s_hi2c = hi2c;
    for (uint32_t i = 0; i < sizeof(k_addr_candidates); i++) {
        uint16_t a = (uint16_t)(k_addr_candidates[i] << 1);
        if (HAL_I2C_IsDeviceReady(hi2c, a, 2, 5) == HAL_OK) {
            s_addr = a;
            break;
        }
    }
    if (s_addr == 0u) {
        return false;
    }
    s_ok = true;

    HAL_Delay(50);                       /* 전원 안정 */
    uint8_t bl = PIN_BL;
    expander_write(&bl, 1);
    send_nibble(0x30); HAL_Delay(5);     /* 8비트 모드 강제 x3 */
    send_nibble(0x30); HAL_Delay(1);
    send_nibble(0x30); HAL_Delay(1);
    send_nibble(0x20); HAL_Delay(1);     /* 4비트 모드 */
    send_byte(0x28, false);              /* 4비트, 2줄, 5x8 */
    send_byte(0x08, false);              /* 화면 끔 */
    send_byte(0x01, false);              /* 지우기 */
    HAL_Delay(2);
    send_byte(0x06, false);              /* 커서 자동 증가 */
    send_byte(0x0C, false);              /* 화면 켬, 커서 없음 */

    memset(s_want,  ' ', sizeof(s_want));
    memset(s_shown, ' ', sizeof(s_shown));
    s_cur_row = 0;
    s_cur_col = 0;
    s_scan    = 0u;
    return s_ok;
}

uint8_t Lcd_GetAddr(void)
{
    return (uint8_t)(s_addr >> 1);
}

bool Lcd_IsOk(void)
{
    return s_ok;
}

uint32_t Lcd_GetErrorCount(void)
{
    return s_err_count;
}

bool Lcd_Reinit(void)
{
    return (s_hi2c != NULL) ? Lcd_Init(s_hi2c) : false;
}

void Lcd_Print(uint8_t row, const char *text)
{
    if (row >= LCD_ROWS || text == NULL) {
        return;
    }
    uint32_t i = 0;
    for (; i < LCD_COLS && text[i] != '\0'; i++) {
        s_want[row][i] = text[i];
    }
    for (; i < LCD_COLS; i++) {
        s_want[row][i] = ' ';
    }
}

void Lcd_Service(uint32_t max_chars)
{
    const uint32_t total = LCD_ROWS * LCD_COLS;
    const uint32_t start = s_scan;   /* 루프 중 s_scan이 바뀌어도 위치를 건너뛰지 않도록 고정 */
    uint32_t sent = 0;

    for (uint32_t k = 0; k < total && sent < max_chars && s_ok; k++) {
        uint32_t pos = (start + k) % total;
        int row = (int)(pos / LCD_COLS);
        int col = (int)(pos % LCD_COLS);
        char c  = s_want[row][col];
        if (c == s_shown[row][col]) {
            continue;
        }
        if (row != s_cur_row || col != s_cur_col) {
            send_byte((uint8_t)(0x80u | (row ? 0x40u : 0x00u) | (uint8_t)col), false);
            sent++;
        }
        if (send_byte((uint8_t)c, true)) {
            s_shown[row][col] = c;
            s_cur_row = row;
            s_cur_col = col + 1;   /* 자동 증가 (줄 끝을 넘으면 다음 쓰기에서 다시 지정) */
            if (s_cur_col >= (int)LCD_COLS) {
                s_cur_row = -1;
            }
        }
        sent++;
        s_scan = (pos + 1u) % total;
    }
}
