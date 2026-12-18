/**
 * @file    app.c
 * @brief   모듈 초기화, HAL_GetTick() 기반 논블로킹 스케줄러, HAL 콜백 라우팅.
 *
 * 하드웨어 핸들과 핀은 여기서만 드라이버에 연결한다 (D-14).
 * 실행 문맥 규칙 (D-46):
 *   - TIM5 ISR(200Hz, 우선순위 1): IMU 읽기, 엔코더 갱신, 모터 출력만. 로그 금지.
 *   - 메인 루프: 버튼, LCD, 로그, IMU 복구.
 * 밸런싱 본체는 balance_app.c (D-48). 여기서는 초기화와 연결만 한다.
 */
#include "app.h"
#include "app_config.h"

#include <stdio.h>

#include "log.h"
#include "led.h"
#include "btn.h"
#include "motor.h"
#include "encoder.h"
#include "imu.h"
#include "lcd.h"
#include "sysinfo.h"
#include "ultrasonic.h"
#ifdef HAL_ADC_MODULE_ENABLED
#include "vmon.h"
#endif
#include "balance_app.h"
#include "tune.h"

#define IMU_I2C_ADDR        0x68u
/* I2C1 핀 (버스 복구용, D-43). CubeMX 라벨이 없어 여기서 연결한다 */
#define IMU_SCL_PORT        GPIOB
#define IMU_SCL_PIN         GPIO_PIN_8
#define IMU_SDA_PORT        GPIOB
#define IMU_SDA_PIN         GPIO_PIN_9

/* CubeMX가 main.c에 만든 핸들 */
extern I2C_HandleTypeDef  hi2c1;
extern I2C_HandleTypeDef  hi2c2;
extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim3;
extern TIM_HandleTypeDef  htim4;
extern TIM_HandleTypeDef  htim5;
extern UART_HandleTypeDef huart2;

static app_hw_status_t s_hw;
static bool            s_all_ok = true;

static volatile bool   s_ctrl_started;   /* ISR가 읽는다 */

/* ---------- 스케줄러 (D-17) ---------- */
typedef struct {
    uint32_t period_ms;
    uint32_t last_ms;
    void   (*fn)(uint32_t now_ms);
} task_t;

static void task_btn(uint32_t now_ms)
{
    Btn_Update(now_ms);
    Bal_TaskButton(now_ms);
}

#if APP_USE_LCD
static void task_lcd(uint32_t now_ms)
{
    (void)now_ms;
    if (!s_hw.lcd) {
        return;
    }
    char line[LCD_COLS + 1u];
    Lcd_Print(0, "BALANCE  stage1");
    snprintf(line, sizeof(line), "IMU:%c ENC:%c M:%c",
             s_hw.imu ? 'O' : 'X', s_hw.enc ? 'O' : 'X', s_hw.motor ? 'O' : 'X');
    Lcd_Print(1, line);
}

static void task_lcd_svc(uint32_t now_ms)
{
    (void)now_ms;
    if (s_hw.lcd) {
        Lcd_Service(LCD_CHARS_PER_CALL);
    }
}
#endif /* APP_USE_LCD */

static task_t s_tasks[] = {
    { PERIOD_BTN_MS,     0u, task_btn },
#if APP_USE_LCD
    { PERIOD_LCD_MS,     0u, task_lcd },
    { PERIOD_LCD_SVC_MS, 0u, task_lcd_svc },
#endif
    { PERIOD_BAL_LOG_MS, 0u, Bal_TaskLog },
    { PERIOD_STAT_MS,    0u, Bal_TaskStat },
    { PERIOD_LED_MS,     0u, Bal_TaskLed },
    { PERIOD_TUNE_MS,    0u, Tune_Task },
};

#define TASK_COUNT  (sizeof(s_tasks) / sizeof(s_tasks[0]))

/* ---------- 초기화 보고 (D-24) ---------- */
static void report(const char *name, bool ok)
{
    Log_Printf("# INIT %-6s %s\r\n", name, ok ? "OK" : "FAIL");
    if (!ok) {
        s_all_ok = false;
    }
}

/* 초기화 실패 시 진단용: 버스에서 응답하는 7비트 주소를 모두 찍는다. */
static void i2c_scan(I2C_HandleTypeDef *hi2c, const char *bus)
{
    char line[160];
    int  n = snprintf(line, sizeof(line), "#   %s scan:", bus);
    int  found = 0;
    for (uint16_t a = 0x08; a <= 0x77; a++) {
        if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(a << 1), 1, 2) == HAL_OK) {
            if (n < (int)sizeof(line) - 6) {
                n += snprintf(line + n, sizeof(line) - (size_t)n, " 0x%02X", a);
            }
            found++;
        }
    }
    Log_Printf("%s%s\r\n", line, found ? "" : " (no device - check SDA/SCL/VCC/GND, pull-ups)");
}

static void log_imu_bus(int8_t r)
{
    if (r == IMU_BUS_FREE) {
        Log_Printf("# IMU bus check: free (no lock-up)\r\n");
    } else if (r > 0) {
        Log_Printf("# IMU bus LOCK-UP cleared: SDA released after %d SCL clocks\r\n", (int)r);
    } else if (r == IMU_BUS_SDA_STUCK) {
        Log_Printf("# IMU bus STUCK: SDA still low after 9 clocks (wiring/power/sensor)\r\n");
    } else {
        Log_Printf("# IMU bus STUCK: SCL low when released (short or no pull-up)\r\n");
    }
}

static void init_imu(void)
{
    const imu_hw_t hw = {
        .hi2c     = &hi2c1,
        .scl_port = IMU_SCL_PORT, .scl_pin = IMU_SCL_PIN,
        .sda_port = IMU_SDA_PORT, .sda_pin = IMU_SDA_PIN,
    };
    imu_status_t st = Imu_Init(&hw, IMU_I2C_ADDR);
    s_hw.imu_bus = Imu_GetLastBusResult();
    log_imu_bus(s_hw.imu_bus);
    switch (st) {
    case IMU_OK:
        report("imu", true);
        break;
    case IMU_WARN_ID:
        report("imu", true);
        Log_Printf("#   imu WHO_AM_I=0x%02X (expected 0x68, compatible chip?)\r\n", Imu_GetWhoAmI());
        break;
    case IMU_ERR_NOACK:
        report("imu", false);
        Log_Printf("#   imu no ACK at 0x%02X on I2C1 (PB8/PB9)\r\n", IMU_I2C_ADDR);
        i2c_scan(&hi2c1, "I2C1");
        return;
    default:
        report("imu", false);
        Log_Printf("#   imu ACK ok but register access failed (status %d)\r\n", (int)st);
        return;
    }
    s_hw.imu = true;

    Log_Printf("# IMU gyro calibration: keep robot still...\r\n");
    if (Imu_CalibrateGyro(GYRO_CAL_SAMPLES)) {
        float b[3];
        Imu_GetGyroBias(b);
        Log_Printf("# IMU gyro bias [LSB] x=%ld y=%ld z=%ld\r\n",
                   (long)b[0], (long)b[1], (long)b[2]);
    } else {
        /* D-58: 영점 없이 돌리면 자이로 바이어스만큼 각도가 계속 흘러 넘어진다. 밸런싱을 막는다 */
        s_hw.imu = false;
        Log_Printf("# IMU gyro calibration FAILED (read errors) -> balancing disabled, reset with robot still\r\n");
    }
}

#if APP_USE_LCD
static void init_lcd(void)
{
    s_hw.lcd = Lcd_Init(&hi2c2);
    report("lcd", s_hw.lcd);
    if (s_hw.lcd) {
        Log_Printf("#   lcd at 0x%02X on I2C2\r\n", Lcd_GetAddr());
    } else {
        Log_Printf("#   lcd no ACK at 0x27/0x3F on I2C2 (PB10/PB3)\r\n");
        i2c_scan(&hi2c2, "I2C2");
    }
}
#endif /* APP_USE_LCD */

void App_Init(void)
{
    /* 리셋 원인은 맨 먼저 읽는다 (읽으면서 플래그를 지운다) */
    uint32_t    csr   = 0u;
    sys_reset_t cause = Sys_ReadResetCause(&csr);

    /* LED 먼저: 아래 모듈이 실패해도 표시 수단이 있도록 */
    s_hw.led = Led_Init(LED_STATUS, LED_STATUS_GPIO_Port, LED_STATUS_Pin, true)
            && Led_Init(LED_WARN,   LED_WARN_GPIO_Port,   LED_WARN_Pin,   true)
            && Led_Init(LED_BOARD,  LD2_GPIO_Port,        LD2_Pin,        true);

    s_hw.log = Log_Init(&huart2);
    Log_Printf("\r\n# ==== TP_Auto_Balancing_Robot (balance) ====\r\n");
    Log_Printf("# RESET cause=%s CSR=0x%08lX BOR=%s\r\n", Sys_ResetName(cause),
               (unsigned long)csr, Sys_BorName(Sys_GetBorLevelRaw()));
    report("led", s_hw.led);

    s_hw.btn = Btn_Init(BTN_1,  BTN1_GPIO_Port, BTN1_Pin, true, BTN_DEBOUNCE_MS)
            && Btn_Init(BTN_2,  BTN2_GPIO_Port, BTN2_Pin, true, BTN_DEBOUNCE_MS)
            && Btn_Init(BTN_3,  BTN3_GPIO_Port, BTN3_Pin, true, BTN_DEBOUNCE_MS)
            && Btn_Init(BTN_B1, B1_GPIO_Port,   B1_Pin,   true, BTN_DEBOUNCE_MS);
    report("btn", s_hw.btn);

    const motor_hw_t left = {
        .htim = &htim1, .channel = TIM_CHANNEL_1,
        .in_a_port = MOTOR_L_IN1_GPIO_Port, .in_a_pin = MOTOR_L_IN1_Pin,
        .in_b_port = MOTOR_L_IN2_GPIO_Port, .in_b_pin = MOTOR_L_IN2_Pin,
    };
    const motor_hw_t right = {
        .htim = &htim1, .channel = TIM_CHANNEL_2,
        .in_a_port = MOTOR_R_IN3_GPIO_Port, .in_a_pin = MOTOR_R_IN3_Pin,
        .in_b_port = MOTOR_R_IN4_GPIO_Port, .in_b_pin = MOTOR_R_IN4_Pin,
    };
    s_hw.motor = Motor_Init(MOTOR_LEFT, &left) && Motor_Init(MOTOR_RIGHT, &right);
    report("motor", s_hw.motor);

    s_hw.enc = Encoder_Init(ENC_LEFT, &htim3) && Encoder_Init(ENC_RIGHT, &htim4);
    report("enc", s_hw.enc);

#if APP_USE_LCD
    init_lcd();   /* IMU 보정(~0.75s) 동안 LCD가 먼저 켜지도록 */
    if (s_hw.lcd) {
        Lcd_Print(0, "Init...");
        Lcd_Print(1, "Keep still");
        Lcd_Service(LCD_ROWS * LCD_COLS);
    }
#else
    Log_Printf("# INIT lcd    SKIP (APP_USE_LCD=0)\r\n");
#endif
    init_imu();

    if (!s_all_ok) {
        Log_Printf("# INIT some modules FAILED (see above). Failed modules are skipped.\r\n");
    }

    Bal_Init(&s_hw);
    Tune_Init();

    uint32_t now = HAL_GetTick();
    for (uint32_t i = 0; i < TASK_COUNT; i++) {
        s_tasks[i].last_ms = now;
    }

    /* 제어 ISR은 모든 초기화가 끝난 뒤 맨 마지막에 시작한다 (NEW_PROJECT.md 5장) */
    s_ctrl_started = (HAL_TIM_Base_Start_IT(&htim5) == HAL_OK);
    report("ctrl", s_ctrl_started);
}

void App_Loop(void)
{
    uint32_t now = HAL_GetTick();
    for (uint32_t i = 0; i < TASK_COUNT; i++) {
        if ((now - s_tasks[i].last_ms) >= s_tasks[i].period_ms) {
            s_tasks[i].last_ms = now;
            s_tasks[i].fn(now);
        }
    }
}

/* ---------- HAL 콜백 라우팅 ---------- */
void App_OnUartTxCplt(UART_HandleTypeDef *huart)
{
    Log_TxCpltCallback(huart);
}

void App_OnUartRxCplt(UART_HandleTypeDef *huart)
{
    Log_RxCpltCallback(huart);
}

void App_OnUartError(UART_HandleTypeDef *huart)
{
    Log_ErrorCallback(huart);
}

void App_OnGpioExti(uint16_t pin)
{
    if (pin == US_ECHO_Pin) {
        Us_EchoIsr();   /* Us_Init 전에는 무시된다 (D-21) */
    }
}

void App_OnTimPeriod(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM5) {
        return;
    }
    if (s_ctrl_started) {
        Bal_ControlIsr();
    }
}

#ifdef HAL_ADC_MODULE_ENABLED
/* ADC1은 남겨 두었지만 1단계에서는 시작하지 않는다 (배터리 감시 예정, NEW_PROJECT.md 1장) */
void App_OnAdcHalf(ADC_HandleTypeDef *hadc)
{
    Vmon_OnHalf(hadc);
}

void App_OnAdcFull(ADC_HandleTypeDef *hadc)
{
    Vmon_OnFull(hadc);
}

void App_OnAdcError(ADC_HandleTypeDef *hadc)
{
    Vmon_OnError(hadc);
}
#endif
