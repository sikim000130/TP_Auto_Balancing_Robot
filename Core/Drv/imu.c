/**
 * @file    imu.c
 */
#include "imu.h"
#include <math.h>

/* ---------- 장착 방향 (센서 축 기준, 부호 포함) ----------
 * k_up : 로봇이 똑바로 섰을 때 위를 향하는 센서 축
 * k_fwd: 로봇 앞쪽을 향하는 센서 축
 * 현재값 (D-51): GY-521 수평 장착(칩 면 위), 위에서 봤을 때 90° 돌려 붙임.
 *   -> +Z가 위, 앞뒤 방향은 Y축 (+Y가 앞이라고 가정).
 * 확인: 로봇을 세우면 "# ATT ... g=+Z", 앞으로 기울이면 pitch가 +로 커져야 한다.
 *   pitch가 −로 감 -> k_fwd = {0,-1,0}  (또는 IMU_PITCH_INVERT 1, 같은 효과)
 *   기울여도 pitch가 거의 안 변함 -> 앞뒤가 X축 -> k_fwd = {±1,0,0}
 * (이력: 원본 기본값 k_fwd=+X, D-49 수직 가정 k_up=+Y/k_fwd=+Z는 잘못 이해한 것으로 대체됨)
 */
static const int8_t k_up[3]  = { 0, 0, +1 };
static const int8_t k_fwd[3] = { 0, +1, 0 };
#define IMU_PITCH_INVERT  0

/* ---------- 레지스터 ---------- */
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

#define I2C_TIMEOUT_MS    5u
#define RAD2DEG           57.29577951f

#define BUS_MAX_CLOCKS    9

static imu_hw_t           s_hw;
static I2C_HandleTypeDef *s_hi2c;
static int8_t             s_bus_last = IMU_BUS_FREE;
static uint32_t           s_bus_fix_count;
static uint16_t           s_addr;      /* HAL 형식 (7비트 << 1) */
static uint8_t            s_whoami;
static float              s_bias[3];   /* 자이로 영점 [LSB] */
static int8_t             s_right[3];  /* 피치 회전축 = up × fwd */
static int8_t             s_fwd[3];    /* INVERT 적용된 fwd */

static bool write_reg(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(s_hi2c, s_addr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS) == HAL_OK;
}

static bool read_regs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(s_hi2c, s_addr, reg, I2C_MEMADD_SIZE_8BIT, buf, len, I2C_TIMEOUT_MS) == HAL_OK;
}

static float dot3(const int8_t a[3], float x, float y, float z)
{
    return (float)a[0] * x + (float)a[1] * y + (float)a[2] * z;
}

/* ---------- I2C 버스 락업 복구 (D-36, D-43) ----------
 * 슬레이브가 바이트 중간에서 멈추면 SDA를 LOW로 붙잡는다. STM32 쪽 I2C 재초기화로는 풀리지 않으므로
 * SCL을 GPIO로 직접 흔들어 슬레이브가 남은 비트를 내보내게 한 뒤 STOP을 만든다.
 */
static void bus_delay(void)
{
    /* 약 5~10us (100MHz, 최적화 수준에 따라 다름). I2C는 최저 속도 제한이 없으므로 느려도 된다. */
    for (volatile uint32_t i = 0; i < (SystemCoreClock / 1000000u) * 2u; i++) {
    }
}

static void scl(GPIO_PinState s) { HAL_GPIO_WritePin(s_hw.scl_port, s_hw.scl_pin, s); bus_delay(); }
static void sda(GPIO_PinState s) { HAL_GPIO_WritePin(s_hw.sda_port, s_hw.sda_pin, s); bus_delay(); }
static bool sda_high(void) { return HAL_GPIO_ReadPin(s_hw.sda_port, s_hw.sda_pin) == GPIO_PIN_SET; }
static bool scl_high(void) { return HAL_GPIO_ReadPin(s_hw.scl_port, s_hw.scl_pin) == GPIO_PIN_SET; }

/* 반환: IMU_BUS_FREE / 1..9 / IMU_BUS_SDA_STUCK / IMU_BUS_SCL_STUCK. 끝나면 I2C를 다시 초기화해 둔다. */
static int8_t bus_recover(void)
{
    int8_t result;

    /* 1) I2C 끄기: MspDeInit이 핀을 I2C 기능에서 풀어 준다 */
    (void)HAL_I2C_DeInit(s_hi2c);

    /* 2) SCL·SDA를 오픈드레인 출력(HIGH = 놓음)으로. 외부 풀업이 HIGH를 만든다. 출력 모드에서도 IDR로 실제 레벨을 읽을 수 있다 */
    GPIO_InitTypeDef g = { 0 };
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(s_hw.scl_port, s_hw.scl_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(s_hw.sda_port, s_hw.sda_pin, GPIO_PIN_SET);
    g.Pin = s_hw.scl_pin;
    HAL_GPIO_Init(s_hw.scl_port, &g);
    g.Pin = s_hw.sda_pin;
    HAL_GPIO_Init(s_hw.sda_port, &g);
    bus_delay();

    if (!scl_high()) {
        result = IMU_BUS_SCL_STUCK;
    } else {
        /* 3) SDA가 풀릴 때까지 SCL 클럭 (최대 9번: 바이트 8비트 + ACK) */
        int8_t clocks = 0;
        while (!sda_high() && clocks < BUS_MAX_CLOCKS) {
            scl(GPIO_PIN_RESET);
            scl(GPIO_PIN_SET);
            clocks++;
        }
        result = sda_high() ? clocks : IMU_BUS_SDA_STUCK;

        /* 4) STOP 조건: SCL HIGH 동안 SDA LOW -> HIGH */
        scl(GPIO_PIN_RESET);
        sda(GPIO_PIN_RESET);
        scl(GPIO_PIN_SET);
        sda(GPIO_PIN_SET);
    }

    /* 5) I2C 다시 켜기: MspInit이 핀을 I2C(AF4)로 되돌리고, HAL_I2C_Init이 SWRST로 BUSY 플래그도 지운다 */
    (void)HAL_I2C_Init(s_hi2c);

    if (result != IMU_BUS_FREE) {
        s_bus_fix_count++;
    }
    s_bus_last = result;
    return result;
}

/* 센서 리셋 + 측정 설정 (약 110ms 블로킹) */
static bool configure(void)
{
    bool ok = write_reg(REG_PWR_MGMT_1, 0x80);          /* 리셋 */
    HAL_Delay(100);
    ok = ok && write_reg(REG_PWR_MGMT_1, 0x01);         /* 깨우기, 클럭 = 자이로 X PLL */
    HAL_Delay(10);
    ok = ok && write_reg(REG_SMPLRT_DIV, 0x00);         /* 1kHz / (1+0) */
    ok = ok && write_reg(REG_CONFIG, 0x03);             /* DLPF 44Hz */
    ok = ok && write_reg(REG_GYRO_CONFIG, 0x08);        /* ±500 dps */
    ok = ok && write_reg(REG_ACCEL_CONFIG, 0x08);       /* ±4 g */
    return ok;
}

imu_status_t Imu_Init(const imu_hw_t *hw, uint8_t addr7)
{
    if (hw == NULL || hw->hi2c == NULL || hw->scl_port == NULL || hw->sda_port == NULL) {
        return IMU_ERR_ARG;
    }
    s_hw   = *hw;
    s_hi2c = hw->hi2c;
    s_addr = (uint16_t)(addr7 << 1);

    /* 부팅 직전 리셋이 I2C 읽기 도중이었다면 센서가 SDA를 붙잡고 있을 수 있다 (D-36 증상 1) */
    (void)bus_recover();

    /* 축 계산: 앞으로 기울면 up이 fwd 쪽으로 돈다 -> 회전축 = up × fwd */
    for (int i = 0; i < 3; i++) {
        s_fwd[i] = IMU_PITCH_INVERT ? (int8_t)-k_fwd[i] : k_fwd[i];
    }
    s_right[0] = (int8_t)(k_up[1] * s_fwd[2] - k_up[2] * s_fwd[1]);
    s_right[1] = (int8_t)(k_up[2] * s_fwd[0] - k_up[0] * s_fwd[2]);
    s_right[2] = (int8_t)(k_up[0] * s_fwd[1] - k_up[1] * s_fwd[0]);

    if (HAL_I2C_IsDeviceReady(s_hi2c, s_addr, 3, 10) != HAL_OK) {
        return IMU_ERR_NOACK;
    }
    if (!read_regs(REG_WHO_AM_I, &s_whoami, 1)) {
        return IMU_ERR_BUS;
    }
    if (!configure()) {
        return IMU_ERR_BUS;
    }
    s_bias[0] = s_bias[1] = s_bias[2] = 0.0f;
    return (s_whoami == 0x68) ? IMU_OK : IMU_WARN_ID;
}

bool Imu_Recover(void)
{
    if (s_hi2c == NULL) {
        return false;
    }
    /* 버스 복구(슬레이브가 붙잡은 SDA 해제 + I2C 재초기화) 후 센서 재설정. 영점 보정값은 유지 (D-43) */
    int8_t bus = bus_recover();
    if (bus < 0) {
        return false;
    }
    if (HAL_I2C_IsDeviceReady(s_hi2c, s_addr, 2, 5) != HAL_OK) {
        return false;
    }
    return configure();
}

uint8_t Imu_GetWhoAmI(void)
{
    return s_whoami;
}

int8_t Imu_GetLastBusResult(void)
{
    return s_bus_last;
}

uint32_t Imu_GetBusFixCount(void)
{
    return s_bus_fix_count;
}

bool Imu_Read(imu_raw_t *out)
{
    uint8_t b[14];
    if (s_hi2c == NULL || out == NULL || !read_regs(REG_ACCEL_XOUT_H, b, sizeof(b))) {
        return false;
    }
    out->ax   = (int16_t)((b[0]  << 8) | b[1]);
    out->ay   = (int16_t)((b[2]  << 8) | b[3]);
    out->az   = (int16_t)((b[4]  << 8) | b[5]);
    out->temp = (int16_t)((b[6]  << 8) | b[7]);
    out->gx   = (int16_t)((b[8]  << 8) | b[9]);
    out->gy   = (int16_t)((b[10] << 8) | b[11]);
    out->gz   = (int16_t)((b[12] << 8) | b[13]);
    return true;
}

bool Imu_CalibrateGyro(uint32_t samples)
{
    if (samples == 0u) {
        return false;
    }
    float sum[3] = { 0.0f, 0.0f, 0.0f };
    uint32_t n = 0;
    imu_raw_t r;
    for (uint32_t i = 0; i < samples; i++) {
        if (Imu_Read(&r)) {
            sum[0] += r.gx;
            sum[1] += r.gy;
            sum[2] += r.gz;
            n++;
        }
        HAL_Delay(1);
    }
    if (n < samples / 2u) {
        return false;   /* 읽기 실패가 너무 많음 */
    }
    for (int i = 0; i < 3; i++) {
        s_bias[i] = sum[i] / (float)n;
    }
    return true;
}

void Imu_GetGyroBias(float bias[3])
{
    bias[0] = s_bias[0];
    bias[1] = s_bias[1];
    bias[2] = s_bias[2];
}

float Imu_PitchAccelDeg(const imu_raw_t *r)
{
    /* 측정 가속도(비력)는 위쪽 +1g. 앞으로 θ 기울면 a_fwd = -sinθ, a_up = cosθ */
    float a_up  = dot3(k_up,  r->ax, r->ay, r->az);
    float a_fwd = dot3(s_fwd, r->ax, r->ay, r->az);
    return atan2f(-a_fwd, a_up) * RAD2DEG;
}

float Imu_PitchRateDps(const imu_raw_t *r)
{
    float g = dot3(s_right, (float)r->gx - s_bias[0],
                            (float)r->gy - s_bias[1],
                            (float)r->gz - s_bias[2]);
    return g / IMU_GYRO_LSB_PER_DPS;
}

static void axis_name(const int8_t v[3], char *out)
{
    static const char k_axis[3] = { 'X', 'Y', 'Z' };
    out[0] = '?';
    out[1] = '?';
    for (int i = 0; i < 3; i++) {
        if (v[i] != 0) {
            out[0] = (v[i] > 0) ? '+' : '-';
            out[1] = k_axis[i];
        }
    }
}

const char *Imu_MountName(void)
{
    static char s[] = "up=?? fwd=?? inv=?";
    axis_name(k_up, &s[3]);
    axis_name(k_fwd, &s[10]);
    s[17] = IMU_PITCH_INVERT ? '1' : '0';
    return s;
}