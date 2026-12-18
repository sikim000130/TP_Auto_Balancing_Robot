/**
 * @file    imu.h
 * @brief   MPU-6050 드라이버 (I2C, 블로킹 읽기).
 *
 * 설정: 가속도 ±4g (8192 LSB/g), 자이로 ±500dps (65.5 LSB/dps), DLPF 44Hz, 샘플 1kHz.
 * 피치 + = 앞으로 기울어짐. 장착 방향은 imu.c의 k_up / k_fwd, 부호는 IMU_PITCH_INVERT.
 */
#ifndef IMU_H
#define IMU_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define IMU_ACCEL_LSB_PER_G   8192.0f
#define IMU_GYRO_LSB_PER_DPS  65.5f

typedef struct {
    int16_t ax, ay, az;
    int16_t temp;
    int16_t gx, gy, gz;
} imu_raw_t;

typedef enum {
    IMU_OK = 0,
    IMU_WARN_ID,     /* 응답은 하지만 WHO_AM_I가 0x68이 아님 (호환 칩). 설정은 진행함 */
    IMU_ERR_ARG,
    IMU_ERR_NOACK,   /* 주소에서 응답 없음 (배선/전원/주소 확인) */
    IMU_ERR_BUS,     /* 응답은 했지만 레지스터 읽기/쓰기 실패 */
} imu_status_t;

/** I2C 핸들과 버스 복구용 SCL/SDA 핀 (D-14: 핀은 app.c에서 넘긴다, D-43). */
typedef struct {
    I2C_HandleTypeDef *hi2c;
    GPIO_TypeDef      *scl_port;
    uint16_t           scl_pin;
    GPIO_TypeDef      *sda_port;
    uint16_t           sda_pin;
} imu_hw_t;

/* 버스 복구 결과 (Imu_GetLastBusResult) */
#define IMU_BUS_FREE         0    /* SDA가 이미 HIGH: 락업 없음 */
                                  /* 1..9: SDA를 풀기 위해 준 SCL 클럭 수 (락업이 있었고 풀림) */
#define IMU_BUS_SDA_STUCK   (-1)  /* 9클럭 뒤에도 SDA LOW: 배선·전원·센서 고장 */
#define IMU_BUS_SCL_STUCK   (-2)  /* SCL을 놓아도 LOW: SCL 단락 또는 풀업 없음 */

/** 시작할 때 항상 I2C 버스 복구(SCL 최대 9클럭 + STOP + I2C 재초기화)를 먼저 한다 (D-36, D-43). */
imu_status_t Imu_Init(const imu_hw_t *hw, uint8_t addr7);
/** 연속 읽기 실패 후 복구: 버스 복구 + 센서 재설정 (약 120ms 블로킹, ISR에서 부르지 말 것). 영점은 유지. */
bool         Imu_Recover(void);
uint8_t      Imu_GetWhoAmI(void);
/** 마지막 버스 복구 결과 (IMU_BUS_* 또는 1..9). */
int8_t       Imu_GetLastBusResult(void);
/** 락업을 풀었거나(클럭 1회 이상) 못 푼 복구 횟수 누적. */
uint32_t     Imu_GetBusFixCount(void);

/** 14바이트 연속 읽기 (400kHz에서 약 0.4ms). */
bool  Imu_Read(imu_raw_t *out);

/** 자이로 영점: samples개 평균 (약 samples × 1.5ms 블로킹). 로봇이 정지해 있어야 한다. */
bool  Imu_CalibrateGyro(uint32_t samples);
void  Imu_GetGyroBias(float bias[3]);

/** 가속도로 구한 피치 [deg] (로봇 좌표계, 부호 규칙 적용). */
float Imu_PitchAccelDeg(const imu_raw_t *r);
/** 피치 각속도 [deg/s] (영점 보정 적용). 가속도 피치와 같은 부호 규칙. */
float Imu_PitchRateDps(const imu_raw_t *r);
/** 장착 방향 설정을 글자로 (예: "up=+Y fwd=+Z inv=0"). 부팅 로그용. */
const char *Imu_MountName(void);

#endif /* IMU_H */
