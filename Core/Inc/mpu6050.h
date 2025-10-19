// mpu6050.h
#ifndef MPU6050_H
#define MPU6050_H
#ifdef __cplusplus
extern "C"
{
#endif

#include "stdint.h"
#include "stdbool.h"
#include "stm32f1xx_hal.h"

#define MPU6050_ADDR_AD0_LOW (0x68U << 1)
#define MPU6050_ADDR_AD0_HIGH (0x69U << 1)

#define MPU6050_REG_SMPLRT_DIV 0x19
#define MPU6050_REG_CONFIG 0x1A
#define MPU6050_REG_GYRO_CONFIG 0x1B
#define MPU6050_REG_ACCEL_CONFIG 0x1C
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_GYRO_XOUT_H 0x43
#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_WHO_AM_I 0x75

    typedef enum
    {
        MPU6050_DLPF_260HZ = 0,
        MPU6050_DLPF_184HZ = 1,
        MPU6050_DLPF_94HZ = 2,
        MPU6050_DLPF_44HZ = 3,
        MPU6050_DLPF_21HZ = 4,
        MPU6050_DLPF_10HZ = 5,
        MPU6050_DLPF_5HZ = 6
    } mpu6050_dlpf_t;

    typedef enum
    {
        MPU6050_GYRO_FS_250DPS = 0,  // 131 LSB/dps
        MPU6050_GYRO_FS_500DPS = 1,  // 65.5
        MPU6050_GYRO_FS_1000DPS = 2, // 32.8
        MPU6050_GYRO_FS_2000DPS = 3  // 16.4
    } mpu6050_gyro_fs_t;

    typedef enum
    {
        MPU6050_ACCEL_FS_2G = 0, // 16384 LSB/g
        MPU6050_ACCEL_FS_4G = 1, // 8192
        MPU6050_ACCEL_FS_8G = 2, // 4096
        MPU6050_ACCEL_FS_16G = 3 // 2048
    } mpu6050_accel_fs_t;

    typedef struct
    {
        int16_t ax, ay, az;
        int16_t temp;
        int16_t gx, gy, gz;
    } mpu6050_raw_t;

    typedef struct
    {
        float ax_g, ay_g, az_g;
        float gx_dps, gy_dps, gz_dps;
        float temp_c;
    } mpu6050_data_t;

    typedef struct {
        I2C_HandleTypeDef *hi2c;
        uint16_t dev_addr;
        mpu6050_gyro_fs_t  gyro_fs;
        mpu6050_accel_fs_t accel_fs;
        mpu6050_dlpf_t     dlpf;
        uint16_t sample_hz;
        uint32_t i2c_timeout_ms;

        // === 기존 Y 각도용 ===
        float   angleY_deg;
        float   gyroBiasY_dps;
        float   calmThDps;
        uint32_t last_us;
        bool    dwt_ready;

        // === RPY용 자이로 바이어스 ===
        float   gyroBiasX_dps;
        float   gyroBiasZ_dps;

        // === Yaw 전용 추가 필드 ===
        float   bias_rho;         // 정지 시 바이어스 EMA 비율
        float   yaw_leak_tau_s;   // Leaky integrator 시간상수(초)
        float   yaw_deg;          // 적분된 yaw 각도
    } mpu6050_t;

    // === RPY 상태 ===
    typedef struct {
      float roll_deg;   // X
      float pitch_deg;  // Y
      float yaw_deg;    // Z (mag없음: gyro 적분만)
    } mpu6050_att_t;

    // Kalman 1D 상태(각 축 독립)
    typedef struct {
      float angle;   // 추정 각도
      float bias;    // 자이로 바이어스 추정
      float P[2][2]; // 공분산
      float Q_angle, Q_bias, R_measure; // 튜닝 파라미터
    } mpu6050_kf_t;

    // 드라이버 핸들(mpu6050_t)에 아래 필드가 이미 없으면 추가
    // float   gyroBiasX_dps, gyroBiasY_dps, gyroBiasZ_dps;
    // uint32_t last_us; bool dwt_ready; uint16_t sample_hz; 등은 앞서 추가한 그대로 사용

    // === 새 API: Complementary ===
    bool  mpu6050_begin_rpy_complementary(mpu6050_t *m, float alpha, uint16_t calib_samples);
    void  mpu6050_update_rpy_complementary(mpu6050_t *m, mpu6050_att_t *att);

    // === 새 API: Kalman (1D × 2축: roll/pitch) ===
    void  mpu6050_kf_init(mpu6050_kf_t *kf, float Q_angle, float Q_bias, float R_measure);
    float mpu6050_kf_update(mpu6050_kf_t *kf, float angle_meas, float gyro_rate, float dt);

    // Kalman용 시작/업데이트(roll/pitch만 Kalman, yaw는 자이로 적분)
    bool  mpu6050_begin_rpy_kalman(mpu6050_t *m, mpu6050_kf_t *kf_roll, mpu6050_kf_t *kf_pitch,
                                   uint16_t calib_samples);
    void  mpu6050_update_rpy_kalman(mpu6050_t *m, mpu6050_kf_t *kf_roll, mpu6050_kf_t *kf_pitch,
                                    mpu6050_att_t *att);


    // Yaw 전용 API
    bool  mpu6050_begin_yaw_only(mpu6050_t *m,
                                 float calmThDps,      // 정지 판정 임계 dps(예 0.8)
                                 uint16_t calib_samples, // 초기 바이어스 평균 샘플 수
                                 float bias_rho,       // 온라인 바이어스 EMA 비율 (예 0.002)
                                 float leak_tau_s);    // 누설 시간상수(초), 0=없음

    void  mpu6050_update_yaw_only(mpu6050_t *m);       // 루프에서 호출
    void  mpu6050_reset_yaw(mpu6050_t *m);




    // ===== 기본 드라이버 =====
    bool mpu6050_init(mpu6050_t *m,
                      I2C_HandleTypeDef *hi2c,
                      uint16_t dev_addr_8bit,
                      mpu6050_gyro_fs_t gyro_fs,
                      mpu6050_accel_fs_t accel_fs,
                      mpu6050_dlpf_t dlpf,
                      uint16_t sample_rate_hz);

    bool mpu6050_read_raw(mpu6050_t *m, mpu6050_raw_t *out);
    bool mpu6050_read_conv(mpu6050_t *m, mpu6050_data_t *out);
    bool mpu6050_set_dlpf(mpu6050_t *m, mpu6050_dlpf_t dlpf);
    bool mpu6050_set_gyro_fs(mpu6050_t *m, mpu6050_gyro_fs_t fs);
    bool mpu6050_set_accel_fs(mpu6050_t *m, mpu6050_accel_fs_t fs);
    bool mpu6050_set_sample_rate(mpu6050_t *m, uint16_t hz);
    uint8_t mpu6050_whoami(mpu6050_t *m);

    // ===== [추가] Y-각도 적분 API =====
    // Arduino Mpu6050AngleY와 동등 기능
    bool mpu6050_begin_angleY(mpu6050_t *m, float calmThDps, uint16_t calib_samples);
    void mpu6050_update_angleY(mpu6050_t *m); // 루프에서 주기적으로 호출
    void mpu6050_reset_angleY(mpu6050_t *m);
    float mpu6050_angleY_deg(mpu6050_t *m);
    float mpu6050_angleY_deg360(mpu6050_t *m);
    float mpu6050_getGyroBiasY(mpu6050_t *m);
    void mpu6050_setCalmThreshold(mpu6050_t *m, float dps);

#ifdef __cplusplus
}
#endif
#endif
