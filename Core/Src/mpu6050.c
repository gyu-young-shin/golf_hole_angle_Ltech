// mpu6050.c
#include "mpu6050.h"
#include "string.h"
#include "math.h"

#define WHOAMI_EXPECTED_6050 0x68
#define WHOAMI_EXPECTED_6500 0x70
#define DEFAULT_I2C_TIMEOUT 100U

// 튜닝 파라미터
#define CF_ALPHA_100HZ 0.98f // 100 Hz에서 자이로 가중치
#define CF_ALPHA_50HZ 0.95f  // 50 Hz 근처면 이쪽
#define ACC_1G 9.80665f

//static float rad2deg(float r) { return r * (180.0f / 3.1415926535f); }
//static float fast_atan2f(float y, float x) { return atanf(y / x) + ((x < 0) ? ((y >= 0) ? 3.1415926535f : -3.1415926535f) : 0); } // 일반 atan2f 써도 됨

// ===== 내부 헬퍼 =====
static bool _write8(mpu6050_t *m, uint8_t reg, uint8_t val)
{
    return (HAL_I2C_Mem_Write(m->hi2c, m->dev_addr, reg, 1, &val, 1, m->i2c_timeout_ms) == HAL_OK);
}
static bool _read(mpu6050_t *m, uint8_t reg, uint8_t *buf, uint16_t len)
{
    return (HAL_I2C_Mem_Read(m->hi2c, m->dev_addr, reg, 1, buf, len, m->i2c_timeout_ms) == HAL_OK);
}
uint8_t mpu6050_whoami(mpu6050_t *m)
{
    uint8_t v = 0;
    _read(m, MPU6050_REG_WHO_AM_I, &v, 1);
    return v;
}

static float _gyro_lsb_per_dps(mpu6050_gyro_fs_t fs)
{
    switch (fs)
    {
    case MPU6050_GYRO_FS_250DPS:
        return 131.0f;
    case MPU6050_GYRO_FS_500DPS:
        return 65.5f;
    case MPU6050_GYRO_FS_1000DPS:
        return 32.8f;
    default:
        return 16.4f; // 2000dps
    }
}
static float _accel_lsb_per_g(mpu6050_accel_fs_t fs)
{
    switch (fs)
    {
    case MPU6050_ACCEL_FS_2G:
        return 16384.0f;
    case MPU6050_ACCEL_FS_4G:
        return 8192.0f;
    case MPU6050_ACCEL_FS_8G:
        return 4096.0f;
    default:
        return 2048.0f; // 16g
    }
}

// ===== DWT 기반 마이크로초 타이머 =====
static void _dwt_init(mpu6050_t *m)
{
#if defined(DWT) && defined(CoreDebug)
    if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk))
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    }
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    m->dwt_ready = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0;
#else
    (void)m;
#endif
}
static uint32_t _micros(mpu6050_t *m)
{
    if (m->dwt_ready)
    {
        // SYSCLK 주파수 기반
        return (uint32_t)(DWT->CYCCNT / (SystemCoreClock / 1000000UL));
    }
    // Fallback: 1ms Tick을 us로
    return HAL_GetTick() * 1000UL;
}

// ===== 기본 초기화 =====
bool mpu6050_set_dlpf(mpu6050_t *m, mpu6050_dlpf_t dlpf)
{
    uint8_t v = (uint8_t)dlpf & 0x07;
    if (!_write8(m, MPU6050_REG_CONFIG, v))
        return false;
    m->dlpf = dlpf;
    return true;
}
bool mpu6050_set_gyro_fs(mpu6050_t *m, mpu6050_gyro_fs_t fs)
{
    uint8_t v = (uint8_t)(fs << 3);
    if (!_write8(m, MPU6050_REG_GYRO_CONFIG, v))
        return false;
    m->gyro_fs = fs;
    return true;
}
bool mpu6050_set_accel_fs(mpu6050_t *m, mpu6050_accel_fs_t fs)
{
    uint8_t v = (uint8_t)(fs << 3);
    if (!_write8(m, MPU6050_REG_ACCEL_CONFIG, v))
        return false;
    m->accel_fs = fs;
    return true;
}
bool mpu6050_set_sample_rate(mpu6050_t *m, uint16_t hz)
{
    uint16_t internal = (m->dlpf == MPU6050_DLPF_260HZ) ? 8000U : 1000U;
    if (hz == 0 || hz > internal)
        hz = internal;
    uint16_t div = (internal / hz);
    if (div)
        div -= 1;
    if (div > 255)
        div = 255;
    if (!_write8(m, MPU6050_REG_SMPLRT_DIV, (uint8_t)div))
        return false;
    m->sample_hz = internal / (div + 1);
    return true;
}

bool mpu6050_init(mpu6050_t *m,
                  I2C_HandleTypeDef *hi2c,
                  uint16_t dev_addr_8bit,
                  mpu6050_gyro_fs_t gyro_fs,
                  mpu6050_accel_fs_t accel_fs,
                  mpu6050_dlpf_t dlpf,
                  uint16_t sample_rate_hz)
{
    memset(m, 0, sizeof(*m));
    m->hi2c = hi2c;
    m->dev_addr = dev_addr_8bit;
    m->i2c_timeout_ms = DEFAULT_I2C_TIMEOUT;

    _dwt_init(m);

    uint8_t who = mpu6050_whoami(m);
    if (!(who == WHOAMI_EXPECTED_6050 || who == WHOAMI_EXPECTED_6500))
    {
        return false;
    }

    // sleep 해제
    if (!_write8(m, MPU6050_REG_PWR_MGMT_1, 0x00))
        return false;
    HAL_Delay(100);

    if (!mpu6050_set_dlpf(m, dlpf))
        return false;
    if (!mpu6050_set_gyro_fs(m, gyro_fs))
        return false;
    if (!mpu6050_set_accel_fs(m, accel_fs))
        return false;

    // 샘플레이트 설정
    if (!mpu6050_set_sample_rate(m, sample_rate_hz))
        return false;
    HAL_Delay(50);

    // 각도/바이어스 상태 초기화
    m->angleY_deg = 0.0f;
    m->gyroBiasY_dps = 0.0f;
    m->calmThDps = 0.0f;
    m->last_us = _micros(m);

    return true;
}

bool mpu6050_read_raw(mpu6050_t *m, mpu6050_raw_t *out)
{
    uint8_t buf[14];
    if (!_read(m, MPU6050_REG_ACCEL_XOUT_H, buf, sizeof(buf)))
        return false;
    out->ax = (int16_t)((buf[0] << 8) | buf[1]);
    out->ay = (int16_t)((buf[2] << 8) | buf[3]);
    out->az = (int16_t)((buf[4] << 8) | buf[5]);
    out->temp = (int16_t)((buf[6] << 8) | buf[7]);
    out->gx = (int16_t)((buf[8] << 8) | buf[9]);
    out->gy = (int16_t)((buf[10] << 8) | buf[11]);
    out->gz = (int16_t)((buf[12] << 8) | buf[13]);
    return true;
}

bool mpu6050_read_conv(mpu6050_t *m, mpu6050_data_t *out)
{
    mpu6050_raw_t r;
    if (!mpu6050_read_raw(m, &r))
        return false;
    float acc_div = _accel_lsb_per_g(m->accel_fs);
    float gyro_div = _gyro_lsb_per_dps(m->gyro_fs);
    out->ax_g = (float)r.ax / acc_div;
    out->ay_g = (float)r.ay / acc_div;
    out->az_g = (float)r.az / acc_div;
    out->gx_dps = (float)r.gx / gyro_div;
    out->gy_dps = (float)r.gy / gyro_div;
    out->gz_dps = (float)r.gz / gyro_div;
    out->temp_c = (float)r.temp / 340.0f + 36.53f;
    return true;
}

// ===== [추가] Arduino Mpu6050AngleY 동등 기능 =====

// 초기화(+ 레지스터 세트 + Y 바이어스 캘리브레이션)
// calmThDps: 데드존 임계(dps), calib_samples: 바이어스 평균 샘플 수
bool mpu6050_begin_angleY(mpu6050_t *m, float calmThDps, uint16_t calib_samples)
{
    // 원 코드 세트: DLPF=3, Gyro=±500dps, Accel=±2g, Sample=1kHz
    if (!mpu6050_set_dlpf(m, MPU6050_DLPF_44HZ))
        return false;
    if (!mpu6050_set_gyro_fs(m, MPU6050_GYRO_FS_500DPS))
        return false;
    if (!mpu6050_set_accel_fs(m, MPU6050_ACCEL_FS_2G))
        return false;
    if (!mpu6050_set_sample_rate(m, 1000))
        return false;
    HAL_Delay(100);
    //-----------------------------------------------------------
    // Y 바이어스 캘리브레이션
    double sum = 0.0;
    uint8_t buf[6];
    float gy_div = _gyro_lsb_per_dps(m->gyro_fs); // 65.5 (±500dps)
    for (uint16_t i = 0; i < calib_samples; i++)
    {
        // GYRO_XOUT_H(0x43)부터 6바이트: X,Y,Z
        if (!_read(m, MPU6050_REG_GYRO_XOUT_H, buf, 6))
            return false;
        int16_t ry = (int16_t)((buf[2] << 8) | buf[3]); // Y
        float gy = ry / gy_div;                         // dps
        sum += gy;
        // 1kHz 기준 1ms 간격 샘플링
        // (필요시 타이머/Delay 미세조정 가능)
        HAL_Delay(1);
    }
    m->gyroBiasY_dps = (float)(sum / (double)calib_samples);

    //-----------------------------------------------------------
    // m->gyroBiasY_dps = 9.800f;

    m->calmThDps = calmThDps;
    m->angleY_deg = 0.0f;
    m->last_us = _micros(m);
    return true;
}

// 주기적으로 호출 → Y축 각속도(보정/데드존) 적분
void mpu6050_update_angleY(mpu6050_t *m)
{
    // dt 계산(us→s)
    uint32_t now = _micros(m);
    float dt = (now >= m->last_us) ? ((now - m->last_us) * 1e-6f)
                                   : (1e-6f);
    if (dt <= 0.0f)
        dt = 1e-6f;
    m->last_us = now;

    // Y 자이로 읽기
    uint8_t buf[6];
    if (!_read(m, MPU6050_REG_GYRO_XOUT_H, buf, 6))
        return;
    int16_t ry = (int16_t)((buf[2] << 8) | buf[3]);

    float gy_div = _gyro_lsb_per_dps(m->gyro_fs);
    float gy = ry / gy_div; // dps
    float gy_corr = gy - m->gyroBiasY_dps;

    // 데드존
    if (fabsf(gy_corr) < m->calmThDps)
        gy_corr = 0.0f;

    // 적분
    m->angleY_deg += gy_corr * dt; // deg
}

void mpu6050_reset_angleY(mpu6050_t *m)
{

    m->angleY_deg = 0.0f;    // 우리가 쓰는 Y각
    m->yaw_deg = 0.0f;       // (있으면) yaw-only도 같이 0
    m->last_us = _micros(m); // ★ 타임스탬프 재기준화 (가장 중요)
    // m->reset_skip = 2;       // ★ 다음 2샘플은 무시(또는 dt=0로 처리)
}
float mpu6050_angleY_deg(mpu6050_t *m) { return m->angleY_deg; }

static float _wrap360(float deg)
{
    float r = fmodf(deg, 360.0f);
    if (r < 0.0f)
        r += 360.0f;
    return r;
}
float mpu6050_angleY_deg360(mpu6050_t *m) { return _wrap360(m->angleY_deg); }

float mpu6050_getGyroBiasY(mpu6050_t *m) { return m->gyroBiasY_dps; }
void mpu6050_setCalmThreshold(mpu6050_t *m, float dps) { m->calmThDps = dps; }

static inline float RAD2DEG(float r) { return r * (180.0f / 3.1415926535f); }

// MPU6050 축 기준(보편적 관례)
// roll  (X축)  = atan2( Ay, Az )
// pitch (Y축)  = atan2(-Ax, sqrt(Ay^2 + Az^2) )
static void _acc_to_rp_deg(float ax_g, float ay_g, float az_g,
                           float *roll_deg, float *pitch_deg)
{
    *roll_deg = RAD2DEG(atan2f(ay_g, az_g));
    *pitch_deg = RAD2DEG(atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)));
}

// dt(us 기반)
static float _dt_seconds(mpu6050_t *m)
{
    uint32_t now = _micros(m);
    float dt = (now >= m->last_us) ? ((now - m->last_us) * 1e-6f) : 1e-6f;
    if (dt <= 0.f)
        dt = 1e-6f;
    m->last_us = now;
    return dt;
}

// 시작: 샘플레이트/범위/DLPF 세팅 + 3축 자이로 바이어스 캘리브레이션 + 초기 roll/pitch
bool mpu6050_begin_rpy_complementary(mpu6050_t *m, float alpha, uint16_t calib_samples)
{
    // 표준 세트
    if (!mpu6050_set_dlpf(m, MPU6050_DLPF_44HZ))
        return false;
    if (!mpu6050_set_gyro_fs(m, MPU6050_GYRO_FS_500DPS))
        return false;
    if (!mpu6050_set_accel_fs(m, MPU6050_ACCEL_FS_2G))
        return false;
    if (!mpu6050_set_sample_rate(m, 200))
        return false; // 100~200 Hz 권장
    HAL_Delay(50);

    // 바이어스 캘리브레이션(정지 상태로!)
    double sx = 0, sy = 0, sz = 0;
    uint8_t g[6];
    float gdiv = _gyro_lsb_per_dps(m->gyro_fs); // 65.5
    for (uint16_t i = 0; i < calib_samples; i++)
    {
        if (!_read(m, MPU6050_REG_GYRO_XOUT_H, g, 6))
            return false;
        int16_t rx = (int16_t)((g[0] << 8) | g[1]);
        int16_t ry = (int16_t)((g[2] << 8) | g[3]);
        int16_t rz = (int16_t)((g[4] << 8) | g[5]);
        sx += rx;
        sy += ry;
        sz += rz;
        HAL_Delay(2); // 약 500 Hz 샘플링 가정
    }
    m->gyroBiasX_dps = (float)(sx / calib_samples) / gdiv;
    m->gyroBiasY_dps = (float)(sy / calib_samples) / gdiv;
    m->gyroBiasZ_dps = (float)(sz / calib_samples) / gdiv;

    // 초기 roll/pitch를 accel로 설정, yaw는 0
    uint8_t raw[6];
    if (!_read(m, MPU6050_REG_ACCEL_XOUT_H, raw, 6))
        return false;
    int16_t axr = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ayr = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t azr = (int16_t)((raw[4] << 8) | raw[5]);
    float adiv = _accel_lsb_per_g(m->accel_fs); // 16384
    float ax = axr / adiv, ay = ayr / adiv, az = azr / adiv;
    float r0, p0;
    _acc_to_rp_deg(ax, ay, az, &r0, &p0);

    // angleY_deg는 기존 Y-전용에서 쓰므로 유지하되, RPY는 별도로 갱신
    m->angleY_deg = 0.0f;
    m->last_us = _micros(m);

    // roll/pitch 초기값을 내부에 저장할 필요는 없고,
    // 업데이트 함수가 내부 state 없이도 동작하므로 호출 쪽에서 att에 유지

    (void)alpha; // 알파는 업데이트에서 사용
    return true;
}

// 주기 갱신: 가속도+자이로 융합으로 roll/pitch, yaw는 자이로 적분
void mpu6050_update_rpy_complementary(mpu6050_t *m, mpu6050_att_t *att)
{
    float dt = _dt_seconds(m);

    uint8_t buf[14];
    if (!_read(m, MPU6050_REG_ACCEL_XOUT_H, buf, sizeof(buf)))
        return;

    int16_t axr = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t ayr = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t azr = (int16_t)((buf[4] << 8) | buf[5]);
    int16_t gxr = (int16_t)((buf[8] << 8) | buf[9]);
    int16_t gyr = (int16_t)((buf[10] << 8) | buf[11]);
    int16_t gzr = (int16_t)((buf[12] << 8) | buf[13]);

    float adiv = _accel_lsb_per_g(m->accel_fs);
    float gdiv = _gyro_lsb_per_dps(m->gyro_fs);

    float ax = axr / adiv, ay = ayr / adiv, az = azr / adiv;
    float gx = gxr / gdiv - m->gyroBiasX_dps; // dps
    float gy = gyr / gdiv - m->gyroBiasY_dps;
    float gz = gzr / gdiv - m->gyroBiasZ_dps;

    // accel로부터 절대 roll/pitch (deg)
    float roll_acc, pitch_acc;
    _acc_to_rp_deg(ax, ay, az, &roll_acc, &pitch_acc);

    // 샘플링 주파수에 따라 alpha(자이로 가중치) 선택/고정
    const float alpha = (m->sample_hz >= 180 ? 0.98f : 0.95f);

    // Complementary
    // roll(t)  = α*(roll(t-1)+gx*dt)   + (1-α)*roll_acc
    // pitch(t) = α*(pitch(t-1)+gy*dt)  + (1-α)*pitch_acc
    att->roll_deg = alpha * (att->roll_deg + gx * dt) + (1.0f - alpha) * roll_acc;
    att->pitch_deg = alpha * (att->pitch_deg + gy * dt) + (1.0f - alpha) * pitch_acc;

    // yaw: mag 없음 → 자이로 적분만 (드리프트 존재)
    att->yaw_deg += gz * dt;
}

void mpu6050_kf_init(mpu6050_kf_t *k, float Q_angle, float Q_bias, float R_measure)
{
    memset(k, 0, sizeof(*k));
    k->Q_angle = Q_angle;     // 예: 0.001
    k->Q_bias = Q_bias;       // 예: 0.003
    k->R_measure = R_measure; // 예: 0.03
}

// 표준 1D 칼만 (각도-meas, 자이로 rate, dt)
float mpu6050_kf_update(mpu6050_kf_t *k, float angle_meas, float rate, float dt)
{
    // 1) 예측
    k->angle += dt * (rate - k->bias);
    k->P[0][0] += dt * (dt * k->P[1][1] - k->P[0][1] - k->P[1][0] + k->Q_angle);
    k->P[0][1] -= dt * k->P[1][1];
    k->P[1][0] -= dt * k->P[1][1];
    k->P[1][1] += k->Q_bias * dt;

    // 2) 갱신
    float S = k->P[0][0] + k->R_measure;
    float K0 = k->P[0][0] / S;
    float K1 = k->P[1][0] / S;
    float y = angle_meas - k->angle; // innovation

    k->angle += K0 * y;
    k->bias += K1 * y;

    float P00 = k->P[0][0], P01 = k->P[0][1];
    k->P[0][0] -= K0 * P00;
    k->P[0][1] -= K0 * P01;
    k->P[1][0] -= K1 * P00;
    k->P[1][1] -= K1 * P01;

    return k->angle;
}

bool mpu6050_begin_rpy_kalman(mpu6050_t *m, mpu6050_kf_t *kf_roll, mpu6050_kf_t *kf_pitch,
                              uint16_t calib_samples)
{
    // 세팅은 Complementary 시작과 동일 (샘플레이트/바이어스 캘리브)
    if (!mpu6050_begin_rpy_complementary(m, 0.98f, calib_samples))
        return false;

    // 칼만 파라미터 초기값(현장 튜닝)
    mpu6050_kf_init(kf_roll, 0.001f, 0.003f, 0.03f);
    mpu6050_kf_init(kf_pitch, 0.001f, 0.003f, 0.03f);

    return true;
}

void mpu6050_update_rpy_kalman(mpu6050_t *m, mpu6050_kf_t *kf_roll, mpu6050_kf_t *kf_pitch,
                               mpu6050_att_t *att)
{
    float dt = _dt_seconds(m);

    uint8_t buf[14];
    if (!_read(m, MPU6050_REG_ACCEL_XOUT_H, buf, sizeof(buf)))
        return;

    int16_t axr = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t ayr = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t azr = (int16_t)((buf[4] << 8) | buf[5]);
    int16_t gxr = (int16_t)((buf[8] << 8) | buf[9]);
    int16_t gyr = (int16_t)((buf[10] << 8) | buf[11]);
    int16_t gzr = (int16_t)((buf[12] << 8) | buf[13]);

    float adiv = _accel_lsb_per_g(m->accel_fs);
    float gdiv = _gyro_lsb_per_dps(m->gyro_fs);

    float ax = axr / adiv, ay = ayr / adiv, az = azr / adiv;
    float gx = gxr / gdiv - m->gyroBiasX_dps; // dps
    float gy = gyr / gdiv - m->gyroBiasY_dps;
    float gz = gzr / gdiv - m->gyroBiasZ_dps;

    float roll_acc, pitch_acc;
    _acc_to_rp_deg(ax, ay, az, &roll_acc, &pitch_acc);

    // 칼만으로 roll/pitch 갱신 (각도는 deg, rate는 dps)
    att->roll_deg = mpu6050_kf_update(kf_roll, roll_acc, gx, dt);
    att->pitch_deg = mpu6050_kf_update(kf_pitch, pitch_acc, gy, dt);

    // yaw는 자이로 적분(드리프트 존재)
    att->yaw_deg += gz * dt;
}

// mpu6050_t 안에 다음 필드가 없으면 추가
// (Y 적분만 쓸 때 필요한 바이어스/옵션들)
float gyroBiasZ_dps;  // Z축 자이로 바이어스
float yaw_deg;        // 적분된 yaw (deg)
float yaw_leak_tau_s; // 누설 시간상수(초). 0이면 누설 없음
float bias_rho;       // 정지시 바이어스 EMA 비율 (0.001~0.01 권장)

// ==== Yaw 전용 시작 ====
// ==== Yaw 전용 시작 ====
bool mpu6050_begin_yaw_only(mpu6050_t *m,
                            float calmThDps,
                            uint16_t calib_samples,
                            float bias_rho,
                            float leak_tau_s)
{
    // 기본 세트(자이로 범위/필터/샘플레이트)
    if (!mpu6050_set_dlpf(m, MPU6050_DLPF_44HZ))
        return false;
    if (!mpu6050_set_gyro_fs(m, MPU6050_GYRO_FS_500DPS))
        return false; // 65.5 LSB/dps
    if (!mpu6050_set_accel_fs(m, MPU6050_ACCEL_FS_2G))
        return false;
    if (!mpu6050_set_sample_rate(m, 200))
        return false; // 100~200 Hz 권장
    HAL_Delay(50);

    // 초기 Z 바이어스 평균
    double sz = 0.0;
    uint8_t g[6];
    float gdiv = _gyro_lsb_per_dps(m->gyro_fs);
    for (uint16_t i = 0; i < calib_samples; i++)
    {
        if (!_read(m, MPU6050_REG_GYRO_XOUT_H, g, 6))
            return false;
        int16_t rz = (int16_t)((g[4] << 8) | g[5]);
        sz += (double)rz;
        HAL_Delay(2); // 대략 500 Hz 샘플
    }
    m->gyroBiasZ_dps = (float)(sz / calib_samples) / gdiv;

    // 파라미터/상태
    m->calmThDps = (calmThDps > 0.f ? calmThDps : 0.8f);
    m->bias_rho = (bias_rho > 0.f ? bias_rho : 0.002f);        // 정지시 천천히 보정
    m->yaw_leak_tau_s = (leak_tau_s > 0.f ? leak_tau_s : 0.f); // 0이면 누설 없음
    m->yaw_deg = 0.0f;

    m->last_us = _micros(m);
    return true;
}

void mpu6050_reset_yaw(mpu6050_t *m) { m->yaw_deg = 0.0f; }

// 정지 판정: |gyro| 작고, |accel|≈1g
static bool _is_still_for_bias(float gx_dps, float gy_dps, float gz_dps,
                               float ax_g, float ay_g, float az_g, float calm)
{
    float gnorm = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
    bool still_gyro = (fabsf(gx_dps) < calm) && (fabsf(gy_dps) < calm) && (fabsf(gz_dps) < calm);
    bool still_acc = fabsf(gnorm - 1.0f) < 0.08f; // ±8% 이내면 정지로 간주(튜닝)
    return still_gyro && still_acc;
}

void mpu6050_update_yaw_only(mpu6050_t *m)
{
    // dt
    float dt = _dt_seconds(m);

    // 벌크 읽기
    uint8_t b[14];
    if (!_read(m, MPU6050_REG_ACCEL_XOUT_H, b, sizeof(b)))
        return;

    int16_t axr = (int16_t)((b[0] << 8) | b[1]);
    int16_t ayr = (int16_t)((b[2] << 8) | b[3]);
    int16_t azr = (int16_t)((b[4] << 8) | b[5]);
    int16_t gxr = (int16_t)((b[8] << 8) | b[9]);
    int16_t gyr = (int16_t)((b[10] << 8) | b[11]);
    int16_t gzr = (int16_t)((b[12] << 8) | b[13]);

    float adiv = _accel_lsb_per_g(m->accel_fs);
    float gdiv = _gyro_lsb_per_dps(m->gyro_fs);

    float ax = axr / adiv, ay = ayr / adiv, az = azr / adiv; // g
    float gx = gxr / gdiv, gy = gyr / gdiv, gz = gzr / gdiv; // dps

    // ----- 온라인 바이어스 추정 (정지 구간에서 EMA) -----
    if (_is_still_for_bias(gx, gy, gz, ax, ay, az, m->calmThDps))
    {
        // EMA: bias = (1-rho)*bias + rho*gz
        m->gyroBiasZ_dps = (1.0f - m->bias_rho) * m->gyroBiasZ_dps + m->bias_rho * gz;
        // 작은 잔차(눈에 띄는 흔들림 방지)
        if (fabsf(m->gyroBiasZ_dps) < 0.01f)
            m->gyroBiasZ_dps = 0.0f;
    }

    // 바이어스 제거
    float gz_corr = gz - m->gyroBiasZ_dps;

    // 데드존 (아주 작은 흔들림 무시)
    if (fabsf(gz_corr) < m->calmThDps)
        gz_corr = 0.0f;

    // 적분 (deg)
    m->yaw_deg += gz_corr * dt;

    // ----- (선택) Leaky integrator: 아주 느리게 0쪽으로 수렴 -----
    if (m->yaw_leak_tau_s > 0.0f)
    {
        float k = dt / m->yaw_leak_tau_s; // 0.001~0.01 수준 (tau=100~1000s)
        if (k > 0.05f)
            k = 0.05f; // 안전 상한
        m->yaw_deg *= (1.0f - k);
    }
}
