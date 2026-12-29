#include "imu.h"
#include "icm42688.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifdef MOON_ENABLE_BENCH_COMMANDS
#include "flight_control.h"
#endif

#define HALF_DT 0.0000625f  // 8 kHz
#define RAD_TO_DEG 57.2957795f
#define PT1_ALPHA 0.0596f   // 保留现有陀螺仪滤波系数

FLOAT_ANGLE Att_Angle;
FLOAT_XYZ Acc_filt, Gyr_filt;
float imu_Kp = 0.5f; // 原动态比例增益的起点
float imu_Ki = 0.0001f;
static float q0, q1, q2, q3, exInt, eyInt, ezInt;
static FLOAT_XYZ gyro_state;
static bool ready;
#if IMU_USE_INIT_BIAS
static bool init_bias_recorded;
static FLOAT_XYZ init_bias;
#endif

static float pt1_filter(float *state, float input)
{
    *state += PT1_ALPHA * (input - *state);
    return *state;
}

bool IMU_init(void)
{
    ready = false;
    if (!accgyro_init(&g_icm_accgyro))
    {
        rt_kprintf("IMU initialization or stationary calibration failed\n");
        return false;
    }
    q0 = 1.0f;
    q1 = q2 = q3 = exInt = eyInt = ezInt = 0.0f;
    gyro_state = Gyr_filt = Acc_filt = (FLOAT_XYZ){0};
    Att_Angle = (FLOAT_ANGLE){0};
#if IMU_USE_INIT_BIAS
    init_bias_recorded = false;
#endif
    ready = true;
    return true;
}

bool IMU_Prepare_Data(void)
{
    accgyroDev_t *dev = &g_icm_accgyro;
    if (!ready || !icm42688_read_sample(dev))
        return false;

    // 先在 int 宽度上去零偏，避免 int16_t 在量程边缘反向回绕。
    const float scale = dev->gyroScale / RAD_TO_DEG;
    Gyr_filt.X = pt1_filter(&gyro_state.X, (dev->gyroData[0] - dev->gyroData_offset[0]) * scale);
    Gyr_filt.Y = pt1_filter(&gyro_state.Y, (dev->gyroData[1] - dev->gyroData_offset[1]) * scale);
    Gyr_filt.Z = pt1_filter(&gyro_state.Z, (dev->gyroData[2] - dev->gyroData_offset[2]) * scale);
    Acc_filt.X = (dev->accData[0] - dev->accData_offset[0]) * dev->accScale;
    Acc_filt.Y = (dev->accData[1] - dev->accData_offset[1]) * dev->accScale;
    Acc_filt.Z = (dev->accData[2] - dev->accData_offset[2]) * dev->accScale;
#if IMU_USE_INIT_BIAS
    if (!init_bias_recorded)
    {
        init_bias.X = Acc_filt.X - IMU_ACC_INIT_BIAS_X;
        init_bias.Y = Acc_filt.Y - IMU_ACC_INIT_BIAS_Y;
        init_bias.Z = Acc_filt.Z - IMU_ACC_INIT_BIAS_Z;
        init_bias_recorded = true;
    }
    Acc_filt.X -= init_bias.X;
    Acc_filt.Y -= init_bias.Y;
    Acc_filt.Z -= init_bias.Z;
#endif
    return true;
}

static float IMU_CalcDynamicKp(float gx, float gy, float gz)
{
    float kp = imu_Kp + 0.1f * sqrtf(gx * gx + gy * gy + gz * gz);
    return kp > 2.0f ? 2.0f : kp;
}

bool IMUupdate(FLOAT_XYZ *gyro, FLOAT_XYZ *acc, FLOAT_ANGLE *angle)
{
    if (!ready || !gyro || !acc || !angle)
        return false;

    float ax = acc->X, ay = acc->Y, az = acc->Z;
    float gx = gyro->X, gy = gyro->Y, gz = gyro->Z;
    float a2 = ax * ax + ay * ay + az * az;
    if (!isfinite(a2) || !isfinite(gx) || !isfinite(gy) || !isfinite(gz))
        return false;

    // 单轴为零是正常数据。接近零重力时只积分陀螺仪，不归一化零向量。
    if (a2 > 1.0e-6f)
    {
        float inv = 1.0f / sqrtf(a2);
        ax *= inv;
        ay *= inv;
        az *= inv;
        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;
        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;
        exInt = 0.99f * (exInt + ex * imu_Ki);
        eyInt = 0.99f * (eyInt + ey * imu_Ki);
        ezInt = 0.99f * (ezInt + ez * imu_Ki);
        float kp = IMU_CalcDynamicKp(gx, gy, gz);
        gx += kp * ex + exInt;
        gy += kp * ey + eyInt;
        gz += kp * ez + ezInt;
    }

    // 所有导数都使用同一时刻的四元数。
    float w = q0 + (-q1 * gx - q2 * gy - q3 * gz) * HALF_DT;
    float x = q1 + ( q0 * gx + q2 * gz - q3 * gy) * HALF_DT;
    float y = q2 + ( q0 * gy - q1 * gz + q3 * gx) * HALF_DT;
    float z = q3 + ( q0 * gz + q1 * gy - q2 * gx) * HALF_DT;
    float qnorm2 = w*w + x*x + y*y + z*z;
    if (!isfinite(qnorm2) || qnorm2 < 1.0e-8f)
        return false;
    float inv = 1.0f / sqrtf(qnorm2);
    q0 = w * inv;
    q1 = x * inv;
    q2 = y * inv;
    q3 = z * inv;

    float sine = 2.0f * (q1 * q3 - q0 * q2);
    if (sine > 1.0f) sine = 1.0f;
    if (sine < -1.0f) sine = -1.0f;
    angle->rol = asinf(sine) * RAD_TO_DEG;
    angle->pit = atan2f(2.0f * (q2*q3 + q0*q1), q0*q0 - q1*q1 - q2*q2 + q3*q3) * RAD_TO_DEG;
    if (fabsf(gyro->Z * RAD_TO_DEG) > 0.4f)
        angle->yaw += gyro->Z * RAD_TO_DEG * HALF_DT * 2.0f;
    return isfinite(angle->rol) && isfinite(angle->pit) && isfinite(angle->yaw);
}

#ifdef MOON_ENABLE_BENCH_COMMANDS
static void set_gain(int argc, char **argv, float *gain, float limit)
{
    if (argc != 2 || !ready)
        return;
    char *end;
    float value = strtof(argv[1], &end);
    if (end == argv[1] || *end || !isfinite(value) || value < 0 || value > limit)
        return;
    rt_enter_critical();
    if (!g_flight_control.armed)
        *gain = value;
    rt_exit_critical();
}

static void imu_set_Kp(int argc, char **argv) { set_gain(argc, argv, &imu_Kp, 2.0f); }
static void imu_set_Ki(int argc, char **argv) { set_gain(argc, argv, &imu_Ki, 1.0f); }

static void imu_calibrate(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    if (!ready || g_flight_control.armed)
        return;
    accgyroDev_t sample = g_icm_accgyro;
    if (!icm42688_calibrate(&sample, true))
    {
        rt_kprintf("Calibration failed. Keep IMU level and stationary.\n");
        return;
    }
    rt_enter_critical();
    if (!g_flight_control.armed)
    {
        memcpy(g_icm_accgyro.accData_offset, sample.accData_offset, sizeof(sample.accData_offset));
        memcpy(g_icm_accgyro.gyroData_offset, sample.gyroData_offset, sizeof(sample.gyroData_offset));
    }
    rt_exit_critical();
}
MSH_CMD_EXPORT(imu_set_Kp, set IMU Kp);
MSH_CMD_EXPORT(imu_set_Ki, set IMU Ki);
MSH_CMD_EXPORT(imu_calibrate, calibrate level stationary IMU);
#endif

static void imu_show_Kp_Ki(void)
{
    rt_kprintf("IMU Kp x10000=%d Ki x10000=%d\n", (int)(imu_Kp * 10000), (int)(imu_Ki * 10000));
}

static void imu_calibrate_show(void)
{
    const accgyroDev_t *d = &g_icm_accgyro;
    rt_kprintf("IMU offsets (LSB) gyro=%d %d %d acc=%d %d %d\n",
               d->gyroData_offset[0], d->gyroData_offset[1], d->gyroData_offset[2],
               d->accData_offset[0], d->accData_offset[1], d->accData_offset[2]);
}
MSH_CMD_EXPORT(imu_show_Kp_Ki, show IMU gains);
MSH_CMD_EXPORT(imu_calibrate_show, show IMU offsets);
