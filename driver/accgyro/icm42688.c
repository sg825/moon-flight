#include "icm42688.h"
#include "at32f435_437_gpio.h"
#include "drv_spi.h"
#include "spi_dev.h"
#include <math.h>

#define ICM42688_SPI_BUS_NAME "spi1"
#define ICM42688_SPI_DEV_NAME "spi10"
#define CALIBRATION_SAMPLES   200
#define CALIBRATION_ATTEMPTS  250
#define GYRO_MEAN_LIMIT_DPS   1.2f

static struct rt_spi_device *icm_spi_dev;
accgyroDev_t g_icm_accgyro;

static bool accgyro_device_attach(void)
{
    if (!icm_spi_dev)
    {
        if (rt_hw_spi_device_attach(ICM42688_SPI_BUS_NAME, ICM42688_SPI_DEV_NAME,
                                    GPIOC, GPIO_PINS_4) != RT_EOK)
            return false;
        icm_spi_dev = (struct rt_spi_device *)rt_device_find(ICM42688_SPI_DEV_NAME);
    }
    struct rt_spi_configuration cfg = {0};
    cfg.mode = RT_SPI_MODE_0 | RT_SPI_MSB;
    cfg.data_width = 8;
    cfg.max_hz = 18000000;
    return icm_spi_dev && rt_spi_configure(icm_spi_dev, &cfg) == RT_EOK;
}

static bool set_bank(uint8_t bank)
{
    return spi_write_reg(icm_spi_dev, ICM42688P_RA_REG_BANK_SEL, bank & 0x07);
}

static bool icm42688p_detect(void)
{
    rt_thread_mdelay(2); // DS-000347 §3.3，上电至少 1 ms 后方可访问寄存器
    if (!set_bank(ICM42688P_BANK_SELECT0) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_DEVICE_CONFIG, DEVICE_CONFIG_SOFT_RESET_BIT))
        return false;
    rt_thread_mdelay(11);
    for (int i = 0; i < 20; ++i)
    {
        uint8_t whoami;
        if (spi_read_regs(icm_spi_dev, ICM42688P_RA_WHO_AM_I, &whoami, 1) &&
            whoami == ICM42688P_WHO_AM_I_CONST)
            return true;
        rt_thread_mdelay(1);
    }
    return false;
}

static bool icm42688_init(accgyroDev_t *dev)
{
    if (!dev || !icm42688p_detect())
        return false;

    dev->gyroRateKHz = 8;
    dev->gyroScale = 2000.0f / 32768.0f;
    dev->scale = 2000.0f;
    dev->tempScale = 1.0f / 132.48f;
    dev->tempZero = 25.0f;
    dev->acc_1G = 2048.0f;
    dev->accScale = 1.0f / dev->acc_1G;
    dev->gyroDataReg = ICM42688P_RA_GYRO_DATA_X1;
    dev->accDataReg = ICM42688P_RA_ACCEL_DATA_X1;
    dev->tempDataReg = ICM42688P_RA_TEMP_DATA1;

    // 关闭传感器，配置抗混叠和低延迟滤波，保留原来的 8 kHz、±2000 dps、±16 g 配置。
    const aafConfig_t aaf = {6, 36, 10};
    const uint8_t odr = 3;
    uint8_t int_cfg;
    if (!spi_write_reg(icm_spi_dev, ICM42688P_RA_PWR_MGMT0, PWR_MGMT0_GYRO_ACCEL_OFF) ||
        !set_bank(ICM42688P_BANK_SELECT1) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_GYRO_CONFIG_STATIC3, aaf.delt) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_GYRO_CONFIG_STATIC4, aaf.deltSqr & 0xff) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_GYRO_CONFIG_STATIC5, (aaf.deltSqr >> 8) | (aaf.bitshift << 4)) ||
        !set_bank(ICM42688P_BANK_SELECT2) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_ACCEL_CONFIG_STATIC2, aaf.delt << 1) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_ACCEL_CONFIG_STATIC3, aaf.deltSqr & 0xff) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_ACCEL_CONFIG_STATIC4, (aaf.deltSqr >> 8) | (aaf.bitshift << 4)) ||
        !set_bank(ICM42688P_BANK_SELECT0) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_GYRO_ACCEL_CONFIG0,
                       ACCEL_UI_FILT_BW_LOW_LATENCY | GYRO_UI_FILT_BW_LOW_LATENCY) ||
        !spi_read_regs(icm_spi_dev, ICM42688P_RA_INT_CONFIG1, &int_cfg, 1))
        return false;

    // DS-000347 Rev 1.8 §14.50，ODR >= 4 kHz。保留 0x64 的保留位，
    // 不修改 INTF_CONFIG1 (0x4D) 未公开的高四位。
    int_cfg = (int_cfg & ~ICM42688P_INT_ASYNC_RESET) |
              ICM42688P_INT_TPULSE_8US | ICM42688P_INT_TDEASSERT_DISABLE;
    if (!spi_write_reg(icm_spi_dev, ICM42688P_RA_INT_CONFIG1, int_cfg) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_GYRO_CONFIG0, odr) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_ACCEL_CONFIG0, odr) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_PWR_MGMT0,
                       PWR_MGMT0_ACCEL_MODE_LN | PWR_MGMT0_GYRO_MODE_LN))
        return false;

    rt_thread_mdelay(60);
    uint8_t config[5], status;
    // 先检查低噪声模式、量程、ODR 与滤波设置，再读清复位时的中断状态。
    return spi_read_regs(icm_spi_dev, ICM42688P_RA_PWR_MGMT0, config, sizeof(config)) &&
           (config[0] & 0x0f) == (PWR_MGMT0_ACCEL_MODE_LN | PWR_MGMT0_GYRO_MODE_LN) &&
           config[1] == odr && config[2] == odr &&
           config[4] == (ACCEL_UI_FILT_BW_LOW_LATENCY | GYRO_UI_FILT_BW_LOW_LATENCY) &&
           spi_read_regs(icm_spi_dev, ICM42688P_RA_INT_STATUS, &status, 1) &&
           status != 0xff && dev->clear_offset(dev);
}

// 0x1F..0x2D 同一次突发读取。末字节 INT_STATUS 读清，不能再单独读取。
bool icm42688_poll(accgyroDev_t *dev, bool *fresh)
{
    uint8_t data[ICM42688P_RA_INT_STATUS - ICM42688P_RA_ACCEL_DATA_X1 + 1];
    if (!fresh)
        return false;
    *fresh = false;
    if (!dev || !spi_read_regs(icm_spi_dev, dev->accDataReg, data, sizeof(data)))
        return false;
    const uint8_t status = data[sizeof(data) - 1];
    if (status & ICM42688P_RESET_DONE_INT)
        return false;

    int16_t raw[6];
    bool all_zero = true, all_ff = true;
    for (int i = 0; i < 6; ++i)
    {
        raw[i] = (int16_t)((data[2*i] << 8) | data[2*i+1]);
        if (raw[i] == INT16_MIN)
            return false;
        all_zero &= raw[i] == 0;
        all_ff &= raw[i] == -1;
    }
    if (all_zero || all_ff)
        return false;
    // 没有新数据时寄存器保留上一次结果。相同数值也可能是有效新样本。
    if (!(status & ICM42688P_DATA_RDY_INT))
        return true;
    for (int i = 0; i < 3; ++i)
    {
        dev->accData[i] = raw[i];
        dev->gyroData[i] = raw[i + 3];
    }
    *fresh = true;
    return true;
}

bool icm42688_read_sample(accgyroDev_t *dev)
{
    bool fresh;
    return icm42688_poll(dev, &fresh) && fresh;
}

// 开机只校准陀螺仪。仅在用户明确水平放置时才更新加速度偏置，保留 Z 轴 1 g。
bool icm42688_calibrate(accgyroDev_t *dev, bool level)
{
    if (!dev || !dev->poll)
        return false;
    int32_t sum_a[3] = {0}, sum_g[3] = {0};
    int16_t min_a[3], max_a[3], min_g[3], max_g[3];
    int n = 0;
    for (int attempt = 0; attempt < CALIBRATION_ATTEMPTS && n < CALIBRATION_SAMPLES; ++attempt)
    {
        rt_thread_mdelay(1);
        bool fresh;
        if (!dev->poll(dev, &fresh))
            return false;
        if (!fresh)
            continue;
        float norm2 = 0.0f;
        for (int i = 0; i < 3; ++i)
        {
            int16_t a = dev->accData[i], g = dev->gyroData[i];
            if (!n || a < min_a[i]) min_a[i] = a;
            if (!n || a > max_a[i]) max_a[i] = a;
            if (!n || g < min_g[i]) min_g[i] = g;
            if (!n || g > max_g[i]) max_g[i] = g;
            float ag = a * dev->accScale;
            norm2 += ag * ag;
            if (fabsf(g * dev->gyroScale) > 3.0f ||
                (max_g[i] - min_g[i]) * dev->gyroScale > 2.0f ||
                (max_a[i] - min_a[i]) * dev->accScale > 0.10f ||
                (level && fabsf(ag - (i == 2 ? 1.0f : 0.0f)) > 0.10f))
                return false;
            sum_a[i] += a;
            sum_g[i] += g;
        }
        if (norm2 < 0.95f * 0.95f || norm2 > 1.05f * 1.05f)
            return false;
        ++n;
    }
    if (n != CALIBRATION_SAMPLES || sum_a[2] <= 0)
        return false;
    // ±0.5 °/s 为常温零速典型容差。另留温漂裕量，避免把慢转当成零偏。
    for (int i = 0; i < 3; ++i)
        if (fabsf(sum_g[i] * dev->gyroScale / CALIBRATION_SAMPLES) > GYRO_MEAN_LIMIT_DPS)
            return false;
    for (int i = 0; i < 3; ++i)
    {
        dev->gyroData_offset[i] = sum_g[i] / (float)CALIBRATION_SAMPLES;
        if (level)
            dev->accData_offset[i] = sum_a[i] / CALIBRATION_SAMPLES -
                                     (i == 2 ? (int16_t)dev->acc_1G : 0);
        dev->gravity[i] = (sum_a[i] / (float)CALIBRATION_SAMPLES - dev->accData_offset[i]) * dev->accScale;
    }
    return true;
}

static bool clear_gyro_offset(accgyroDev_t *dev)
{
    return icm42688_calibrate(dev, false);
}

bool accgyro_init(accgyroDev_t *dev)
{
    if (!dev || !accgyro_device_attach())
        return false;
    dev->init = icm42688_init;
    dev->readGyro = icm42688_read_sample;
    dev->readAcc = icm42688_read_sample;
    dev->poll = icm42688_poll;
    dev->clear_offset = clear_gyro_offset;
    return dev->init(dev);
}
