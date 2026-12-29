#include "icm42688.h"
#include "at32f435_437_gpio.h"
#include "drv_spi.h"
#include "spi_dev.h"
#include <math.h>

#define ICM42688_SPI_BUS_NAME "spi1"
#define ICM42688_SPI_DEV_NAME "spi10"
#define CALIBRATION_SAMPLES   200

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
    uint8_t intf_cfg;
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
        !spi_read_regs(icm_spi_dev, ICM42688P_INTF_CONFIG1, &intf_cfg, 1))
        return false;

    intf_cfg = (intf_cfg & ~INTF_CONFIG1_AFSR_MASK) | INTF_CONFIG1_AFSR_DISABLE;
    if (!spi_write_reg(icm_spi_dev, ICM42688P_INTF_CONFIG1, intf_cfg) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_GYRO_CONFIG0, odr) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_ACCEL_CONFIG0, odr) ||
        !spi_write_reg(icm_spi_dev, ICM42688P_RA_PWR_MGMT0,
                       PWR_MGMT0_ACCEL_MODE_LN | PWR_MGMT0_GYRO_MODE_LN))
        return false;

    rt_thread_mdelay(60);
    uint8_t config[2];
    return spi_read_regs(icm_spi_dev, ICM42688P_RA_GYRO_CONFIG0, config, sizeof(config)) &&
           config[0] == odr && config[1] == odr && dev->clear_offset(dev);
}

// 一次连续读取加速度和陀螺仪，避免两次传输之间跨过采样边界。
bool icm42688_read_sample(accgyroDev_t *dev)
{
    uint8_t data[12];
    if (!dev || !spi_read_regs(icm_spi_dev, dev->accDataReg, data, sizeof(data)))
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
    for (int i = 0; i < 3; ++i)
    {
        dev->accData[i] = raw[i];
        dev->gyroData[i] = raw[i + 3];
    }
    return true;
}

// 开机只校准陀螺仪。仅在用户明确水平放置时才更新加速度偏置，保留 Z 轴 1 g。
bool icm42688_calibrate(accgyroDev_t *dev, bool level)
{
    if (!dev)
        return false;
    int32_t sum_a[3] = {0}, sum_g[3] = {0};
    int16_t min_a[3], max_a[3], min_g[3], max_g[3];
    for (int n = 0; n < CALIBRATION_SAMPLES; ++n)
    {
        rt_thread_mdelay(1);
        if (!icm42688_read_sample(dev))
            return false;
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
            if (fabsf(g * dev->gyroScale) > 8.0f ||
                (max_g[i] - min_g[i]) * dev->gyroScale > 3.0f ||
                (max_a[i] - min_a[i]) * dev->accScale > 0.10f ||
                (level && fabsf(ag - (i == 2 ? 1.0f : 0.0f)) > 0.10f))
                return false;
            sum_a[i] += a;
            sum_g[i] += g;
        }
        if (norm2 < 0.85f * 0.85f || norm2 > 1.15f * 1.15f)
            return false;
    }
    for (int i = 0; i < 3; ++i)
    {
        dev->gyroData_offset[i] = sum_g[i] / CALIBRATION_SAMPLES;
        if (level)
            dev->accData_offset[i] = sum_a[i] / CALIBRATION_SAMPLES -
                                     (i == 2 ? (int16_t)dev->acc_1G : 0);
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
    dev->clear_offset = clear_gyro_offset;
    return dev->init(dev);
}
