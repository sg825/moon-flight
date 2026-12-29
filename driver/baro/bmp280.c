#include "bmp280.h"
#include "spi_dev.h"
#include <math.h>
#include <string.h>

#define BMP280_SPI_BUS_NAME "spi2"
#define BMP280_SPI_DEV_NAME "spi20"
#define CTRL_MEAS_FORCED 0x25U /* 温度、气压各 1 倍采样，强制单次转换 */
#define STATUS_BUSY 0x09U     /* measuring 或 im_update */

static struct rt_spi_device *bmp280_spi_dev;
baroDev_t g_bmp280_baro;

static struct {
    uint16_t t1, p1;
    int16_t t2, t3, p2, p3, p4, p5, p6, p7, p8, p9;
} cal;

static bool baro_device_attach(void)
{
    if (rt_hw_spi_device_attach(BMP280_SPI_BUS_NAME, BMP280_SPI_DEV_NAME,
                                GPIOC, GPIO_PINS_8) != RT_EOK)
        return false;
    bmp280_spi_dev = (struct rt_spi_device *)rt_device_find(BMP280_SPI_DEV_NAME);
    if (!bmp280_spi_dev)
        return false;

    struct rt_spi_configuration config = {0};
    config.mode = RT_SPI_MODE_0 | RT_SPI_MSB;
    config.data_width = 8;
    config.max_hz = 9000000;
    return rt_spi_configure(bmp280_spi_dev, &config) == RT_EOK;
}

static uint16_t bmp_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static bool read_calibration(void)
{
    uint8_t b[24];
    if (!spi_read_regs(bmp280_spi_dev, BMP280_DIG_T1_LSB_REG, b, sizeof(b)))
        return false;
    cal.t1 = bmp_u16(b);
    cal.t2 = (int16_t)bmp_u16(b + 2);
    cal.t3 = (int16_t)bmp_u16(b + 4);
    cal.p1 = bmp_u16(b + 6);
    cal.p2 = (int16_t)bmp_u16(b + 8);
    cal.p3 = (int16_t)bmp_u16(b + 10);
    cal.p4 = (int16_t)bmp_u16(b + 12);
    cal.p5 = (int16_t)bmp_u16(b + 14);
    cal.p6 = (int16_t)bmp_u16(b + 16);
    cal.p7 = (int16_t)bmp_u16(b + 18);
    cal.p8 = (int16_t)bmp_u16(b + 20);
    cal.p9 = (int16_t)bmp_u16(b + 22);
    return cal.t1 && cal.t1 != UINT16_MAX && cal.p1 && cal.p1 != UINT16_MAX;
}

static bool bmp280_init(baroDev_t *baro)
{
    uint8_t status, config;
    rt_thread_mdelay(2);
    if (!spi_read_regs(bmp280_spi_dev, BMP280_CHIPID_REG, &baro->ID, 1) ||
        baro->ID != BMP280_CHIP_ID ||
        !spi_write_reg(bmp280_spi_dev, BMP280_RESET_REG, BMP280_RESET_VALUE))
        return false;
    rt_thread_mdelay(10);
    /* 在睡眠模式写 config，确认 NVM 已就绪并回读配置。 */
    return spi_read_regs(bmp280_spi_dev, BMP280_STATUS_REG, &status, 1) &&
           !(status & STATUS_BUSY) &&
           spi_write_reg(bmp280_spi_dev, BMP280_CONFIG_REG, 0) &&
           spi_read_regs(bmp280_spi_dev, BMP280_CONFIG_REG, &config, 1) &&
           config == 0 && read_calibration();
}

static uint32_t bmp_u20(const uint8_t *b)
{
    return ((uint32_t)b[0] << 12) | ((uint32_t)b[1] << 4) | (b[2] >> 4);
}

static bool valid_adc(uint32_t adc)
{
    return adc != 0 && adc != 0x80000U && adc != 0xFFFFFU;
}

/* Bosch BMP280 浮点补偿公式。一次连续读取得到同次转换的气压和温度。 */
static bool compensate(baroDev_t *baro, const uint8_t *data)
{
    uint32_t adc_p = bmp_u20(data);
    uint32_t adc_t = bmp_u20(data + 3);
    if (!valid_adc(adc_p) || !valid_adc(adc_t))
        return false;

    float v1 = (adc_t / 16384.0f - cal.t1 / 1024.0f) * cal.t2;
    float v2 = adc_t / 131072.0f - cal.t1 / 8192.0f;
    float fine = v1 + v2 * v2 * cal.t3;
    float temperature = fine / 5120.0f;

    v1 = fine * 0.5f - 64000.0f;
    v2 = v1 * v1 * cal.p6 / 32768.0f;
    v2 += v1 * cal.p5 * 2.0f;
    v2 = v2 * 0.25f + cal.p4 * 65536.0f;
    v1 = (cal.p3 * v1 * v1 / 524288.0f + cal.p2 * v1) / 524288.0f;
    v1 = (1.0f + v1 / 32768.0f) * cal.p1;
    if (!isfinite(v1) || v1 <= 0.0f)
        return false;
    float p = (1048576.0f - adc_p - v2 / 4096.0f) * 6250.0f / v1;
    v1 = cal.p9 * p * p / 2147483648.0f;
    v2 = p * cal.p8 / 32768.0f;
    p += (v1 + v2 + cal.p7) / 16.0f;
    if (!isfinite(temperature) || temperature < -40.0f || temperature > 85.0f ||
        !isfinite(p) || p < 30000.0f || p > 110000.0f)
        return false;
    baro->temp = (int32_t)lroundf(temperature * 100.0f);
    baro->pressure = (uint32_t)lroundf(p);
    return true;
}

/* 无阻塞：请求一次转换，后续轮询只发布一次结果，避免重复融合同一次测量。 */
static bool bmp280_read_press(baroDev_t *baro)
{
    uint32_t now = rt_tick_get_millisecond();
    if (!baro->pending)
    {
        if (!spi_write_reg(bmp280_spi_dev, BMP280_CTRLMEAS_REG, CTRL_MEAS_FORCED))
        {
            baro->valid = false;
            return false;
        }
        baro->started_ms = now;
        baro->pending = true;
        return false;
    }

    uint32_t elapsed = now - baro->started_ms;
    if (elapsed < 7U)
        return false;
    baro->pending = false;
    baro->valid = false;
    uint8_t status, data[6];
    if (elapsed >= 30U ||
        !spi_read_regs(bmp280_spi_dev, BMP280_STATUS_REG, &status, 1) ||
        (status & STATUS_BUSY) ||
        !spi_read_regs(bmp280_spi_dev, BMP280_PRESSURE_MSB_REG, data, sizeof(data)) ||
        !compensate(baro, data))
        return false;
    baro->valid = true;
    return true;
}

static int32_t baro_get_altitude(baroDev_t *baro, uint32_t sea_level_pa)
{
    if (!baro || !baro->valid || !sea_level_pa ||
        baro->pressure < 30000U || baro->pressure > 110000U)
        return 0;
    float ratio = (float)baro->pressure / sea_level_pa;
    return (int32_t)lroundf(4433000.0f * (1.0f - powf(ratio, 1.0f / 5.255f)));
}

bool baro_init(baroDev_t *baro)
{
    if (!baro)
        return false;
    memset(baro, 0, sizeof(*baro));
    if (!baro_device_attach() || !bmp280_init(baro))
        return false;
    baro->init = bmp280_init;
    baro->read_press = bmp280_read_press;
    baro->get_altitude = baro_get_altitude;
    return true;
}
