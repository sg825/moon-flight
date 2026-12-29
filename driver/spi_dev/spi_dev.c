#include "spi_dev.h"
#include <string.h>

bool spi_write_reg(struct rt_spi_device *spi_dev, uint8_t reg, uint8_t data)
{
    const uint8_t tx_buf[2] = {reg & 0x7F, data};
    uint8_t ignored[2];
    return spi_dev && rt_spi_transfer(spi_dev, tx_buf, ignored, 2) == 2;
}

uint8_t spi_read_reg(struct rt_spi_device *spi_dev, uint8_t reg)
{
    uint8_t data = 0;
    return spi_read_regs(spi_dev, reg, &data, 1) ? data : 0;
}

bool spi_read_regs(struct rt_spi_device *spi_dev, uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (!spi_dev || !buf || !len)
        return false;
    const uint8_t addr = reg | 0x80;
    // IMU 地址、数据和 DRDY 共用一次全双工传输及同一 DMA 超时预算。
    if (len <= 15)
    {
        uint8_t tx[16], rx[16];
        tx[0] = addr;
        memset(tx + 1, 0xff, len);
        if (rt_spi_transfer(spi_dev, tx, rx, len + 1) != len + 1)
            return false;
        memcpy(buf, rx + 1, len);
        return true;
    }
    return rt_spi_send_then_recv(spi_dev, &addr, 1, buf, len) == RT_EOK;
}
