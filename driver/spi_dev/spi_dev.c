#include "spi_dev.h"

bool spi_write_reg(struct rt_spi_device *spi_dev, uint8_t reg, uint8_t data)
{
    const uint8_t tx_buf[2] = {reg & 0x7F, data};
    return spi_dev && rt_spi_send(spi_dev, tx_buf, sizeof(tx_buf)) == sizeof(tx_buf);
}

uint8_t spi_read_reg(struct rt_spi_device *spi_dev, uint8_t reg)
{
    uint8_t data = 0;
    return spi_read_regs(spi_dev, reg, &data, 1) ? data : 0;
}

bool spi_read_regs(struct rt_spi_device *spi_dev, uint8_t reg, uint8_t *buf, uint8_t len)
{
    const uint8_t addr = reg | 0x80;
    return spi_dev && buf && len && rt_spi_send_then_recv(spi_dev, &addr, 1, buf, len) == RT_EOK;
}
