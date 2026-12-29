#pragma once
#include <stddef.h>
#include <stdint.h>
#include <assert.h>
#include <string.h>

#define RT_NULL NULL
#define RT_EOK 0
#define RT_DEVICE_CTRL_CONFIG 1
#define RT_DEVICE_FLAG_RDWR 2
#define RT_DEVICE_FLAG_INT_RX 4
#define DATA_BITS_8 8
#define STOP_BITS_1 1
#define PARITY_NONE 0
#define RT_SERIAL_CONFIG_DEFAULT {0}
#define RT_SPI_MODE_0 0
#define RT_SPI_MSB 0
#define GPIOC 2
#define GPIO_PINS_8 256
#define rt_kprintf(...) ((void)0)
#define rt_thread_create(name, entry, arg, stack, priority, ticks) ((void)&entry, 1)
#define rt_thread_startup(thread) 0
static int rt_hw_spi_device_attach(const char *bus, const char *name, int port, int pin)
{
    (void)bus; (void)name; (void)port; (void)pin;
    return 0;
}
#define rt_spi_configure(dev, config) ((void)(config), 0)
#define rt_device_control(dev, command, config) ((void)(config), 0)
#define rt_device_open(dev, mode) 0
typedef int rt_thread_t;
typedef int rt_ssize_t;
typedef int rt_base_t;
typedef void *rt_device_t;
struct serial_configure { unsigned baud_rate, data_bits, stop_bits, parity, bufsz; };
struct rt_spi_configuration { unsigned mode, data_width, max_hz; };
struct rt_spi_device { int id; };
static uint32_t clock_ms;
static int uart_error, irq_mask;
static uint32_t rt_tick_get_millisecond(void) { return clock_ms; }
static void rt_thread_mdelay(uint32_t ms) { clock_ms += ms; }
static rt_base_t rt_hw_interrupt_disable(void) { int previous = irq_mask; irq_mask = 1; return previous; }
static void rt_hw_interrupt_enable(rt_base_t mask) { irq_mask = mask; }
static rt_device_t rt_device_find(const char *name)
{
    static struct rt_spi_device dev;
    (void)name;
    return &dev;
}
static rt_ssize_t rt_device_read(rt_device_t dev, int offset, uint8_t *buf, size_t len)
{
    (void)dev; (void)offset; (void)buf; (void)len;
    return uart_error ? -1 : 0;
}
