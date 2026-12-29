#ifndef TEST_RTDEVICE_H
#define TEST_RTDEVICE_H
#include <stddef.h>

typedef void *rt_device_t;
typedef ptrdiff_t rt_ssize_t;
#define RT_SERIAL_CONFIG_DEFAULT {0}
#define DATA_BITS_8 8
#define PARITY_NONE 0
#define STOP_BITS_1 1
#define RT_DEVICE_CTRL_CONFIG 0
#define RT_DEVICE_FLAG_DMA_RX 1
#define RT_DEVICE_FLAG_RDWR 2

struct serial_configure
{
    int baud_rate, data_bits, stop_bits, parity, bufsz;
};

rt_device_t rt_device_find(const char *name);
int rt_device_control(rt_device_t dev, int op, struct serial_configure *cfg);
int rt_device_open(rt_device_t dev, int flags);
void rt_device_close(rt_device_t dev);
rt_ssize_t rt_device_read(rt_device_t dev, int offset, void *dst, size_t len);
#endif
