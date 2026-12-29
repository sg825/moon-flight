#pragma once
#include <stdint.h>
#include <stdio.h>
#define RT_EOK 0
#define RT_ERROR 1
#define RT_ENOMEM 5
#define RT_NULL NULL
#define rt_snprintf snprintf
typedef void *rt_device_t;
typedef void *rt_thread_t;
typedef uint32_t rt_tick_t;
struct rt_serial_device;
struct uart_ops { int (*putc)(struct rt_serial_device *, char); };
struct rt_serial_device { struct uart_ops *ops; };
struct rt_serial_device *rt_console_get_device(void);
void rt_enter_critical(void);
void rt_exit_critical(void);
rt_tick_t rt_tick_get(void);
uint32_t rt_tick_get_millisecond(void);
rt_tick_t rt_tick_from_millisecond(int32_t ms);
int rt_thread_delay_until(rt_tick_t *previous, rt_tick_t period);
int rt_thread_delay(rt_tick_t ticks);
rt_thread_t rt_thread_create(const char *name, void (*entry)(void *), void *arg,
                             int stack, int prio, int slice);
int rt_thread_startup(rt_thread_t thread);
void rt_thread_delete(rt_thread_t thread);
