#pragma once
#include <stdint.h>
#define RT_EOK 0
typedef uint32_t rt_tick_t;
rt_tick_t rt_tick_get(void);
rt_tick_t rt_tick_from_millisecond(int32_t ms);
int rt_thread_delay_until(rt_tick_t *previous, rt_tick_t inc);
int rt_thread_delay(rt_tick_t ticks);
