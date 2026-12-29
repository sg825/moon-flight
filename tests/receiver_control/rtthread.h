#ifndef TEST_RTTHREAD_H
#define TEST_RTTHREAD_H
#include <stdint.h>
#include <stdio.h>
#define RT_NULL NULL
#define RT_EOK 0
#define rt_kprintf printf
typedef void *rt_thread_t;
typedef uint32_t rt_tick_t;

void rt_enter_critical(void);
void rt_exit_critical(void);
uint32_t rt_tick_get_millisecond(void);
rt_tick_t rt_tick_get(void);
rt_tick_t rt_tick_from_millisecond(int32_t ms);
int rt_thread_delay(rt_tick_t ticks);
int rt_thread_delay_until(rt_tick_t *previous, rt_tick_t increment);
rt_thread_t rt_thread_create(const char *name, void (*entry)(void *), void *arg,
                             int stack, int prio, int tick);
int rt_thread_startup(rt_thread_t thread);
void rt_thread_delete(rt_thread_t thread);
#endif
