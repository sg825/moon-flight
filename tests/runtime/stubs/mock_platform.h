#pragma once
/* Types and signatures for the single-threaded RT-Thread/AT32 simulator. */
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef void *rt_device_t;
typedef void *rt_sem_t;
typedef void *rt_thread_t;
typedef int rt_base_t;
typedef uint32_t rt_uint32_t;
typedef uint32_t rt_tick_t;
typedef void (*entry_fn)(void *);
#define RT_NULL NULL
#define RT_EOK 0
#define RT_IPC_FLAG_PRIO 1
#define rt_weak
#define MOON_IO_ERROR_COUNTERS
#define MSH_CMD_EXPORT(fn, text) typedef int fn##_export_t
#define rt_tick_from_millisecond(ms) (ms)
#define TRUE 1
#define CRM_TMR1_PERIPH_CLOCK 12
#define TMR1_OVF_TMR10_IRQn 20
#define TMR1 1
#define TMR_OVF_FLAG 8
#define RESET 0
static struct { uint32_t CYCCNT; } mock_dwt;
#define SystemCoreClock 288000000U
#define DWT (&mock_dwt)

static rt_sem_t rt_sem_create(const char *, unsigned, unsigned);
static int rt_sem_release(rt_sem_t);
static int rt_sem_take(rt_sem_t, int);
static void rt_sem_delete(rt_sem_t);
static rt_thread_t rt_thread_create(const char *, entry_fn, void *, int, int, int);
static int rt_thread_startup(rt_thread_t);
static void rt_thread_delete(rt_thread_t);
static void rt_interrupt_enter(void);
static void rt_interrupt_leave(void);
static rt_base_t rt_hw_interrupt_disable(void);
static void rt_hw_interrupt_enable(rt_base_t);
static rt_tick_t rt_tick_get(void);
static int rt_kprintf(const char *, ...);
static int tmr_interrupt_flag_get(int, int);
static void tmr_flag_clear(int, int);
static void crm_periph_clock_enable(int, int);
static void nvic_irq_disable(int);
static void NVIC_ClearPendingIRQ(int);
static void nvic_irq_enable(int, int, int);
static void wk_tmr1_init(void);
