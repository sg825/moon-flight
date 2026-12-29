#ifndef MOON_FLIGHT_SCHEDULE_H
#define MOON_FLIGHT_SCHEDULE_H

#include <stdint.h>

/* RT-Thread 数值越小优先级越高。时间片仅作用于同优先级的就绪线程。 */
#define FC_PRIORITY_INIT       5
#define FC_PRIORITY_CONTROL    6
#define FC_PRIORITY_RX         8
#define FC_PRIORITY_NAV       13
/* 低于控制、接收和导航，高于优先级 20 的 FinSH，避免命令回显插入 ANO 帧。 */
#define FC_PRIORITY_TELEMETRY 18
#define FC_SLICE_TICKS         5

uint32_t fc_schedule_rx_missed(void);
uint32_t fc_schedule_nav_missed(void);
uint32_t fc_schedule_telemetry_missed(void);

#ifndef FC_SCHEDULE_CONSTANTS_ONLY
#include <rtthread.h>

typedef struct
{
    rt_tick_t release;         /* 本轮的计划开始时刻，不随线程实际唤醒时刻漂移 */
    rt_tick_t period;
    volatile uint32_t missed;  /* 单写者。按周期而非按超时事件计数，到最大值后饱和 */
    uint32_t wait_errors;
} fc_schedule_t;

static inline void fc_schedule_init(fc_schedule_t *s, int32_t period_ms)
{
    rt_tick_t ticks = period_ms > 0 ? rt_tick_from_millisecond(period_ms) : 1U;
    s->period = (ticks && ticks <= INT32_MAX) ? ticks : 1U;
    s->release = rt_tick_get();
    s->missed = 0;
    s->wait_errors = 0;
}

/* 用于周期线程的循环末尾，不在 ISR 或调度锁内调用。首次工作立即执行。
 * 相邻调用间隔须小于一次 32 位 tick 回绕。恰好到点不算漏拍。
 * 返回本轮因工作超期或延迟唤醒而跳过的整周期数，不补跑历史任务。 */
static inline uint32_t fc_schedule_wait(fc_schedule_t *s)
{
    const rt_tick_t period = s->period;
    rt_tick_t elapsed = rt_tick_get() - s->release;
    uint32_t skipped = elapsed > period ? (elapsed - 1U) / period : 0U;
    rt_tick_t base = s->release + skipped * period;
    if (elapsed - skipped * period < period)
    {
        /* RT-Thread 在抢占导致迟到时会把参数改成实际时刻，不能传入原始相位。 */
        rt_tick_t previous = base;
        int rc = rt_thread_delay_until(&previous, period);
        elapsed = rt_tick_get() - base;
        if (rc != RT_EOK || elapsed < period)
        {
            if (s->wait_errors < UINT32_MAX)
                ++s->wait_errors;
            /* 绝对等待被异常唤醒时，仅重试剩余时间，避免错误路径忙等。 */
            if (elapsed < period)
                (void)rt_thread_delay(period - elapsed);
        }
    }

    /* 唤醒后可能还要排队。只执行最新到期的一轮，并保留最初的相位。 */
    elapsed = rt_tick_get() - base;
    uint32_t periods = elapsed / period;
    if (periods)
    {
        s->release = base + periods * period;
        skipped += periods - 1U;
    }
    else
    {
        /* 两次等待均提前返回，保留原计划基准供下一轮重试。 */
        s->release = base;
    }
    uint32_t total = s->missed;
    s->missed = skipped > UINT32_MAX - total ? UINT32_MAX : total + skipped;
    return skipped;
}
#endif
#endif
