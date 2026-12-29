#include "flight_schedule.h"
#include <assert.h>
#include <stdio.h>

/* Absolute time in this test is 64-bit. The code under test only sees its low
 * 32 bits, so a wrap is a real modulo transition from its point of view. */
static uint64_t clock_ticks;
static uint32_t hz = 1000U, calls, before_wait, after_wait;
static int interrupt_wait, fail_retry;

rt_tick_t rt_tick_get(void)
{
    return (uint32_t)clock_ticks;
}

rt_tick_t rt_tick_from_millisecond(int32_t ms)
{
    return (rt_tick_t)(((uint64_t)ms * hz + 999U) / 1000U);
}

/* Match the late-call branch of rt-thread/src/thread.c:rt_thread_delay_until.
 * It overwrites *previous with now when preempted past the deadline. */
int rt_thread_delay_until(rt_tick_t *previous, rt_tick_t inc)
{
    ++calls;
    assert(inc && inc <= INT32_MAX);
    clock_ticks += before_wait;
    before_wait = 0;
    if (interrupt_wait)
    {
        interrupt_wait = 0;
        return -1;
    }
    rt_tick_t elapsed = rt_tick_get() - *previous;
    if (elapsed < inc)
    {
        *previous += inc;
        clock_ticks += inc - elapsed;
    }
    else
        *previous = rt_tick_get();
    clock_ticks += after_wait;
    after_wait = 0;
    return RT_EOK;
}

int rt_thread_delay(rt_tick_t ticks)
{
    assert(ticks > 0 && ticks <= INT32_MAX);
    if (fail_retry)
        return -1;
    clock_ticks += ticks;
    return RT_EOK;
}

static void test_phase_and_wrap(void)
{
    for (unsigned period = 2; period <= 10; period += 1)
    {
        fc_schedule_t s;
        clock_ticks = UINT32_MAX - 7U;
        uint64_t phase = clock_ticks;
        fc_schedule_init(&s, (int32_t)period);
        for (unsigned i = 0; i < 10000; ++i)
        {
            clock_ticks += i % (period + 1);
            phase += period;
            assert(fc_schedule_wait(&s) == 0);
            assert(clock_ticks == phase && s.release == (uint32_t)phase);
        }
        assert(!s.missed && !s.wait_errors);
    }
    puts("PASS 90000 periods with variable work, exact-deadline returns and 32-bit wrap");
}

static void test_skip(void)
{
    fc_schedule_t s;
    clock_ticks = UINT32_MAX - 4U;
    fc_schedule_init(&s,5);
    uint64_t phase = clock_ticks;
    uint32_t skipped = 0;
    for (unsigned duration = 0; duration < 2000; ++duration)
    {
        clock_ticks += duration;
        /* Independent reference: advance on the original 5-tick grid. */
        uint32_t lost = 0;
        phase += 5;
        while (phase < clock_ticks) { phase += 5; ++lost; }
        skipped += lost;
        assert(fc_schedule_wait(&s) == lost);
        assert(clock_ticks == phase && s.release == (uint32_t)phase);
        assert(s.missed == skipped);
    }
    fc_schedule_init(&s,1);
    clock_ticks += UINT32_MAX;
    assert(fc_schedule_wait(&s) == UINT32_MAX - 1U);
    clock_ticks += 7;
    assert(fc_schedule_wait(&s) == 6 && s.missed == UINT32_MAX);
    puts("PASS 2000 overrun scenarios, no backlog replay, full-range gaps and saturating counter");
}

static void test_preemption(void)
{
    fc_schedule_t s;
    clock_ticks = 500;
    fc_schedule_init(&s,5);
    before_wait = 13;
    assert(fc_schedule_wait(&s) == 1);
    assert(clock_ticks == 513 && s.release == 510);
    assert(!fc_schedule_wait(&s) && clock_ticks == 515);
    after_wait = 12;
    assert(fc_schedule_wait(&s) == 2 && s.missed == 3);
    assert(clock_ticks == 532 && s.release == 530);
    assert(!fc_schedule_wait(&s) && clock_ticks == 535);
    puts("PASS preemption before kernel call and delayed dispatch after wake-up");
}

static void test_errors(void)
{
    fc_schedule_t s;
    clock_ticks = 200;
    fc_schedule_init(&s,0);
    assert(s.period == 1);
    fc_schedule_init(&s,-5);
    assert(s.period == 1);
    hz = 250;
    fc_schedule_init(&s,5);
    assert(s.period == 2);
    ++clock_ticks;
    interrupt_wait = 1;
    assert(!fc_schedule_wait(&s) && clock_ticks == 202 && s.wait_errors == 1);
    fail_retry = interrupt_wait = 1;
    calls = 0;
    assert(!fc_schedule_wait(&s) && s.wait_errors == 2 && calls == 1);
    fail_retry = 0;
    assert(!fc_schedule_wait(&s) && clock_ticks == 204 && !s.missed);
    puts("PASS zero/negative periods, tick-rate conversion, interrupted wait and bounded retry");
}

int main(void)
{
    assert(FC_PRIORITY_INIT == 5 && FC_PRIORITY_CONTROL == 6 && FC_PRIORITY_RX == 8);
    assert(FC_PRIORITY_NAV == 13 && FC_PRIORITY_TELEMETRY == 18 && FC_SLICE_TICKS == 5);
    test_phase_and_wrap();
    test_skip();
    test_preemption();
    test_errors();
    return 0;
}
