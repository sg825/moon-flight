/* Only the peripherals are simulated. Keep the packet encoder, waits, staging
 * and fault recovery in the production driver. No actual devices are opened. */
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    struct { unsigned chen; } ctrl_bit;
    uint16_t dtcnt;
} dma_channel_type;
static dma_channel_type dma[4];
static struct { volatile uint32_t sts; } controller;
static struct { volatile uint32_t c1dt, c2dt; } timers[2];
typedef struct { uint32_t CYCCNT; } cycle_counter;
static cycle_counter counter;
static cycle_counter *read_cycles(void);
#define DMA1 (&controller)
#define DMA1_CHANNEL3 (&dma[0])
#define DMA1_CHANNEL4 (&dma[1])
#define DMA1_CHANNEL5 (&dma[2])
#define DMA1_CHANNEL6 (&dma[3])
#define TMR3 (&timers[0])
#define TMR4 (&timers[1])
#define DWT read_cycles()
#define SystemCoreClock 288000000U
#define TRUE 1
#define FALSE 0
#define DMA_FDT_INT 2U
#define DMA1_GL3_FLAG    0x00000100U
#define DMA1_GL4_FLAG    0x00001000U
#define DMA1_GL5_FLAG    0x00010000U
#define DMA1_GL6_FLAG    0x00100000U
#define DMA1_FDT3_FLAG   0x00000200U
#define DMA1_FDT4_FLAG   0x00002000U
#define DMA1_FDT5_FLAG   0x00020000U
#define DMA1_FDT6_FLAG   0x00200000U
#define DMA1_DTERR3_FLAG 0x00000800U
#define DMA1_DTERR4_FLAG 0x00008000U
#define DMA1_DTERR5_FLAG 0x00080000U
#define DMA1_DTERR6_FLAG 0x00800000U
enum { CRM_TMR3_PERIPH_CLOCK, CRM_TMR4_PERIPH_CLOCK, CRM_DMA1_PERIPH_CLOCK,
       CRM_GPIOB_PERIPH_CLOCK };
enum { DMA1_Channel3_IRQn = 3, DMA1_Channel4_IRQn, DMA1_Channel5_IRQn, DMA1_Channel6_IRQn };
enum { ALL = 15, OTHER_DMA_FLAG = 2 };

static unsigned clocks, irq_off, initialized, fdt_mask, timers_running;
static unsigned enabled, stuck, configured, starts, writes, barriers;
static unsigned counter_reads, complete_after, boot_complete = ALL;
static uint32_t cycle_step = 288;
static bool published, watch;
static uint16_t original[4][17];
static volatile uint32_t *const compare[4] = {
    &timers[0].c1dt, &timers[0].c2dt, &timers[1].c1dt, &timers[1].c2dt
};
static void rt_thread_mdelay(unsigned ms);
static void wk_dma_channel_config(dma_channel_type *ch, uint32_t out, uint32_t mem, uint16_t count);

static unsigned bit(dma_channel_type *ch)
{
    assert(ch >= dma && ch < dma + 4);
    return 1U << (ch - dma);
}

static void crm_periph_clock_enable(unsigned id, int on)
{
    assert(on && id < 4);
    clocks |= 1U << id;
}

static void nvic_irq_disable(unsigned id)
{
    assert(id >= 3 && id <= 6);
    irq_off |= 1U << (id - 3);
}

static void channel_init(unsigned index)
{
    assert(clocks == ALL && irq_off == ALL);
    dma[index] = (dma_channel_type){0};
    initialized |= 1U << index;
    fdt_mask |= 1U << index; /* WorkBench init enables this interrupt. */
}
static void wk_dma1_channel3_init(void) { channel_init(0); }
static void wk_dma1_channel4_init(void) { channel_init(1); }
static void wk_dma1_channel5_init(void) { channel_init(2); }
static void wk_dma1_channel6_init(void) { channel_init(3); }
static void wk_tmr3_init(void) { assert(enabled == ALL); timers_running |= 1; }
static void wk_tmr4_init(void) { assert(enabled == ALL); timers_running |= 2; }
static void dma_interrupt_enable(dma_channel_type *ch, unsigned flag, int on)
{
    assert(!on && flag == DMA_FDT_INT);
    fdt_mask &= ~bit(ch);
}

static void dma_flag_clear(uint32_t mask)
{
    assert(mask == 0x00111100U); /* GL3..GL6 clear all flags in each nibble. */
    controller.sts &= ~0x00ffff00U;
    assert(controller.sts == OTHER_DMA_FLAG);
    configured = 0;
    published = false;
}

static void memory_barrier(void)
{
    assert(configured == ALL && !enabled);
    published = true;
    ++barriers;
}
#define __DMB() memory_barrier()

static void dma_channel_enable(dma_channel_type *ch, int on)
{
    unsigned mask = bit(ch);
    if (on)
    {
        assert(!fdt_mask && configured == ALL && published);
        assert(!(enabled & mask) && ch->dtcnt == 17);
        enabled |= mask;
        ch->ctrl_bit.chen = 1;
        ++starts;
    }
    else if (!(stuck & mask))
    {
        enabled &= ~mask;
        ch->ctrl_bit.chen = 0;
    }
}
static uint16_t dma_data_number_get(dma_channel_type *ch)
{
    assert(!ch->ctrl_bit.chen);
    return ch->dtcnt;
}

/* AT32 DMA registers hold 32-bit addresses. On a 64-bit host compare only
 * the low 32 bits of each expected address. Never dereference a truncated one. */
#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable: 4302 4311)
#else
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpointer-to-int-cast"
#endif
#include "dshot600.c"
#ifdef _MSC_VER
#pragma warning(pop)
#else
#pragma GCC diagnostic pop
#endif

static void wk_dma_channel_config(dma_channel_type *ch, uint32_t out, uint32_t mem, uint16_t count)
{
    unsigned i = (unsigned)(ch - dma);
    assert(!enabled && !watch && initialized == ALL && !fdt_mask);
    assert(!(configured & bit(ch)) && count == 17);
    assert(out == (uint32_t)(uintptr_t)compare[i]);
    assert(mem == (uint32_t)(uintptr_t)dshot_dma_buffer[i]);
    ch->dtcnt = count;
    configured |= bit(ch);
    ++writes;
}

static void complete(unsigned mask)
{
    assert(enabled == ALL);
    for (unsigned i = 0; i < 4; ++i)
        if (mask & (1U << i))
        {
            dma[i].dtcnt = 0;
            controller.sts |= DMA1_FDT3_FLAG << (4 * i);
            *compare[i] = 0;
        }
}

static cycle_counter *read_cycles(void)
{
    if (watch)
        assert(!memcmp(original, dshot_dma_buffer, sizeof(original)));
    assert(++counter_reads <= 12001); /* secondary bound even with frozen DWT */
    counter.CYCCNT += cycle_step;
    if (counter_reads == complete_after)
    {
        complete(ALL);
        watch = false;
    }
    return &counter;
}

static void rt_thread_mdelay(unsigned ms)
{
    if (ms == 100)
        return;
    assert(ms == 5 && timers_running == 3 && initialized == ALL);
    complete(boot_complete);
}

static void check_packets(const uint16_t values[4])
{
    for (int i = 0; i < 4; ++i)
    {
        unsigned word = 0;
        for (int j = 0; j < 16; ++j)
        {
            unsigned pulse = dshot_dma_buffer[i][j];
            assert(pulse == 80 || pulse == 160);
            word = (word << 1) | (pulse == 160);
        }
        assert((word >> 5) == values[i] && !(word & 16)); /* no telemetry */
        assert(((word ^ (word >> 4) ^ (word >> 8) ^ (word >> 12)) & 15) == 0);
        assert(dshot_dma_buffer[i][16] == 0);
    }
}

static const uint16_t stop[4] = {0};
static const uint16_t thrust[4] = {48, 147, 1047, 2047};

static void send(const uint16_t values[4])
{
    unsigned before = starts, configs = writes, fences = barriers;
    counter_reads = 0;
    assert(dshot600_prepare(values));
    assert(!enabled && starts == before && writes == configs + 4 && barriers == fences + 1);
    check_packets(values);
    dshot600_commit();
    assert(enabled == ALL && starts == before + 4);
    dshot600_commit(); /* single-use staging */
    assert(starts == before + 4);
}

static void init_checks(void)
{
    controller.sts = OTHER_DMA_FLAG;
    boot_complete = 7;
    assert(!dshot600_init() && !enabled);
    dshot600_commit();
    assert(starts == 4);
    boot_complete = ALL;
    clocks = irq_off = initialized = timers_running = 0;
    assert(dshot600_init());
    assert(clocks == ALL && irq_off == ALL && initialized == ALL && !fdt_mask);
    assert(starts == 8 && !enabled && timers_running == 3 && controller.sts == OTHER_DMA_FLAG);
    check_packets(stop);
    puts("PASS failed startup, re-init, four DMA routes, timer setup and stop frames");
}

static void encoding_checks(void)
{
    for (unsigned n = 48; n <= 2044; n += 4)
    {
        uint16_t values[4];
        for (unsigned i = 0; i < 4; ++i)
            values[i] = (uint16_t)(n + i);
        send(values);
        complete(ALL);
    }
    send(stop);
    complete(ALL);
    static const uint16_t invalid[] = {1, 47, 2048, UINT16_MAX};
    for (int i = 0; i < 4; ++i)
    {
        unsigned before = starts;
        uint16_t values[4] = {48, 49, 50, 51};
        values[i] = invalid[i];
        assert(dshot600_prepare(thrust)); /* an older batch must not survive rejection */
        assert(!dshot600_prepare(values));
        dshot600_commit();
        assert(starts == before && !enabled);
    }
    puts("PASS all 2000 throttle values, stop, CRC, spacing, rejection and commit ordering");
}

static void wait_checks(void)
{
    /* A missed control deadline replaces staged thrust with stop before commit. */
    unsigned before = starts;
    assert(dshot600_prepare(thrust) && starts == before && !enabled);
    send(stop);
    assert(starts == before + 4 && counter_reads == 0);
    complete(ALL);

    send(thrust);
    complete(7);
    memcpy(original, dshot_dma_buffer, sizeof(original));
    watch = true;
    complete_after = 8;
    counter.CYCCNT = UINT32_MAX - 900;
    send(stop);
    assert(!watch && counter_reads == 8 && counter.CYCCNT < 2000);
    complete_after = 0;
    complete(ALL);
    puts("PASS staged thrust cancellation and late fourth completion across DWT wrap");
}

enum fault { MISSING, FROZEN, ERROR_FLAG, REMAINING, STUCK };
static void fault_check(enum fault kind, unsigned index)
{
    send(thrust);
    unsigned mask = 1U << index;
    complete(ALL);
    if (kind == MISSING || kind == FROZEN)
        controller.sts &= ~(DMA1_FDT3_FLAG << (4 * index)); /* even zero remaining is insufficient */
    if (kind == ERROR_FLAG)
        controller.sts |= DMA1_DTERR3_FLAG << (4 * index);
    if (kind == REMAINING)
        dma[index].dtcnt = 1;
    stuck = kind == STUCK ? mask : 0;
    cycle_step = kind == FROZEN ? 0 : 288;
    counter_reads = 0;
    for (unsigned i = 0; i < 4; ++i)
        *compare[i] = 160;
    unsigned before = starts, configs = writes;
    memcpy(original, dshot_dma_buffer, sizeof(original));
    watch = true;
    assert(!dshot600_prepare(stop));
    if (kind == MISSING)
        assert(counter_reads == 41); /* initial read + 40 us at one us per read */
    else if (kind == FROZEN)
        assert(counter_reads == 12000);
    else
        assert(counter_reads == 1);
    dshot600_commit();
    assert(enabled == stuck && writes == configs && starts == before);
    assert(controller.sts == OTHER_DMA_FLAG);
    for (int i = 0; i < 4; ++i)
        assert(!*compare[i]);
    if (stuck)
    {
        assert(!dshot600_prepare(stop));
        dshot600_commit();
        assert(starts == before && writes == configs && enabled == stuck);
    }
    assert(!memcmp(original, dshot_dma_buffer, sizeof(original)));
    watch = false;
    stuck = 0;
    cycle_step = 288;
    send(stop);
    complete(ALL);
}

int main(void)
{
    init_checks();
    encoding_checks();
    wait_checks();
    for (unsigned i = 0; i < 4; ++i)
        for (int kind = MISSING; kind <= STUCK; ++kind)
            fault_check((enum fault)kind, i);
    puts("PASS 20 faults: missing completion, frozen DWT, DMA error, residual count, stuck channel and stop retry");
    return 0;
}
