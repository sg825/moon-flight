/* Run the production IRQ, initialization, control thread and control laws.
 * Only the RTOS and I/O are simulated. No real threads or peripherals are used. */
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "mock_platform.h"
#include "../../fc/flight_init.c"
#include "../../fc/flight_runtime.c"
#include "../../fc/flight_int.c"

FLOAT_ANGLE Att_Angle;
FLOAT_XYZ Gyr_filt, Acc_filt;

static char trace[64], fail_stage;
static unsigned trace_len;
static int sem_id, thread_id, in_irq, tmr_overflow, permits, release_count;
static bool reject_release;
static bool irq_masked, timer_masked, timer_latched;
static uint32_t next_irq;
static rt_tick_t mock_tick;
static rt_tick_t rt_tick_get(void) { return mock_tick; }
enum { PERIOD = 36000, WAKE = 32, IRQ_ENTRY = 12 };
static entry_fn worker;
static void *worker_arg;
static uint16_t commands[4], staged[4];
static unsigned packet_count, imu_reads, imu_updates, rx_reads;
static elrsDev_t input;
static bool link_valid, nav_valid;
static const char *script;
static char event;
static jmp_buf done;
static char status[768];
volatile rt_uint32_t moon_serial_overflow_count = 11, moon_spi_error_count = 12;

uint32_t fc_schedule_rx_missed(void) { return 13; }
uint32_t fc_schedule_nav_missed(void) { return 14; }
uint32_t fc_schedule_telemetry_missed(void) { return 15; }
uint32_t fc_telemetry_errors(void) { return 16; }

static int rt_kprintf(const char *fmt, ...)
{
    assert(!in_irq && !irq_masked);
    size_t offset = strlen(status);
    va_list args;
    va_start(args, fmt);
    int length = vsnprintf(status + offset, sizeof(status) - offset, fmt, args);
    va_end(args);
    assert(length > 0 && length <= 100 && offset + length < sizeof(status));
    return length;
}

static bool stage(char action)
{
    assert(trace_len + 1 < sizeof(trace));
    trace[trace_len++] = action;
    trace[trace_len] = 0;
    return fail_stage != action;
}

bool rx_init(void) { return stage('R'); }
bool IMU_init(void) { return stage('I'); }
bool dshot600_init(void) { return stage('D'); }
void position_sensor_init(void) { (void)stage('P'); }
int ano_update_init(void) { return stage('A') ? 0 : -1; }

static rt_sem_t rt_sem_create(const char *name, unsigned count, unsigned flags)
{
    assert(name && count == 0 && flags == RT_IPC_FLAG_PRIO);
    return stage('S') ? &sem_id : NULL;
}

static void rt_sem_delete(rt_sem_t sem)
{
    assert(sem == &sem_id);
    (void)stage('s');
}

static rt_thread_t rt_thread_create(const char *name, entry_fn entry, void *arg,
                                    int stack, int priority, int ticks)
{
    assert(name && entry && arg == &g_flight_control && stack > 0);
    assert(priority == FC_PRIORITY_CONTROL && ticks == FC_SLICE_TICKS);
    assert(FC_PRIORITY_INIT < priority && priority < FC_PRIORITY_RX);
    worker = entry;
    worker_arg = arg;
    return stage('C') ? &thread_id : NULL;
}

static int rt_thread_startup(rt_thread_t thread)
{
    assert(thread == &thread_id);
    return stage('T') ? RT_EOK : -1;
}

static void rt_thread_delete(rt_thread_t thread)
{
    assert(thread == &thread_id);
    (void)stage('t');
}

static void crm_periph_clock_enable(int clock, int enabled)
{
    assert(clock == CRM_TMR1_PERIPH_CLOCK && enabled);
    (void)stage('K');
}

static void nvic_irq_disable(int irq)
{
    assert(irq == TMR1_OVF_TMR10_IRQn);
    timer_masked = true;
    (void)stage('X');
}

static void NVIC_ClearPendingIRQ(int irq)
{
    assert(irq == TMR1_OVF_TMR10_IRQn && timer_masked && timer_latched && !tmr_overflow);
    timer_latched = false;
    (void)stage('V');
}

static void nvic_irq_enable(int irq, int preempt, int sub)
{
    assert(irq == TMR1_OVF_TMR10_IRQn && preempt == 0 && sub == 0);
    assert(timer_masked && !tmr_overflow && !timer_latched);
    timer_masked = false;
    (void)stage('N');
}

static void wk_tmr1_init(void)
{
    assert(control_sem == &sem_id && worker == flight_control_thread_entry);
    assert(timer_masked);
    timer_latched = true;
    tmr_overflow = 1; /* tmr_base_init forces a reload via software overflow. */
    (void)stage('W');
}

static void rt_interrupt_enter(void)
{
    assert(!in_irq && !irq_masked && !timer_masked);
    DWT->CYCCNT += IRQ_ENTRY;
    in_irq = 1;
}
static void rt_interrupt_leave(void) { assert(in_irq); in_irq = 0; }

static int tmr_interrupt_flag_get(int timer, int flag)
{
    assert(in_irq && timer == TMR1 && flag == TMR_OVF_FLAG);
    return tmr_overflow;
}

static void tmr_flag_clear(int timer, int flag)
{
    assert((in_irq || timer_masked) && timer == TMR1 && flag == TMR_OVF_FLAG && tmr_overflow);
    tmr_overflow = 0;
}

static void irq(int flag)
{
    tmr_overflow = flag;
    TMR1_OVF_TMR10_IRQHandler();
    assert(!tmr_overflow && !in_irq);
}

static int rt_sem_release(rt_sem_t sem)
{
    assert(in_irq && sem == &sem_id && permits == 0);
    assert(!tmr_overflow && pending && pending_cycles == DWT->CYCCNT - IRQ_ENTRY);
    ++release_count;
    if (reject_release)
        return -1;
    permits = 1;
    return RT_EOK;
}

static rt_base_t rt_hw_interrupt_disable(void)
{
    assert(!in_irq && !irq_masked);
    irq_masked = true;
    return 0;
}

static void rt_hw_interrupt_enable(rt_base_t level)
{
    assert(!in_irq && irq_masked && !level);
    irq_masked = false;
    if (event == 'Q')
    {
        /* A new timer interrupt arrives immediately after the atomic hand-off. */
        assert(!pending && !permits);
        event = '.';
        DWT->CYCCNT = next_irq;
        next_irq += PERIOD;
        irq(1);
    }
}

/* Each script character drives one RT-Thread wake-up. End the loop only at its
 * next blocking call, after all outputs for the preceding event were recorded. */
static int rt_sem_take(rt_sem_t sem, int timeout)
{
    assert(sem == &sem_id && timeout == 5 && !irq_masked && pending == (permits == 1));
    event = *script++;
    if (!event)
        longjmp(done, 1);
    if (event == 'T')
    {
        next_irq += 40U * PERIOD;
        return -1;
    }
    if (!permits)
    {
        if (event == 'L')
            next_irq += PERIOD;
        DWT->CYCCNT = next_irq;
        next_irq += PERIOD;
        irq(1);
        if (event == 'R') /* Timeout won, then a real release queued the next wake. */
            return -1;
        if (event == 'M')
        {
            DWT->CYCCNT = next_irq;
            next_irq += PERIOD;
            irq(1);
        }
        DWT->CYCCNT += WAKE - IRQ_ENTRY;
        if (event == 'W')
            DWT->CYCCNT += 200;
    }
    assert(permits == 1 && pending);
    permits = 0;
    return RT_EOK;
}

imu_sample_result_t IMU_Read_Sample(void)
{
    assert(!irq_masked && !in_irq);
    ++imu_reads;
    DWT->CYCCNT += 10;
    if (event == 'E' || event == 'B')
        DWT->CYCCNT += PERIOD - WAKE - 40U + (event == 'B');
    if (event == 'S')
    {
        // Two more hardware ticks during the same sensor transaction.
        for (int i = 0; i < 2; ++i)
        {
            DWT->CYCCNT = next_irq;
            next_irq += PERIOD;
            irq(1);
        }
    }
    return event == 'P' ? IMU_SAMPLE_ERROR :
           event == 'N' ? IMU_SAMPLE_NONE : IMU_SAMPLE_NEW;
}

bool IMUupdate(FLOAT_XYZ *gyro, FLOAT_XYZ *acc, FLOAT_ANGLE *angle)
{
    assert(gyro == &Gyr_filt && acc == &Acc_filt && angle == &Att_Angle);
    ++imu_updates;
    DWT->CYCCNT += 30;
    if (event == 'D')
        mock_tick += 10;
    return event != 'F';
}

bool rx_get_control_snapshot(elrsDev_t *out, bool armed)
{
    assert(armed == g_flight_control.armed);
    ++rx_reads;
    *out = input;
    return link_valid;
}

bool position_get_snapshot(float *north, float *east, float *alt)
{
    *north = nav_valid ? 4.0f : 0.0f;
    *east = nav_valid ? 5.0f : 0.0f;
    *alt = nav_valid ? 6.0f : 0.0f;
    return nav_valid;
}

static bool require_zero, reject_batch;
bool dshot600_prepare(const uint16_t values[4])
{
    assert(!irq_masked);
    if (reject_batch)
    {
        reject_batch = false;
        return false;
    }
    for (unsigned i = 0; i < 4; ++i)
    {
        assert(values[i] <= DSHOT_THROTTLE_MAX);
        staged[i] = values[i];
        DWT->CYCCNT += 5;
    }
    if (event == 'X' && values[0])
    {
        // A backlog appears *after* PID, while motor words are being staged.
        event = '.';
        for (int i = 0; i < 2; ++i)
        {
            DWT->CYCCNT = next_irq;
            next_irq += PERIOD;
            irq(1);
        }
    }
    return true;
}

void dshot600_commit(void)
{
    assert(irq_masked);
    for (unsigned i = 0; i < 4; ++i)
    {
        if (require_zero) assert(staged[i] == 0);
        commands[i] = staged[i];
    }
    packet_count += 4;
}

static void step_now(flight_control_t *fc)
{
    assert(control_step(fc, missed, DWT->CYCCNT, PERIOD));
}

static void check_boot(char fail, bool expected, const char *order)
{
    trace_len = 0;
    fail_stage = fail;
    bool result = flight_init();
    assert(result == expected && !strcmp(trace, order));
    assert((control_sem != RT_NULL) == expected);
    if (!expected)
    {
        irq(1);
        assert(!pending && !permits);
    }
}

static void test_boot(void)
{
    check_boot('R',false,"R");
    check_boot('I',false,"RI");
    check_boot('D',false,"RID");
    check_boot('S',false,"RIDPS");
    check_boot('C',false,"RIDPSCs");
    check_boot('T',false,"RIDPSCTts");
    check_boot('A',true,"RIDPSCTAXKWVN");
    control_sem = RT_NULL; /* Start a fresh simulated board. */
    check_boot(0,true,"RIDPSCTAXKWVN");
    puts("PASS startup order, critical failures, thread cleanup and optional telemetry");
}

static void test_irq(void)
{
    irq(0);
    assert(!release_count);
    reject_release = true;
    irq(1);
    assert(!pending && !permits && release_count == 1 && missed == 1);
    reject_release = false;
    irq(1);
    irq(1);
    irq(1);
    assert(pending && permits == 1 && release_count == 2 && missed == 3);
    permits = 0;
    pending = false;
    missed = 0;
    puts("PASS IRQ flag, failed semaphore release, one queued wake-up and missed-tick accounting");
}

static void expect_stop(void)
{
    assert(!g_flight_control.armed);
    for (int i = 0; i < 4; ++i)
        assert(commands[i] == DSHOT_CMD_MOTOR_STOP);
}

static void arm_from_idle(void)
{
    flight_control_init(&g_flight_control);
    link_valid = true;
    input = (elrsDev_t){0};
    input.ch3_throttle = -1000;
    input.ch7_mode = -1000;
    input.ch5_arm = -1000;
    step_now(&g_flight_control);
    expect_stop();
    input.ch5_arm = 1000;
    step_now(&g_flight_control);
    assert(g_flight_control.armed);
}

static void test_control(void)
{
    arm_from_idle();
    flight_control_t *fc = &g_flight_control;
    input.ch1_roll = 200;
    input.ch2_pitch = -100;
    input.ch3_throttle = 0;
    input.ch4_yaw = 30;
    Gyr_filt = (FLOAT_XYZ){0.1f, -0.2f, -0.3f};
    Att_Angle = (FLOAT_ANGLE){2,3,4};
    nav_valid = true;
    step_now(fc);
    assert(fc->armed && fc->mode == FLIGHT_MODE_ACRO);
    assert(fabsf(fc->rc_roll - 0.2f) < 1e-6f && fabsf(fc->rc_pitch + 0.1f) < 1e-6f);
    assert(fabsf(fc->rc_yaw - 0.03f) < 1e-6f && fc->rc_throttle == 0.5f);
    assert(fc->actual_roll == 2 && fc->actual_pitch == 3 && fc->actual_yaw == 4);
    assert(fabsf(fc->gyro_roll - 11.45916f) < 0.0001f);
    assert(fabsf(fc->gyro_pitch - 5.72958f) < 0.0001f);
    assert(fabsf(fc->gyro_yaw - 17.18873f) < 0.0001f);
    assert(fc->ekf_ready && !fc->heading_valid && fc->pos_n == 4 && fc->pos_e == 5 && fc->pos_alt == 6);
    for (int i = 0; i < 4; ++i)
        assert(commands[i] == flight_motor_command(fc->motor[3-i],true));
    assert(commands[0] != commands[3]);
    input.ch7_mode = 1000;
    step_now(fc);
    assert(fc->mode == FLIGHT_MODE_ANGLE && fc->hold_inhibited);
    link_valid = false;
    step_now(fc);
    expect_stop();
    link_valid = true;
    input.ch7_mode = -1000;
    input.ch3_throttle = -1000;
    step_now(fc);
    expect_stop();
    Gyr_filt = (FLOAT_XYZ){0};
    Att_Angle = (FLOAT_ANGLE){0};
    puts("PASS control inputs, gyro axes, DShot channel reversal, heading gate, link loss and reconnect latch");
}

static void run_script(const char *events)
{
    packet_count = imu_reads = imu_updates = rx_reads = 0;
    missed = max_cycles = bad_samples = timeouts = late_wakes = 0;
    wake_max = response_max = jitter_max = over_budget = 0;
    empty_samples = empty_faults = stale_controls = dshot_errors = 0;
    next_irq = UINT32_MAX - 15U;
    script = events;
    if (setjmp(done) == 0)
        worker(worker_arg);
    assert(!pending && !permits && !irq_masked);
}

static void test_imu_freshness(void)
{
    assert(!flight_imu_fresh());
    run_script(".");
    assert(flight_imu_fresh()); /* Tick zero is a valid timestamp. */
    mock_tick = UINT32_MAX - 3U;
    run_script(".");
    mock_tick += 9U;
    assert(flight_imu_fresh());
    ++mock_tick;
    assert(!flight_imu_fresh());
    run_script("D"); /* Count age from acquisition, not delayed fusion completion. */
    assert(!flight_imu_fresh());
    const char *faults[] = {".P", ".F", ".M", ".L", ".T"};
    for (unsigned i = 0; i < sizeof(faults) / sizeof(faults[0]); ++i)
    {
        run_script(faults[i]);
        assert(!flight_imu_fresh());
        run_script(".");
        assert(flight_imu_fresh());
    }
    reject_release = true;
    irq(1);
    reject_release = false;
    assert(!flight_imu_fresh());
    puts("PASS IMU freshness at boot, tick wrap, 10 ms expiry, faults, recovery and failed IRQ release");
}

static void test_worker(void)
{
    arm_from_idle();
    Gyr_filt.Z = 0.001f;
    run_script("....");
    assert(imu_reads == 4 && imu_updates == 4 && rx_reads == 2 && packet_count == 8);
    assert(!timeouts && !bad_samples && !missed && max_cycles == 60 && !Gyr_filt.Z);
    assert(wake_max == WAKE && response_max == WAKE + 60 && !jitter_max && !over_budget);
    assert(g_flight_control.armed && commands[0] >= DSHOT_THROTTLE_MIN);
    run_script(".T.");
    assert(timeouts == 1 && packet_count == 4 && rx_reads == 0);
    assert(!late_wakes && !jitter_max);
    expect_stop();
    arm_from_idle();
    run_script(".P.");
    assert(bad_samples == 1 && imu_reads == 3 && imu_updates == 2 && packet_count == 4 && !rx_reads);
    expect_stop();
    arm_from_idle();
    run_script(".F.");
    assert(bad_samples == 1 && imu_reads == 3 && imu_updates == 3 && packet_count == 4 && !rx_reads);
    expect_stop();
    arm_from_idle();
    run_script(".M.");
    assert(missed == 1 && bad_samples == 1 && imu_reads == 2 && packet_count == 4 && !rx_reads);
    assert(wake_max == PERIOD + WAKE && response_max == PERIOD + WAKE + 20 && over_budget == 1);
    expect_stop();
    arm_from_idle();
    run_script(".L.");
    assert(!missed && late_wakes == 1 && bad_samples == 1 && imu_reads == 2 && !rx_reads);
    assert(jitter_max == PERIOD && !over_budget);
    expect_stop();
    puts("PASS thread 2:1 cadence, DWT wrap, timeout, acquisition/fusion faults, missed tick, late wake and phase reset");
}

static void test_timing(void)
{
    arm_from_idle();
    run_script("W.");
    assert(wake_max == WAKE + 200 && jitter_max == 200 && response_max == WAKE + 240);
    run_script("E");
    assert(response_max == PERIOD && !over_budget);
    run_script("B");
    assert(response_max == PERIOD + 1 && max_cycles < PERIOD && over_budget == 1);
    assert(g_flight_control.armed && !bad_samples);
    run_script("Q.");
    assert(imu_reads == 2 && rx_reads == 1 && !missed && !bad_samples);
    assert(response_max == PERIOD + IRQ_ENTRY + 40 && over_budget == 1);
    run_script(".R.");
    assert(timeouts == 1 && !missed && imu_reads == 2 && packet_count == 4 && !rx_reads);
    expect_stop();
    puts("PASS IRQ timestamps, early jitter, response budget boundary and interrupt/timeout hand-offs");
}

static void test_inflight_faults(void)
{
    arm_from_idle();
    mock_tick = 123;
    run_script(".N.");
    assert(imu_reads == 3 && imu_updates == 2 && rx_reads == 1);
    assert(empty_samples == 1 && !bad_samples && g_flight_control.armed);
    mock_tick += 10;
    run_script("NNNNNNN");
    assert(!flight_imu_fresh() && !imu_updates && !packet_count);
    run_script(".NNNNNNNN");
    assert(empty_faults == 1 && bad_samples == 1 && !rx_reads);
    expect_stop();
    puts("PASS no DRDY never refreshes age or integrates twice, 8 empty polls cut off output");

    const char *faults[] = {".S.", ".X."};
    for (int i = 0; i < 2; ++i)
    {
        arm_from_idle();
        require_zero = true;
        run_script(faults[i]);
        require_zero = false;
        assert(stale_controls == 1 && missed == 1 && !flight_imu_fresh());
        expect_stop();
    }
    arm_from_idle();
    require_zero = reject_batch = true;
    run_script("..");
    require_zero = false;
    assert(dshot_errors == 1 && packet_count == 4);
    expect_stop();
    puts("PASS no stale motor command during acquisition or staging overrun, DMA fault disarms");
}

static void test_status(void)
{
    run_script(".W");
    status[0] = 0;
    fc_status();
    assert(strstr(status, "period_cycles=36000 wake_max=232 jitter_max=200 response_max=292"));
    assert(strstr(status, "over_budget=0 rx_missed=13 nav_missed=14"));
    assert(strstr(status, "telemetry_missed=15 telemetry_errors=16"));
    assert(strstr(status, "uart_overflows=11 spi_errors=12"));
    assert(strstr(status, "imu_empty=0 imu_stale=0 stale_output=0 dshot_errors=0"));
    status[0] = 0;
    missed = max_cycles = bad_samples = timeouts = late_wakes = UINT32_MAX;
    wake_max = response_max = jitter_max = over_budget = UINT32_MAX;
    fc_status();
    assert(strstr(status, "over_budget=4294967295"));
    puts("PASS fc_status timing, task counters, I/O errors and line lengths");
}

int main(void)
{
    test_boot();
    test_irq();
    test_imu_freshness();
    test_control();
    test_worker();
    test_timing();
    test_inflight_faults();
    test_status();
    return 0;
}
