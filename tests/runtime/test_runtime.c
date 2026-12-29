/* Run the production IRQ, initialization, control thread and control laws.
 * Only the RTOS and I/O are simulated. No real threads or peripherals are used. */
#include <assert.h>
#include <math.h>
#include <setjmp.h>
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
static entry_fn worker;
static void *worker_arg;
static uint16_t commands[4];
static unsigned packet_count, imu_reads, imu_updates, rx_reads;
static elrsDev_t input;
static bool link_valid, nav_valid;
static const char *script;
static char event;
static jmp_buf done;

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
    assert(name && entry && arg == &g_flight_control && stack > 0 && priority > 0 && ticks > 0);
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

static void nvic_irq_enable(int irq, int preempt, int sub)
{
    assert(irq == TMR1_OVF_TMR10_IRQn && preempt == 0 && sub == 0);
    (void)stage('N');
}

static void wk_tmr1_init(void)
{
    assert(control_sem == &sem_id && worker == flight_control_thread_entry);
    (void)stage('W');
}

static void rt_interrupt_enter(void) { assert(!in_irq); in_irq = 1; }
static void rt_interrupt_leave(void) { assert(in_irq); in_irq = 0; }

static int tmr_interrupt_flag_get(int timer, int flag)
{
    assert(in_irq && timer == TMR1 && flag == TMR_OVF_FLAG);
    return tmr_overflow;
}

static void tmr_flag_clear(int timer, int flag)
{
    assert(in_irq && timer == TMR1 && flag == TMR_OVF_FLAG && tmr_overflow);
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
    ++release_count;
    if (reject_release)
        return -1;
    permits = 1;
    return RT_EOK;
}

/* Each script character drives one RT-Thread wake-up. End the loop only at its
 * next blocking call, after all outputs for the preceding event were recorded. */
static int rt_sem_take(rt_sem_t sem, int timeout)
{
    assert(sem == &sem_id && timeout == 5 && !pending && permits == 0);
    event = *script++;
    if (!event)
        longjmp(done, 1);
    if (event == 'T')
        return -1;
    if (event == 'L')
        DWT->CYCCNT += SystemCoreClock / 4000U;
    irq(1);
    if (event == 'M')
        irq(1);
    assert(permits == 1 && pending);
    permits = 0;
    return RT_EOK;
}

bool IMU_Prepare_Data(void)
{
    ++imu_reads;
    DWT->CYCCNT += 10;
    return event != 'P';
}

bool IMUupdate(FLOAT_XYZ *gyro, FLOAT_XYZ *acc, FLOAT_ANGLE *angle)
{
    assert(gyro == &Gyr_filt && acc == &Acc_filt && angle == &Att_Angle);
    ++imu_updates;
    DWT->CYCCNT += 30;
    return event != 'F';
}

bool rx_get_snapshot(elrsDev_t *out)
{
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

void dshot600_send_packet(dshot_channel_e channel, uint16_t cmd)
{
    assert((unsigned)channel == (packet_count % 4) && cmd <= DSHOT_THROTTLE_MAX);
    commands[channel] = cmd;
    ++packet_count;
    DWT->CYCCNT += 5;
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
    check_boot('A',true,"RIDPSCTAKNW");
    control_sem = RT_NULL; /* Start a fresh simulated board. */
    check_boot(0,true,"RIDPSCTAKNW");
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
    control_step(&g_flight_control);
    expect_stop();
    input.ch5_arm = 1000;
    control_step(&g_flight_control);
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
    control_step(fc);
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
    control_step(fc);
    assert(fc->mode == FLIGHT_MODE_ANGLE && fc->hold_inhibited);
    link_valid = false;
    control_step(fc);
    expect_stop();
    link_valid = true;
    input.ch7_mode = -1000;
    input.ch3_throttle = -1000;
    control_step(fc);
    expect_stop();
    Gyr_filt = (FLOAT_XYZ){0};
    Att_Angle = (FLOAT_ANGLE){0};
    puts("PASS control inputs, gyro axes, DShot channel reversal, heading gate, link loss and reconnect latch");
}

static void run_script(const char *events)
{
    packet_count = imu_reads = imu_updates = rx_reads = 0;
    missed = max_cycles = bad_samples = timeouts = late_wakes = 0;
    DWT->CYCCNT = UINT32_MAX - 15U;
    script = events;
    if (setjmp(done) == 0)
        worker(worker_arg);
    assert(!pending && !permits);
}

static void test_worker(void)
{
    arm_from_idle();
    Gyr_filt.Z = 0.001f;
    run_script("....");
    assert(imu_reads == 4 && imu_updates == 4 && rx_reads == 2 && packet_count == 8);
    assert(!timeouts && !bad_samples && !missed && max_cycles == 60 && !Gyr_filt.Z);
    assert(g_flight_control.armed && commands[0] >= DSHOT_THROTTLE_MIN);
    run_script(".T.");
    assert(timeouts == 1 && packet_count == 4 && rx_reads == 0);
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
    expect_stop();
    arm_from_idle();
    run_script(".L.");
    assert(!missed && late_wakes == 1 && bad_samples == 1 && imu_reads == 2 && !rx_reads);
    expect_stop();
    fc_status();
    puts("PASS thread 2:1 cadence, DWT wrap, timeout, acquisition/fusion faults, missed tick, late wake and phase reset");
}

int main(void)
{
    test_boot();
    test_irq();
    test_control();
    test_worker();
    return 0;
}
