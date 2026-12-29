#include "flight_control.h"
#define FC_SCHEDULE_CONSTANTS_ONLY
#include "flight_schedule.h"
#include "ano_data.h"
#include "at32f435_437.h"
#include "dshot600.h"
#include "elrs.h"
#include "imu.h"
#include "position_ekf.h"
#include "position_init.h"
#include <math.h>
#include <rthw.h>
#include <rtthread.h>

#define CONTROL_TIMER_HZ 8000U
#define IMU_EMPTY_LIMIT 8U  // 约 1 ms，允许传感器与 TMR1 之间的相位漂移

position_ekf_t g_position_ekf;
static rt_sem_t control_sem;
static volatile bool pending;
static volatile uint32_t pending_cycles;
static volatile uint32_t missed, max_cycles, bad_samples, timeouts, late_wakes;
static volatile uint32_t wake_max, jitter_max, response_max, over_budget;
static volatile uint32_t empty_samples, empty_faults, stale_controls, dshot_errors;
static volatile bool imu_valid;
static volatile rt_tick_t imu_sample_tick;
static volatile uint32_t imu_sample_missed;

bool flight_imu_fresh(void)
{
    // ISR 检测到漏拍后即失效，即使控制线程尚未处理这次异常。
    rt_base_t level = rt_hw_interrupt_disable();
    const bool valid = imu_valid && imu_sample_missed == missed;
    const rt_tick_t age = rt_tick_get() - imu_sample_tick;
    rt_hw_interrupt_enable(level);
    return valid && age < rt_tick_from_millisecond(10);
}

// 六轴 IMU 的相对偏航不能充当真北航向。由有绝对航向源的板级实现覆盖。
rt_weak bool flight_heading_deg(float *heading)
{
    *heading = 0;
    return false;
}

void flight_timer_tick(uint32_t irq_cycles)
{
    // 仅保留一次唤醒及首次触发的时刻，不能让后续溢出掩盖排队延迟。
    if (pending)
        ++missed;
    else if (control_sem != RT_NULL)
    {
        pending_cycles = irq_cycles;
        pending = true;
        if (rt_sem_release(control_sem) != RT_EOK)
        {
            ++missed;
            pending = false;
        }
    }
}

static void stop_motors(flight_control_t *fc)
{
    const uint16_t stop[DSHOT_CHANNEL_MAX] = {0};
    flight_control_inhibit(fc);
    if (!dshot600_prepare(stop))
    {
        // The driver has disabled the failed DMA batch and cleared its outputs.
        ++dshot_errors;
        if (!dshot600_prepare(stop))
            return;
    }
    rt_base_t level = rt_hw_interrupt_disable();
    dshot600_commit();
    rt_hw_interrupt_enable(level);
}

/* Do not publish a normal command if a new overrun was detected during SPI,
 * fusion, control or DMA staging. Sending stop always takes precedence. */
static bool expired(uint32_t lost, uint32_t irq_cycles, uint32_t period)
{
    return missed != lost || (uint32_t)(DWT->CYCCNT - irq_cycles) >= 2U * period;
}

static bool control_step(flight_control_t *fc, uint32_t lost, uint32_t irq_cycles, uint32_t period)
{
    elrsDev_t rx;
    const bool valid = rx_get_control_snapshot(&rx, fc->armed);
    if (valid)
    {
        flight_control_set_rc(fc, rx.ch1_roll * 0.001f, rx.ch2_pitch * 0.001f,
                              rx.ch4_yaw * 0.001f, (rx.ch3_throttle + 1000) / 2000.0f);
    }
    flight_control_set_attitude(fc, Att_Angle.rol, Att_Angle.pit, Att_Angle.yaw);
    flight_control_set_gyro(fc, -Gyr_filt.Y * 57.29578f, Gyr_filt.X * 57.29578f, -Gyr_filt.Z * 57.29578f);
    fc->ekf_ready = position_get_snapshot(&fc->pos_n, &fc->pos_e, &fc->pos_alt);
    fc->heading_valid = flight_heading_deg(&fc->heading_deg);
    flight_control_switches(fc, valid, valid ? rx.ch5_arm : 0, valid ? rx.ch7_mode : 0);
    flight_control_update(fc);
    uint16_t values[DSHOT_CHANNEL_MAX];
    for (unsigned i = 0; i < DSHOT_CHANNEL_MAX; ++i)
        values[i] = flight_motor_command(fc->motor[DSHOT_CHANNEL_MAX-1-i], fc->armed);
    if (!dshot600_prepare(values))
    {
        ++dshot_errors;
        return false;
    }
    rt_base_t level = rt_hw_interrupt_disable();
    bool ok = !expired(lost, irq_cycles, period);
    if (ok)
        dshot600_commit();
    rt_hw_interrupt_enable(level);
    if (!ok)
        ++stale_controls;
    return ok;
}

static void flight_control_thread_entry(void *parameter)
{
    flight_control_t *fc = parameter;
    unsigned phase = 0, empty_run = 0;
    uint32_t previous_missed = 0, last_start = 0;
    bool have_start = false;
    const uint32_t period = SystemCoreClock / CONTROL_TIMER_HZ;
    const int32_t timeout = (int32_t)rt_tick_from_millisecond(5);
    for (;;)
    {
        // 8 kHz 触发中断停止时，线程仍有机会发送停机指令。
        if (rt_sem_take(control_sem, timeout) != RT_EOK)
        {
            imu_valid = false;
            ++timeouts;
            have_start = false;
            stop_motors(fc);
            phase = empty_run = 0;
            continue;
        }
        // 单核上成对取出时间戳和漏拍数，再允许 ISR 发布下一拍。
        rt_base_t level = rt_hw_interrupt_disable();
        const uint32_t start = DWT->CYCCNT;
        const uint32_t irq_cycles = pending_cycles;
        const uint32_t lost = missed;
        pending = false;
        rt_hw_interrupt_enable(level);

        const uint32_t wake = start - irq_cycles;
        if (wake > wake_max)
            wake_max = wake;
        const uint32_t gap = start - last_start;
        if (have_start)
        {
            const uint32_t jitter = gap > period ? gap - period : period - gap;
            if (jitter > jitter_max)
                jitter_max = jitter;
        }
        // 即使关中断导致多个溢出合为一次，也能检测到迟到的唤醒。
        bool late = have_start && gap >= 2U * period;
        if (late)
            ++late_wakes;
        have_start = true;
        last_start = start;
        const rt_tick_t sample_tick = rt_tick_get();
        imu_sample_result_t sample = !late && lost == previous_missed ?
                                     IMU_Read_Sample() : IMU_SAMPLE_ERROR;
        previous_missed = lost;
        bool ok = sample == IMU_SAMPLE_NEW;
        if (sample == IMU_SAMPLE_NONE)
        {
            // A poll without DRDY is not a new measurement. Never integrate it,
            // refresh its timestamp or advance the control divider.
            ++empty_samples;
            ok = ++empty_run < IMU_EMPTY_LIMIT;
            if (!ok)
                ++empty_faults;
        }
        else if (ok)
        {
            empty_run = 0;
            if (fabsf(Gyr_filt.Z) < 0.004f)
                Gyr_filt.Z = 0;
            ok = IMUupdate(&Gyr_filt, &Acc_filt, &Att_Angle);
        }
        if (ok && expired(lost, irq_cycles, period))
        {
            ++stale_controls;
            ok = false;
        }
        if (ok && sample == IMU_SAMPLE_NEW)
        {
            imu_sample_tick = sample_tick;
            imu_sample_missed = lost;
            imu_valid = true;
            if (++phase == 2)
            {
                phase = 0;
                ok = control_step(fc, lost, irq_cycles, period);
            }
        }
        if (!ok)
        {
            imu_valid = false;
            ++bad_samples;
            stop_motors(fc);
            phase = empty_run = 0;
        }
        // 无符号减法允许 CYCCNT 回绕。超预算按 ISR 入口至本拍处理结束统计。
        const uint32_t end = DWT->CYCCNT;
        const uint32_t elapsed = end - start;
        const uint32_t response = end - irq_cycles;
        if (elapsed > max_cycles)
            max_cycles = elapsed;
        if (response > response_max)
            response_max = response;
        if (response > period)
            ++over_budget;
    }
}

bool flight_control_start(void)
{
    imu_valid = false;
    flight_control_init(&g_flight_control);
    control_sem = rt_sem_create("ctrl", 0, RT_IPC_FLAG_PRIO);
    if (!control_sem)
        return false;
    rt_thread_t thread = rt_thread_create("fc", flight_control_thread_entry,
                                           &g_flight_control, 3072, FC_PRIORITY_CONTROL, FC_SLICE_TICKS);
    if (thread && rt_thread_startup(thread) == RT_EOK)
        return true;
    if (thread)
        rt_thread_delete(thread);
    rt_sem_delete(control_sem);
    control_sem = RT_NULL;
    return false;
}

static void fc_status(void)
{
    // 快照完成后立即恢复中断，所有格式化和控制台 I/O 都在临界区之外。
    rt_base_t level = rt_hw_interrupt_disable();
    const int armed = g_flight_control.armed, mode = g_flight_control.mode;
    const int nav = g_flight_control.ekf_ready, heading = g_flight_control.heading_valid;
    const int blocked = g_flight_control.hold_inhibited;
    const unsigned runtime = max_cycles, dropped = missed, rejected = bad_samples;
    const unsigned expired = timeouts, late = late_wakes;
    const unsigned wake = wake_max, jitter = jitter_max, response = response_max, over = over_budget;
    const unsigned empty = empty_samples, unavailable = empty_faults;
    const unsigned aborted = stale_controls, dma_faults = dshot_errors;
    rt_hw_interrupt_enable(level);
    rt_kprintf("armed=%d mode=%d nav=%d heading=%d hold_blocked=%d\n",
               armed, mode, nav, heading, blocked);
    rt_kprintf("max_cycles=%u missed=%u rejected=%u\n", runtime, dropped, rejected);
    rt_kprintf("timer_timeouts=%u late=%u\n", expired, late);
    rt_kprintf("period_cycles=%u wake_max=%u jitter_max=%u response_max=%u\n",
               (unsigned)(SystemCoreClock / CONTROL_TIMER_HZ), wake, jitter, response);
    rt_kprintf("over_budget=%u rx_missed=%u nav_missed=%u\n",
               over, (unsigned)fc_schedule_rx_missed(), (unsigned)fc_schedule_nav_missed());
    rt_kprintf("telemetry_missed=%u telemetry_errors=%u\n",
               (unsigned)fc_schedule_telemetry_missed(), (unsigned)fc_telemetry_errors());
    rt_kprintf("imu_empty=%u imu_stale=%u stale_output=%u dshot_errors=%u\n",
               empty, unavailable, aborted, dma_faults);
#ifdef MOON_IO_ERROR_COUNTERS
    extern volatile rt_uint32_t moon_serial_overflow_count, moon_spi_error_count;
    rt_kprintf("uart_overflows=%u spi_errors=%u\n",
               (unsigned)moon_serial_overflow_count, (unsigned)moon_spi_error_count);
#endif
}
MSH_CMD_EXPORT(fc_status, Show flight state and scheduling diagnostics in CPU cycles);
