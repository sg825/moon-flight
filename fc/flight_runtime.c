#include "flight_control.h"
#include "at32f435_437.h"
#include "dshot600.h"
#include "elrs.h"
#include "imu.h"
#include "position_ekf.h"
#include "position_init.h"
#include <math.h>
#include <rtthread.h>

position_ekf_t g_position_ekf;
static rt_sem_t control_sem;
static volatile bool pending;
static volatile uint32_t missed, max_cycles, bad_samples, timeouts, late_wakes;

// 六轴 IMU 的相对偏航不能充当真北航向。由有绝对航向源的板级实现覆盖。
rt_weak bool flight_heading_deg(float *heading)
{
    *heading = 0;
    return false;
}

void flight_timer_tick(void)
{
    // 若上一拍尚未消费，只保留一次唤醒，防止拿同一个样本反复积分。
    if (pending)
        ++missed;
    else if (control_sem != RT_NULL)
    {
        pending = true;
        if (rt_sem_release(control_sem) != RT_EOK)
        {
            ++missed;
            pending = false;
        }
    }
}

static void send_motors(const flight_control_t *fc)
{
    for (int i = 0; i < 4; ++i)
        dshot600_send_packet((dshot_channel_e)i, flight_motor_command(fc->motor[3-i], fc->armed));
}

static void control_step(flight_control_t *fc)
{
    elrsDev_t rx;
    const bool valid = rx_get_snapshot(&rx);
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
    send_motors(fc);
}

static void flight_control_thread_entry(void *parameter)
{
    flight_control_t *fc = parameter;
    unsigned phase = 0;
    uint32_t previous_missed = 0, last_start = 0;
    bool have_start = false;
    const uint32_t max_gap = SystemCoreClock / 4000U; // 两个 8 kHz 周期
    for (;;)
    {
        // 8 kHz 触发中断停止时，线程仍有机会发送停机指令。
        if (rt_sem_take(control_sem, rt_tick_from_millisecond(5)) != RT_EOK)
        {
            ++timeouts;
            have_start = false;
            flight_control_inhibit(fc);
            send_motors(fc);
            phase = 0;
            continue;
        }
        pending = false;
        uint32_t start = DWT->CYCCNT;
        uint32_t lost = missed;
        // 即使关中断导致多个溢出合为一次，也能检测到迟到的唤醒。
        bool late = have_start && (uint32_t)(start - last_start) >= max_gap;
        if (late)
            ++late_wakes;
        have_start = true;
        last_start = start;
        bool ok = !late && lost == previous_missed && IMU_Prepare_Data();
        previous_missed = lost;
        if (ok)
        {
            if (fabsf(Gyr_filt.Z) < 0.004f)
                Gyr_filt.Z = 0;
            ok = IMUupdate(&Gyr_filt, &Acc_filt, &Att_Angle);
        }
        if (!ok)
        {
            ++bad_samples;
            flight_control_inhibit(fc);
            send_motors(fc);
            phase = 0;
        }
        else if (++phase == 2)
        {
            phase = 0;
            control_step(fc);
        }
        uint32_t elapsed = DWT->CYCCNT - start;
        if (elapsed > max_cycles)
            max_cycles = elapsed;
    }
}

bool flight_control_start(void)
{
    flight_control_init(&g_flight_control);
    control_sem = rt_sem_create("ctrl", 0, RT_IPC_FLAG_PRIO);
    if (!control_sem)
        return false;
    rt_thread_t thread = rt_thread_create("fc", flight_control_thread_entry,
                                           &g_flight_control, 3072, 11, 10);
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
    rt_kprintf("armed=%d mode=%d nav=%d heading=%d hold_blocked=%d\n",
               g_flight_control.armed, g_flight_control.mode, g_flight_control.ekf_ready,
               g_flight_control.heading_valid, g_flight_control.hold_inhibited);
    rt_kprintf("max_cycles=%u missed=%u rejected=%u timer_timeouts=%u late=%u\n",
               (unsigned)max_cycles, (unsigned)missed, (unsigned)bad_samples, (unsigned)timeouts, (unsigned)late_wakes);
#ifdef MOON_IO_ERROR_COUNTERS
    extern volatile rt_uint32_t moon_serial_overflow_count, moon_spi_error_count;
    rt_kprintf("uart_overflows=%u spi_errors=%u\n",
               (unsigned)moon_serial_overflow_count, (unsigned)moon_spi_error_count);
#endif
}
MSH_CMD_EXPORT(fc_status, Show flight state and worst processing time in CPU cycles);
