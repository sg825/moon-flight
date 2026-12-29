#include "ano_data.h"
#include "bmp280.h"
#include "bz121.h"
#include "elrs.h"
#include "flight_control.h"
#include "flight_schedule.h"
#include "icm42688.h"
#include "imu.h"
#include <math.h>
#include <rtthread.h>

/* UART3 115200 8N1 每秒最多 11520 字节。每个 5 ms 时隙至多发送一条消息，
 * GPS 文本预留两个时隙。遥控有效时每秒二进制共 3204 字节。 */
#define SLOT_MS 5U
#define SLOTS_PER_SECOND 200U
static fc_schedule_t telemetry_schedule;

uint32_t fc_schedule_telemetry_missed(void)
{
    return telemetry_schedule.missed;
}

#if ANO_SEND_IMU_RAW
static int16_t raw[6];
static bool raw_pending;

/* 调用者只在短调度锁内拷贝六轴原始读数，换算和发送均在锁外。 */
static void capture_imu(void)
{
    for (int i = 0; i < 3; ++i)
    {
        raw[i] = g_icm_accgyro.accData[i];
        raw[i+3] = g_icm_accgyro.gyroData[i];
    }
}
#endif

#if ANO_SEND_EULER || PRINT_EULER
static void send_angle(bool text)
{
    rt_enter_critical();
    if (!flight_imu_fresh())
    {
#if ANO_SEND_IMU_RAW
        raw_pending = false;
#endif
        rt_exit_critical();
        return;
    }
    FLOAT_ANGLE angle = Att_Angle;
#if ANO_SEND_IMU_RAW
    /* 相邻的姿态与 IMU 帧使用同一次采样，错过 IMU 时隙后不再复用。 */
    if (!text)
    {
        capture_imu();
        raw_pending = true;
    }
#endif
    rt_exit_critical();

    if (text)
    {
        char line[48];
        int n = 0;
        if (isfinite(angle.pit) && isfinite(angle.rol) && isfinite(angle.yaw) &&
            fabsf(angle.pit) <= 180 && fabsf(angle.rol) <= 180)
            n = rt_snprintf(line, sizeof(line), "pit:%d rol:%d yaw:%d\r\n",
                (int)(angle.pit * 100), (int)(angle.rol * 100),
                (int)(remainderf(angle.yaw, 360.0f) * 100));
        ano_send_text(line, n, sizeof(line));
    }
    else
        ANO_DT_Send_Euler_Angles(angle.pit, angle.rol, angle.yaw);
}
#endif

#if ANO_SEND_GPS || PRINT_GPS
static int16_t velocity_cm_s(int32_t mm_s)
{
    int32_t value = mm_s / 10;
    return value > INT16_MAX ? INT16_MAX : value < INT16_MIN ? INT16_MIN : (int16_t)value;
}

static void send_gps(bool text)
{
    rt_enter_critical();
    gps_data_t gps = g_bz121_gps.data;
    rt_exit_critical();

    if (!gps.sequence || !(gps.fix_status & 1U) || gps.invalid_llh ||
        (uint32_t)(rt_tick_get_millisecond() - gps.update_ms) >= GPS_MAX_AGE_MS)
        gps.fix_type = GPS_FIX_NONE;
    if (text)
    {
        char line[88];
        int n = rt_snprintf(line, sizeof(line),
            "GPS fix=%d lng=%d lat=%d alt_mm=%d pdop_x100=%d\r\n",
            gps.fix_type, (int)gps.lon, (int)gps.lat, (int)gps.alt_msl, gps.pDOP);
        ano_send_text(line, n, sizeof(line));
    }
    else
        ANO_DT_Send_GPS_Data(gps.fix_type, gps.num_sats, gps.lon, gps.lat, gps.alt_msl,
            velocity_cm_s(gps.vel_n), velocity_cm_s(gps.vel_e), velocity_cm_s(gps.vel_d),
            gps.pDOP > 20000 ? 200 : gps.pDOP / 100,
            gps.sAcc > 20000 ? 200 : gps.sAcc / 100,
            gps.vAcc > 20000 ? 200 : gps.vAcc / 100);
}
#endif

#if ANO_SEND_BARO || PRINT_BARO
static void send_baro(bool text)
{
    rt_enter_critical();
    bool valid = g_bmp280_baro.valid;
    int32_t altitude = g_bmp280_baro.altitude, temp = g_bmp280_baro.temp;
    rt_exit_critical();

    if (text)
    {
        char line[60];
        int n = rt_snprintf(line, sizeof(line), "BARO valid=%d alt_cm=%d temp_x100=%d\r\n",
                            valid, (int)altitude, (int)temp);
        ano_send_text(line, n, sizeof(line));
    }
    else
        ANO_DT_Send_Sensor_Data(0, 0, 0, altitude, temp / 10, !valid, 0);
}
#endif

#if ANO_SEND_RC
static void send_rc(bool extended)
{
    elrsDev_t rc;
    /* 失联保护用的安全值并非真实摇杆输入，禁止作为遥测发送。 */
    if (!rx_get_snapshot(&rc))
        return;
    const int16_t *ch = rc.scaled_channels;
    if (extended)
        ANO_DT_Send_RC_ExData(ch[10], ch[11], ch[12], ch[13]);
    else
        ANO_DT_Send_RC_ChData(ch[0], ch[1], ch[2], ch[3], ch[4],
                             ch[5], ch[6], ch[7], ch[8], ch[9]);
}
#endif

/* 40 个时隙为 200 ms。姿态、IMU 各 50 Hz，RC、气压各 25 Hz，RC 扩展 8 Hz，
 * GPS 10 Hz，PID 每秒两次。文本姿态、气压各 10 Hz，GPS 5 Hz。 */
static void send_slot(unsigned slot)
{
    switch (slot % 8U)
    {
    case 0:
    case 4:
#if ANO_SEND_EULER
        send_angle(false);
#endif
        break;
    case 1:
    case 5:
#if ANO_SEND_IMU_RAW
        /* 姿态帧后也可能丢样，发送原始数据前再次检查。 */
        rt_enter_critical();
        if (!flight_imu_fresh())
        {
            raw_pending = false;
            rt_exit_critical();
            break;
        }
        if (!raw_pending)
            capture_imu();
        raw_pending = false;
        rt_exit_critical();
        ANO_DT_Send_IMU_RawData(raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], 0);
#endif
        break;
    case 2:
#if ANO_SEND_RC
        send_rc(false);
#endif
        break;
    case 3:
#if ANO_SEND_BARO
        send_baro(false);
#endif
        break;
    case 6:
        switch (slot % 40U)
        {
#if ANO_SEND_GPS
        case 6: case 22: send_gps(false); break;
#endif
#if PRINT_EULER
        case 14: case 30: send_angle(true); break;
#endif
#if PRINT_GPS
        case 38: send_gps(true); break;
#endif
        default: break;
        }
        break;
    case 7:
#if ANO_SEND_RC
        /* 复用每组的空闲时隙，保留 15、111 给 PID。扩展帧最大间隔 200 ms。 */
        if ((slot % 40U == 15U || slot % 40U == 31U) && slot != 15U && slot != 111U)
            send_rc(true);
#endif
#if PRINT_BARO
        if (slot % 40U == 7U || slot % 40U == 23U)
            send_baro(true);
#endif
#if ANO_SEND_PID
        if (slot == 15U || slot == 111U)
        {
            rt_enter_critical();
            pid_controller_t r = g_flight_control.pid_rate_roll;
            pid_controller_t p = g_flight_control.pid_rate_pitch;
            pid_controller_t y = g_flight_control.pid_rate_yaw;
            float limit = rate_limit_max;
            rt_exit_critical();
            ANO_DT_Send_PID_Params(r.kp,p.kp,y.kp,r.ki,p.ki,y.ki,r.kd,p.kd,y.kd,limit);
        }
#endif
        break;
    }
}

static void ano_send_thread_entry(void *parameter)
{
    (void)parameter;
    unsigned slot = 0;
    bool due = true;
    fc_schedule_init(&telemetry_schedule, SLOT_MS);
    const rt_tick_t period = telemetry_schedule.period;
    while (1)
    {
        if (due)
            send_slot(slot);
        unsigned width = PRINT_GPS && slot % 40U == 38U ? 2U : 1U;
        telemetry_schedule.period = period * width;
        rt_tick_t release = telemetry_schedule.release;
        uint32_t skipped = fc_schedule_wait(&telemetry_schedule);
        /* 等待被提前打断时不重复发送，迟到时直接到最新时隙。 */
        due = telemetry_schedule.release != release;
        if (!due)
            continue;
#if ANO_SEND_IMU_RAW
        if (skipped)
            raw_pending = false;
#endif
        slot = (slot + width * (1U + skipped % SLOTS_PER_SECOND)) % SLOTS_PER_SECOND;
    }
}

int ano_update_init(void)
{
    rt_thread_t thread = rt_thread_create("ano", ano_send_thread_entry, RT_NULL, 2048,
                                          FC_PRIORITY_TELEMETRY, FC_SLICE_TICKS);
    if (!thread)
        return -RT_ENOMEM;
    if (rt_thread_startup(thread) == RT_EOK)
        return 0;
    rt_thread_delete(thread);
    return -RT_ERROR;
}
