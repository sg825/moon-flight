#include "ano_data.h"
#include "bmp280.h"
#include "bz121.h"
#include "elrs.h"
#include "flight_control.h"
#include "icm42688.h"
#include "imu.h"
#include <rtthread.h>

// ==================== 配置 ====================
#define ANO_SEND_PERIOD 10 // 发送周期 (ms)

// 调试串口 115200，周期较慢的帧分频发送。
static void ano_send_thread_entry(void *parameter)
{
    (void)parameter;
    unsigned tick = 0;
    while (1)
    {
        ++tick;
#if ANO_SEND_EULER || PRINT_EULER
        rt_enter_critical();
        FLOAT_ANGLE angle = Att_Angle;
        rt_exit_critical();
#endif
#if ANO_SEND_EULER
        ANO_DT_Send_Euler_Angles(angle.pit, angle.rol, angle.yaw);
#endif
#if PRINT_EULER
        rt_kprintf("pit:%d rol:%d yaw:%d\n", (int)(angle.pit * 100),
                   (int)(angle.rol * 100), (int)(angle.yaw * 100));
#endif
#if ANO_SEND_IMU_RAW
        int16_t raw[6];
        rt_enter_critical();
        for (int i = 0; i < 3; ++i)
        {
            raw[i] = g_icm_accgyro.accData[i];
            raw[i+3] = g_icm_accgyro.gyroData[i];
        }
        rt_exit_critical();
        ANO_DT_Send_IMU_RawData(raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], 0);
#endif
#if ANO_SEND_PID
        if (tick % 50 == 0)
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
#if ANO_SEND_GPS || PRINT_GPS
        if (tick % 10 == 0)
        {
            rt_enter_critical();
            gps_data_t gps = g_bz121_gps.data;
            rt_exit_critical();
            if (!gps.sequence || !(gps.fix_status & 1U) || gps.invalid_llh ||
                rt_tick_get_millisecond() - gps.update_ms >= GPS_MAX_AGE_MS)
                gps.fix_type = GPS_FIX_NONE;
#if ANO_SEND_GPS
            ANO_DT_Send_GPS_Data(gps.fix_type, gps.num_sats, gps.lon, gps.lat, gps.alt_msl,
                gps.vel_n / 10, gps.vel_e / 10, gps.vel_d / 10,
                gps.pDOP > 20000 ? 200 : gps.pDOP / 100,
                gps.sAcc > 20000 ? 200 : gps.sAcc / 100,
                gps.vAcc > 20000 ? 200 : gps.vAcc / 100);
#endif
#if PRINT_GPS
            rt_kprintf("GPS fix=%d lng=%d lat=%d alt_mm=%d pdop_x100=%d\n",
                       gps.fix_type, gps.lon, gps.lat, gps.alt_msl, gps.pDOP);
#endif
        }
#endif
#if ANO_SEND_BARO || PRINT_BARO
        if (tick % 4 == 0)
        {
            rt_enter_critical();
            baroDev_t b = g_bmp280_baro;
            rt_exit_critical();
#if ANO_SEND_BARO
            ANO_DT_Send_Sensor_Data(0, 0, 0, b.altitude, b.temp / 10, !b.valid, 0);
#endif
#if PRINT_BARO
            rt_kprintf("BARO valid=%d alt_cm=%d temp_x100=%d\n", b.valid, b.altitude, b.temp);
#endif
        }
#endif
#if ANO_SEND_RC
        if (tick % 2 == 0)
        {
            elrsDev_t rc;
            rx_get_snapshot(&rc);
            ANO_DT_Send_RC_ChData(rc.ch1_roll, rc.ch2_pitch, rc.ch3_throttle, rc.ch4_yaw,
                rc.ch5_arm, rc.ch6_aux2, rc.ch7_mode, rc.ch8_aux4, 0, 0);
        }
#endif
        rt_thread_mdelay(ANO_SEND_PERIOD);
    }
}

int ano_update_init(void)
{
    rt_thread_t thread = rt_thread_create("ano", ano_send_thread_entry, RT_NULL, 2048, 20, 10);
    if (!thread)
        return -RT_ENOMEM;
    if (rt_thread_startup(thread) == RT_EOK)
        return 0;
    rt_thread_delete(thread);
    return -RT_ERROR;
}
