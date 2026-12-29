#include "position_init.h"
#include "flight_schedule.h"
#include "bmp280.h"
#include "bz121.h"
#include "position_ekf.h"
#include <math.h>
#include <rthw.h>
#include <rtthread.h>

#define BARO_MAX_AGE_MS 100U
#define GPS_READ_LIMIT 512U
#define NAV_PERIOD_MS 5

typedef struct {
    float north, east, alt;
    uint32_t gps_ms, baro_ms;
    bool valid;
} position_snapshot_t;

static position_snapshot_t published;
static uint32_t last_loop_ms, last_baro_ms, last_gps_sequence;
static fc_schedule_t nav_schedule;

uint32_t fc_schedule_nav_missed(void)
{
    return nav_schedule.missed;
}

/* 单核 AT32。临界区仅复制一次快照，不能在关中断期间执行 SPI、浮点计算或日志。 */
static void publish_snapshot(void)
{
    position_snapshot_t next = {0};
    next.valid = position_ekf_ready(&g_position_ekf);
    if (next.valid)
    {
        position_ekf_get_position(&g_position_ekf, &next.north, &next.east, &next.alt);
        next.gps_ms = g_bz121_gps.data.update_ms;
        next.baro_ms = last_baro_ms;
    }
    rt_base_t level = rt_hw_interrupt_disable();
    published = next;
    rt_hw_interrupt_enable(level);
}

bool position_get_snapshot(float *north, float *east, float *alt)
{
    rt_base_t level = rt_hw_interrupt_disable();
    position_snapshot_t s = published;
    rt_hw_interrupt_enable(level);
    uint32_t now = rt_tick_get_millisecond();
    bool ok = s.valid && (now - s.gps_ms < GPS_MAX_AGE_MS) &&
              (now - s.baro_ms < BARO_MAX_AGE_MS) &&
              isfinite(s.north) && isfinite(s.east) && isfinite(s.alt);
    if (north) *north = ok ? s.north : 0.0f;
    if (east) *east = ok ? s.east : 0.0f;
    if (alt) *alt = ok ? s.alt : 0.0f;
    return ok;
}

static bool read_gps(rt_device_t uart)
{
    if (!uart)
        return false;
    uint8_t buf[64];
    /* 限制每轮最多清空一个串口缓冲区，避免阻塞气压计。 */
    for (unsigned int n = 0; n < GPS_READ_LIMIT / sizeof(buf); ++n)
    {
        rt_ssize_t len = rt_device_read(uart, 0, buf, sizeof(buf));
        if (len < 0 || len > (rt_ssize_t)sizeof(buf))
            return false;
        for (rt_ssize_t i = 0; i < len; ++i)
            g_bz121_gps.update(&g_bz121_gps, buf[i]);
        if (len < (rt_ssize_t)sizeof(buf))
            break;
    }
    return true;
}

static void position_poll(rt_device_t uart)
{
    bool gps_ok = read_gps(uart);
    baroDev_t *baro = &g_bmp280_baro;
    bool baro_new = baro->read_press && baro->read_press(baro);
    uint32_t now = rt_tick_get_millisecond();
    position_ekf_t *ekf = &g_position_ekf;
    position_ekf_predict(ekf, (now - last_loop_ms) * 0.001f);
    last_loop_ms = now;

    if (baro_new && baro->valid)
    {
        baro->altitude = baro->get_altitude(baro, 101325U);
        position_ekf_update_baro(ekf, baro->altitude * 0.01f);
        last_baro_ms = now;
    }
    else if (!baro->valid || now - last_baro_ms >= BARO_MAX_AGE_MS)
        ekf->baro_valid = 0;

    const gps_data_t *gps = &g_bz121_gps.data;
    if (!gps_ok || !g_bz121_gps.data_ready(&g_bz121_gps))
        ekf->gps_valid = 0;
    else if (gps->sequence != last_gps_sequence)
        position_ekf_update_gps(ekf, gps->lat, gps->lon,
                                gps->vel_n * 0.001f, gps->vel_e * 0.001f, gps->pDOP);
    last_gps_sequence = gps->sequence;
    publish_snapshot();
}

static void position_thread_entry(void *parameter)
{
    (void)parameter;
    rt_device_t uart = bz121_get_uart_dev();
    last_loop_ms = rt_tick_get_millisecond();
    fc_schedule_init(&nav_schedule, NAV_PERIOD_MS);
    while (1)
    {
        position_poll(uart);
        fc_schedule_wait(&nav_schedule);
    }
}

void position_sensor_init(void)
{
    position_ekf_init(&g_position_ekf, 0.0f, 0.0f);
    last_baro_ms = last_gps_sequence = 0;
    publish_snapshot();
    bool baro_ok = baro_init(&g_bmp280_baro);
    bool gps_ok = gps_init(&g_bz121_gps);
    if (!baro_ok || !gps_ok)
        rt_kprintf("[NAV] HOLD unavailable: baro=%d GPS=%d\n", baro_ok, gps_ok);
    if (!baro_ok && !gps_ok)
        return;

    rt_thread_t thread = rt_thread_create("position", position_thread_entry,
                                          RT_NULL, 2048, FC_PRIORITY_NAV, FC_SLICE_TICKS);
    if (!thread || rt_thread_startup(thread) != RT_EOK)
    {
        if (thread)
            rt_thread_delete(thread);
        rt_kprintf("[NAV] Position task unavailable\n");
    }
}
