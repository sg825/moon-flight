#include "ano_data.h"
#include "bmp280.h"
#include "bz121.h"
#include "elrs.h"
#include "flight_control.h"
#include "flight_schedule.h"
#include "icm42688.h"
#include "imu.h"
#include <assert.h>
#include <setjmp.h>
#include <string.h>

flight_control_t g_flight_control;
float rate_limit_max = 360;
gpsDev_t g_bz121_gps;
baroDev_t g_bmp280_baro;
FLOAT_ANGLE Att_Angle;
accgyroDev_t g_icm_accgyro;
static jmp_buf stop;
static void (*run_thread)(void *);
static unsigned locked, bytes, messages, counts[256], max_bytes;
static uint32_t us, slot_start;
static int stall, unavailable, fail_at;
enum link_mode { ONLINE, OFFLINE, INTERRUPTION };
static enum link_mode link;
enum imu_mode { FRESH, NO_IMU, LOST_SAMPLES };
static enum imu_mode imu;
static const int16_t channels[14] = {1, -2, 3, -4, 5, -6, 7, -8,
                                     -901, 1000, 111, -222, 333, -444};
static uint8_t packet[96];
static unsigned used;
static const uint32_t origin = UINT32_MAX - 480U; /* Force wrap mid-trace. */

rt_tick_t rt_tick_get(void) { return origin + us / 1000U; }
uint32_t rt_tick_get_millisecond(void) { return rt_tick_get(); }
rt_tick_t rt_tick_from_millisecond(int32_t ms) { return (rt_tick_t)ms; }
void rt_enter_critical(void) { assert(!locked); ++locked; }
void rt_exit_critical(void) { assert(locked == 1); --locked; }

rt_thread_t rt_thread_create(const char *name, void (*entry)(void *), void *arg,
                             int stack, int prio, int slice)
{
    assert(!strcmp(name,"ano") && !arg && stack >= 1024);
    assert(prio == 18 && slice == 5);
    run_thread = entry;
    return &locked;
}
int rt_thread_startup(rt_thread_t thread) { assert(thread); return 0; }
void rt_thread_delete(rt_thread_t thread) { (void)thread; assert(0); }
static bool valid_link(uint32_t at_us)
{
    return link == ONLINE || (link == INTERRUPTION && (at_us < 250000U || at_us >= 750000U));
}

static bool valid_imu(uint32_t at_us)
{
    return imu == FRESH || (imu == LOST_SAMPLES && (at_us < 5000U || at_us >= 205000U));
}

bool flight_imu_fresh(void) { return valid_imu(us); }

bool rx_get_snapshot(elrsDev_t *out)
{
    assert(!locked);
    memset(out, 0, sizeof(*out));
    if (valid_link(us))
    {
        memcpy(out->scaled_channels, channels, sizeof(channels));
        out->is_connected = true;
        return true;
    }
    out->ch3_throttle = out->ch5_arm = -1000;
    return false;
}

static int put_byte(struct rt_serial_device *dev, char c)
{
    assert(dev && !locked && used < sizeof(packet));
    if (fail_at && used + 1U == (unsigned)fail_at)
        return -1;
    if (!used)
        slot_start = us;
    packet[used++] = (uint8_t)c;
    /* Model the on-wire cost, rounding up 10 bits per byte at 115200 baud. */
    us += 87;
    return 1;
}
struct rt_serial_device *rt_console_get_device(void)
{
    static struct uart_ops ops = {put_byte};
    static struct rt_serial_device device = {&ops};
    return unavailable ? NULL : &device;
}

static void check_message(rt_tick_t period)
{
    if (!used)
        return;
    assert(slot_start % 5000U == 0 && used * 87U <= period * 1000U);
    ++messages;
    bytes += used;
    if (used > max_bytes) max_bytes = used;
    if (packet[0] == 0xaa)
    {
        assert(used >= 6 && packet[1] == 0xff && used == packet[3] + 6U);
        uint8_t sc = 0, ac = 0;
        for (unsigned i = 0; i < used - 2; ++i)
        {
            sc += packet[i];
            ac += sc;
        }
        assert(sc == packet[used-2] && ac == packet[used-1]);
        ++counts[packet[2]];
        if (packet[2] == 1 || packet[2] == 3)
            assert(valid_imu(slot_start));
        if (packet[2] == 3)
            g_icm_accgyro.accData[0] = 99; /* Must not tear the adjacent IMU sample. */
        if (packet[2] == 1)
        {
            assert(packet[4] == (imu == LOST_SAMPLES && slot_start == 205000U ? 66 : 42));
            assert(packet[8] == 0 && packet[9] == 8); /* 2048 LSB/g */
        }
        if (packet[2] == 0x30)
        {
            assert(packet[4] == (slot_start < 500000U ? GPS_FIX_3D : GPS_FIX_NONE));
            assert(packet[18] == 255 && packet[19] == 127); /* clipped velocity */
        }
        if (packet[2] == 0x40 || packet[2] == 0x41)
        {
            assert(valid_link(slot_start));
            int first = packet[2] == 0x40 ? 0 : 10;
            assert(packet[3] == (first == 0 ? 20 : 8));
            for (int i = 0; i < packet[3] / 2; ++i)
                assert((int16_t)(packet[4+2*i] | (packet[5+2*i] << 8)) == channels[first+i]);
        }
    }
    else
    {
        assert(used >= 4 && packet[used-2] == '\r' && packet[used-1] == '\n');
        assert(!memchr(packet, '\n', used-1));
        assert(packet[0] == 'p' || packet[0] == 'B' || packet[0] == 'G');
        if (packet[0] == 'p')
            assert(valid_imu(slot_start));
        ++counts[packet[0]];
    }
    used = 0;
}

int rt_thread_delay_until(rt_tick_t *previous, rt_tick_t period)
{
    assert(!locked && (period == 5 || period == 10));
    check_message(period);
    *previous += period;
    uint32_t target = (*previous - origin) * 1000U;
    assert(target >= us);
    us = target;
    if (stall && us == 5000U)
    {
        us += 20000U; /* wake at slot 5, skip slots 1..4 */
        g_icm_accgyro.accData[0] = 42;
    }
    if (us % 20000U == 0)
        g_icm_accgyro.accData[0] = 42;
    /* Fault between attitude and raw slots. The first resumed slot must
     * capture the new IMU sample even though there was no preceding angle. */
    if (imu == LOST_SAMPLES && us == 205000U)
        g_icm_accgyro.accData[0] = 66;
    if (us >= 1000000U)
        longjmp(stop, 1);
    return RT_EOK;
}
int rt_thread_delay(rt_tick_t ticks) { (void)ticks; assert(0); return -1; }

static void simulate(int delayed)
{
    stall = delayed;
    us = bytes = messages = used = max_bytes = 0;
    memset(counts, 0, sizeof(counts));
    g_icm_accgyro.accData[0] = 42;
    g_icm_accgyro.accData[2] = 2048;
    Att_Angle = (FLOAT_ANGLE){-90, -180, -179};
    gps_data_t *g = &g_bz121_gps.data;
    g->sequence = g->fix_status = 1;
    g->update_ms = origin;
    g->fix_type = GPS_FIX_3D;
    g->lon = -1800000000;
    g->lat = -900000000;
    g->alt_msl = -1234567890;
    g->vel_n = INT32_MAX;
    g->pDOP = UINT16_MAX;
    g_bmp280_baro.altitude = -1234567890;
    g_bmp280_baro.temp = -4000;
    if (!setjmp(stop))
        run_thread(NULL);
    assert(fc_schedule_telemetry_missed() == (delayed ? 4U : 0U));
    assert(fc_telemetry_errors() == 0 && !locked);
}

int main(void)
{
    assert(ano_update_init() == 0);
    simulate(0);
    assert(counts[3] == MOON_BINARY*50 && counts[1] == MOON_BINARY*50);
    assert(counts[2] == MOON_BINARY*25 && counts[0x40] == MOON_BINARY*25);
    assert(counts[0x30] == MOON_BINARY*10 && counts[0xf4] == MOON_BINARY*2);
    assert(counts['p'] == MOON_TEXT*10 && counts['B'] == MOON_TEXT*10 && counts['G'] == MOON_TEXT*5);
    assert(counts[0x41] == MOON_BINARY*8);
    assert(messages == MOON_BINARY*170 + MOON_TEXT*25);
    assert(bytes <= 4600 && (MOON_TEXT || bytes == MOON_BINARY*3204));
    printf("PASS binary=%d text=%d frames/s=%u B/s=%u peak=%u bytes\n",
           MOON_BINARY, MOON_TEXT, messages, bytes, max_bytes);
    simulate(1);
    assert(messages == MOON_BINARY*166 + MOON_TEXT*25);
    link = OFFLINE;
    simulate(0);
    assert(!counts[0x40] && !counts[0x41]);
    assert(messages == MOON_BINARY*137 + MOON_TEXT*25);
    assert(MOON_TEXT || bytes == MOON_BINARY*2442);
    link = INTERRUPTION;
    simulate(0);
    assert(counts[0x40] == MOON_BINARY*12 && counts[0x41] == MOON_BINARY*4);
    link = ONLINE;
    imu = NO_IMU;
    simulate(0);
    assert(!counts[1] && !counts[3] && !counts['p']);
    assert(counts[2] == MOON_BINARY*25 && counts[0x40] == MOON_BINARY*25);
    assert(counts[0x30] == MOON_BINARY*10 && counts[0xf4] == MOON_BINARY*2);
    assert(counts[0x41] == MOON_BINARY*8);
    assert(counts['B'] == MOON_TEXT*10 && counts['G'] == MOON_TEXT*5);
    imu = LOST_SAMPLES;
    simulate(0);
    assert(counts[3] == MOON_BINARY*40 && counts[1] == MOON_BINARY*40);
    assert(counts['p'] == MOON_TEXT*8);
    assert(messages == MOON_BINARY*150 + MOON_TEXT*23);
    unavailable = 1;
    ANO_DT_Send_Euler_Angles(0,0,0);
    assert(fc_telemetry_errors() == 1 && !used);
    unavailable = 0;
    fail_at = 4;
    ANO_DT_Send_Euler_Angles(0,0,0);
    assert(fc_telemetry_errors() == 2 && used == 3);
    ano_send_text("x", 2, 2);
    assert(fc_telemetry_errors() == 3 && used == 3);
    return 0;
}
