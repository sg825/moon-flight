#include "bz121.h"
#include <rtthread.h>
#include <string.h>

#define NAV_PVT_SIZE 92U
#define GPS_WEEK_MS 604800000U
#define UBX_BYTE_TIMEOUT_MS 100U

gpsDev_t g_bz121_gps;
static rt_device_t bz121_uart_dev;

typedef enum {
    SYNC1, SYNC2, MSG_CLASS, MSG_ID, LEN_L, LEN_H, PAYLOAD, CK_A, CK_B
} ubx_state_t;

/* 单路 UART2，只有位置线程驱动此解析器。 */
static struct {
    ubx_state_t state;
    uint8_t payload[NAV_PVT_SIZE];
    uint8_t count, a, b;
    uint32_t last_byte_ms;
} parser;

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)le16(p) | ((uint32_t)le16(p + 2) << 16);
}

static void parse_nav_pvt(gpsDev_t *gps, const uint8_t *p, uint32_t now)
{
    gps_data_t next = {0};
    next.itow_ms = le32(p);
    if (next.itow_ms >= GPS_WEEK_MS)
        return;

    if (gps->data.sequence)
    {
        /* 周内时间可回卷。重复帧不能续期，乱序帧不能覆盖有效定位。 */
        uint32_t delta = (next.itow_ms + GPS_WEEK_MS - gps->data.itow_ms) % GPS_WEEK_MS;
        if (delta == 0 || delta > GPS_WEEK_MS / 2U)
            return;
    }
    next.year = le16(p + 4);
    next.month = p[6];
    next.day = p[7];
    next.hour = p[8];
    next.minute = p[9];
    next.sec = p[10];
    next.ms = (uint16_t)(next.itow_ms % 1000U);
    next.fix_type = p[20];
    next.fix_status = p[21];
    next.num_sats = p[23];
    next.lon = (int32_t)le32(p + 24);
    next.lat = (int32_t)le32(p + 28);
    next.alt_ellipsoid = (int32_t)le32(p + 32);
    next.alt_msl = (int32_t)le32(p + 36);
    next.hAcc = le32(p + 40);
    next.vAcc = le32(p + 44);
    next.vel_n = (int32_t)le32(p + 48);
    next.vel_e = (int32_t)le32(p + 52);
    next.vel_d = (int32_t)le32(p + 56);
    next.sAcc = le32(p + 68);
    next.pDOP = le16(p + 76);
    next.hDOP = next.pDOP; /* 兼容旧版 ANO，NAV-PVT 没有单独的 HDOP/VDOP。 */
    next.invalid_llh = (p[78] & 1U) != 0;
    next.update_ms = now;
    next.sequence = gps->data.sequence + 1U;
    if (!next.sequence)
        next.sequence = 1;
    gps->data = next;
}

static void sync_byte(uint8_t byte)
{
    parser.state = byte == UBX_SYNC1 ? SYNC2 : SYNC1;
}

static void ubx_update_byte(gpsDev_t *gps, uint8_t byte)
{
    uint32_t now = rt_tick_get_millisecond();
    if (now - parser.last_byte_ms > UBX_BYTE_TIMEOUT_MS)
        parser.state = SYNC1;
    parser.last_byte_ms = now;
    switch (parser.state)
    {
    case SYNC1:
        sync_byte(byte);
        return;
    case SYNC2:
        if (byte != UBX_SYNC2)
            sync_byte(byte);
        else
        {
            parser.state = MSG_CLASS;
            parser.count = parser.a = parser.b = 0;
        }
        return;
    case MSG_CLASS:
        if (byte != UBX_CLASS_NAV) { sync_byte(byte); return; }
        parser.state = MSG_ID;
        break;
    case MSG_ID:
        if (byte != UBX_ID_NAV_PVT) { sync_byte(byte); return; }
        parser.state = LEN_L;
        break;
    case LEN_L:
        if (byte != NAV_PVT_SIZE) { sync_byte(byte); return; }
        parser.state = LEN_H;
        break;
    case LEN_H:
        if (byte != 0) { sync_byte(byte); return; }
        parser.state = PAYLOAD;
        break;
    case PAYLOAD:
        parser.payload[parser.count++] = byte;
        if (parser.count == NAV_PVT_SIZE)
            parser.state = CK_A;
        break;
    case CK_A:
        if (byte == parser.a)
            parser.state = CK_B;
        else
            sync_byte(byte);
        return;
    case CK_B:
        if (byte == parser.b)
        {
            parser.state = SYNC1;
            parse_nav_pvt(gps, parser.payload, now);
        }
        else
            sync_byte(byte);
        return;
    }
    parser.a += byte;
    parser.b += parser.a;
}

static bool gps_data_ready(gpsDev_t *gps)
{
    const gps_data_t *d = &gps->data;
    return d->sequence && (d->fix_type == GPS_FIX_3D || d->fix_type == GPS_FIX_GNSS) &&
           (d->fix_status & 1U) && !d->invalid_llh &&
           d->pDOP > 0 && d->pDOP <= GPS_PDOP_MAX &&
           d->lat >= -900000000 && d->lat <= 900000000 &&
           d->lon >= -1800000000 && d->lon <= 1800000000 &&
           (uint32_t)(rt_tick_get_millisecond() - d->update_ms) < GPS_MAX_AGE_MS;
}

static gps_data_t *gps_get_data(gpsDev_t *gps)
{
    return &gps->data;
}

static bool bz121_init(gpsDev_t *gps)
{
    memset(&parser, 0, sizeof(parser));
    memset(&gps->data, 0, sizeof(gps->data));
    gps->update = ubx_update_byte;
    gps->data_ready = gps_data_ready;
    gps->get_data = gps_get_data;

    bz121_uart_dev = RT_NULL;
    rt_device_t dev = rt_device_find(GPS_UART_DEVICE_NAME);
    if (!dev)
        return false;

    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
    config.baud_rate = GPS_UART_BAUDRATE;
    config.data_bits = DATA_BITS_8;
    config.stop_bits = STOP_BITS_1;
    config.parity = PARITY_NONE;
    config.bufsz = 512;
    if (rt_device_control(dev, RT_DEVICE_CTRL_CONFIG, &config) != RT_EOK ||
        rt_device_open(dev, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_FLAG_RDWR) != RT_EOK)
        return false;

    /* 接收机应输出 UART2 115200 8N1 的 UBX NAV-PVT。只以实收有效帧判定可用。 */
    bz121_uart_dev = dev;
    return true;
}

bool gps_init(gpsDev_t *gps)
{
    if (!gps)
        return false;
    gps->init = bz121_init;
    return gps->init(gps);
}

rt_device_t bz121_get_uart_dev(void)
{
    return bz121_uart_dev;
}
