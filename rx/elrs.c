#include "elrs.h"
#include "flight_control.h"
#include "flight_schedule.h"
#include <string.h>

/* 420 kbaud, 8N1 最多约 42 字节/ms。一次轮询最多处理一个 DMA 缓冲区。 */
#define ELRS_RX_BUFFER_SIZE 512U
#define ELRS_POLL_MS 2U
/* 8N1 每字节 10 位，按满线速计算 FIFO 可容纳约 12 ms 的数据。 */
#define ELRS_MAX_POLL_GAP_MS (ELRS_RX_BUFFER_SIZE * 10000U / ELRS_UART_BAUDRATE)
#define CRSF_FRAME_TIMEOUT_MS 20U

elrsDev_t g_elrs_receiver;
uint8_t rc_valid_threshold = 2;
static fc_schedule_t rx_schedule;

uint32_t fc_schedule_rx_missed(void)
{
    return rx_schedule.missed;
}

/* 计算 CRSF 帧校验和（从 frame[2] 开始，共 len 字节） */
static uint8_t crsf_calc_checksum(const uint8_t *buf, uint16_t len)
{
    uint8_t crc = 0; // 初始值为0
    for (uint8_t i = 0; i < len; i++)
    {
        crc ^= buf[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x80)
            {
                crc = (crc << 1) ^ 0xD5;
            }
            else
            {
                crc = crc << 1;
            }
        }
    }
    return crc;
}
/* 只有接收线程写通道。解包、缩放、CRC 和串口操作都在调度锁之外。 */
static void publish_channels(elrsDev_t *dev, const elrsDev_t *sample)
{
    const int16_t *ch = sample->scaled_channels;
    const bool stop = !sample->is_connected || ch[4] <= 500 ||
        (uint32_t)(sample->last_update_time - dev->last_update_time) >= ELRS_TIMEOUT_MS;
    const bool unsafe = ch[4] > 500 && (ch[2] > FC_ARM_THROTTLE_MAX || ch[6] > 500 ||
        abs(ch[0]) > FC_ARM_CENTER_MAX || abs(ch[1]) > FC_ARM_CENTER_MAX ||
        abs(ch[3]) > FC_ARM_CENTER_MAX);
    rt_enter_critical();
    /* 不能让下一帧覆盖停机或不合规解锁事件，即使两帧分属不同次轮询。 */
    dev->pending_stop |= stop;
    dev->pending_unsafe_arm |= unsafe;
    memcpy(dev->raw_channels, sample->raw_channels, sizeof(dev->raw_channels));
    memcpy(dev->scaled_channels, sample->scaled_channels, sizeof(dev->scaled_channels));
    dev->ch1_roll     = sample->scaled_channels[0];
    dev->ch2_pitch    = sample->scaled_channels[1];
    dev->ch3_throttle = sample->scaled_channels[2];
    dev->ch4_yaw      = sample->scaled_channels[3];
    dev->ch5_arm      = sample->scaled_channels[4];
    dev->ch6_aux2     = sample->scaled_channels[5];
    dev->ch7_mode     = sample->scaled_channels[6];
    dev->ch8_aux4     = sample->scaled_channels[7];
    dev->last_update_time = sample->last_update_time;
    dev->is_connected = sample->is_connected;
    rt_exit_critical();
}

static void invalidate_receiver(elrsDev_t *dev)
{
    elrsDev_t safe = {0};
    for (int i = 0; i < ELRS_CHANNEL_COUNT; ++i)
        safe.raw_channels[i] = CRSF_CHANNEL_MID;
    safe.raw_channels[2] = safe.raw_channels[4] = CRSF_CHANNEL_MIN;
    safe.scaled_channels[2] = safe.scaled_channels[4] = ELRS_CHANNEL_SCALE_MIN;
    safe.last_update_time = dev->last_update_time;
    publish_channels(dev, &safe);
}

static bool get_snapshot(elrsDev_t *out, bool control, bool armed)
{
    if (!out || out == &g_elrs_receiver)
        return false;

    rt_enter_critical();
    *out = g_elrs_receiver;
    if (control)
    {
        g_elrs_receiver.pending_stop = false;
        g_elrs_receiver.pending_unsafe_arm = false;
    }
    rt_exit_critical();

    /* 最新帧仍在锁定位时直接交给控制器处理。若已被高位覆盖，强制锁定且
     * 不授予解锁许可。正常飞行时的油门、模式与摇杆动作不属于解锁请求。 */
    const bool inhibit = control && out->ch5_arm > 500 &&
        (out->pending_stop || (!armed && out->pending_unsafe_arm));
    const uint32_t now = rt_tick_get_millisecond();
    if (!out->is_connected || inhibit ||
        now - out->last_poll_ms >= ELRS_MAX_POLL_GAP_MS ||
        now - out->last_update_time >= ELRS_TIMEOUT_MS)
    {
        invalidate_receiver(out);
        return false;
    }
    return true;
}

bool rx_get_snapshot(elrsDev_t *out)
{
    return get_snapshot(out, false, false);
}

bool rx_get_control_snapshot(elrsDev_t *out, bool armed)
{
    return get_snapshot(out, true, armed);
}

static void decode_channels(elrsDev_t *dev, uint32_t now)
{
    elrsDev_t sample = {0};
    uint32_t bits = 0;
    unsigned available = 0;
    const uint8_t *payload = dev->crsf_frame + 3;
    for (int i = 0; i < ELRS_CHANNEL_COUNT; ++i)
    {
        while (available < 11)
        {
            bits |= (uint32_t)*payload++ << available;
            available += 8;
        }
        int raw = bits & 0x7FFU;
        bits >>= 11;
        available -= 11;
        sample.raw_channels[i] = (uint16_t)raw;
        if (raw < CRSF_CHANNEL_MIN)
            raw = CRSF_CHANNEL_MIN;
        if (raw > CRSF_CHANNEL_MAX)
            raw = CRSF_CHANNEL_MAX;
        int delta = raw - CRSF_CHANNEL_MID;
        int range = delta < 0 ? CRSF_CHANNEL_MID - CRSF_CHANNEL_MIN
                              : CRSF_CHANNEL_MAX - CRSF_CHANNEL_MID;
        int scaled = delta * ELRS_CHANNEL_SCALE_MAX / range;
        sample.scaled_channels[i] =
            (int16_t)(scaled > -rc_valid_threshold && scaled < rc_valid_threshold ? 0 : scaled);
    }
    sample.last_update_time = now;
    sample.is_connected = true;
    publish_channels(dev, &sample);
}

/* 只有头部或校验错误才查找下一个候选头，载荷和 CRC 中的 C8 也是合法数据。
 * 保留最长的候选前缀，允许丢字节的残帧后紧接完整帧。 */
static bool crsf_process_byte(elrsDev_t *dev, uint8_t ch, uint32_t now)
{
    uint8_t *frame = dev->crsf_frame;
    if (dev->crsf_pos == 0 && ch != CRSF_SYNC_BYTE)
        return false;
    dev->crsf_last_byte_ms = now;
    frame[dev->crsf_pos++] = ch;
    while (dev->crsf_pos)
    {
        if (frame[0] == CRSF_SYNC_BYTE &&
            (dev->crsf_pos < 2 || frame[1] == CRSF_CHANNEL_FRAME_LENGTH - 2) &&
            (dev->crsf_pos < 3 || frame[2] == CRSF_FRAME_TYPE_CHANNELS))
        {
            if (dev->crsf_pos < CRSF_CHANNEL_FRAME_LENGTH)
                return false;
            if (crsf_calc_checksum(frame + 2, CRSF_CHANNEL_FRAME_LENGTH - 3) ==
                frame[CRSF_CHANNEL_FRAME_LENGTH - 1])
            {
                dev->crsf_pos = 0;
                decode_channels(dev, now);
                return true;
            }
        }
        uint8_t skip = 1;
        while (skip < dev->crsf_pos && frame[skip] != CRSF_SYNC_BYTE)
            ++skip;
        dev->crsf_pos -= skip;
        if (dev->crsf_pos)
            memmove(frame, frame + skip, dev->crsf_pos);
    }
    return false;
}

static bool elrs_read_channels(elrsDev_t *dev)
{
    if (!dev || !dev->uart_dev)
        return false;

    uint32_t now = rt_tick_get_millisecond();
    /* 积压中可能含有唯一的锁定帧。先停机再清队列，不能续用上次油门。 */
    const bool discard = dev->flush_required || now - dev->last_poll_ms >= ELRS_MAX_POLL_GAP_MS;
    const uint32_t budget_start = discard ? now : dev->last_poll_ms;
    if (discard)
        invalidate_receiver(dev);
    if (discard || (uint32_t)(now - dev->crsf_last_byte_ms) >= CRSF_FRAME_TIMEOUT_MS)
        dev->crsf_pos = 0;

    bool received = false;
    uint8_t buffer[128];
    for (unsigned i = 0; i < ELRS_RX_BUFFER_SIZE / sizeof(buffer); ++i)
    {
        rt_ssize_t n = rt_device_read(dev->uart_dev, 0, buffer, sizeof(buffer));
        if (n < 0 || n > (rt_ssize_t)sizeof(buffer) ||
            rt_tick_get_millisecond() - budget_start >= ELRS_MAX_POLL_GAP_MS)
        {
            dev->crsf_pos = 0;
            dev->flush_required = true;
            invalidate_receiver(dev);
            return false;
        }
        if (!discard)
        {
            for (rt_ssize_t j = 0; j < n; ++j)
                if (crsf_process_byte(dev, buffer[j], now))
                    received = true;
        }
        if (n < (rt_ssize_t)sizeof(buffer))
            break;
    }
    dev->last_poll_ms = now;
    dev->flush_required = false;
    if (dev->is_connected && (uint32_t)(now - dev->last_update_time) >= ELRS_TIMEOUT_MS)
        invalidate_receiver(dev);
    return received;
}

static void elrs_update_thread_entry(void *parameter)
{
    elrsDev_t *dev = (elrsDev_t *)parameter;
    fc_schedule_init(&rx_schedule, ELRS_POLL_MS);
    while (1)
    {
        elrs_read_channels(dev);
        fc_schedule_wait(&rx_schedule);
    }
}

static bool elrs_receiver_init(elrsDev_t *dev)
{
    dev->crsf_pos = 0;
    dev->flush_required = dev->pending_stop = dev->pending_unsafe_arm = false;
    dev->last_update_time = 0;
    invalidate_receiver(dev);

    // 绑定并配置 RT-Thread 串口设备
    dev->uart_dev = rt_device_find(ELRS_UART_DEVICE_NAME);
    if (dev->uart_dev == RT_NULL)
    {
        rt_kprintf("ELRS: uart device %s not found!\n", ELRS_UART_DEVICE_NAME);
        return false;
    }

    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
    config.baud_rate               = ELRS_UART_BAUDRATE;
    config.data_bits               = DATA_BITS_8;
    config.stop_bits               = STOP_BITS_1;
    config.bufsz                   = ELRS_RX_BUFFER_SIZE;
    config.parity                  = PARITY_NONE;

    if (rt_device_control(dev->uart_dev, RT_DEVICE_CTRL_CONFIG, &config) != RT_EOK)
    {
        rt_kprintf("ELRS: uart config failed!\n");
        return false;
    }

    if (rt_device_open(dev->uart_dev, RT_DEVICE_FLAG_DMA_RX | RT_DEVICE_FLAG_RDWR) != RT_EOK)
    {
        rt_kprintf("ELRS: uart open failed!\n");
        return false;
    }
    dev->last_poll_ms = rt_tick_get_millisecond();
    rt_thread_t thread = rt_thread_create("elrs", elrs_update_thread_entry, dev,
                                          2048, FC_PRIORITY_RX, FC_SLICE_TICKS);
    if (!thread || rt_thread_startup(thread) != RT_EOK)
    {
        if (thread)
            rt_thread_delete(thread);
        rt_device_close(dev->uart_dev);
        dev->uart_dev = RT_NULL;
        rt_kprintf("ELRS: thread startup failed!\n");
        return false;
    }
    return true;
}

bool elrs_init(elrsDev_t *dev)
{
    if (!dev)
        return false;
    dev->init = elrs_receiver_init;
    dev->read_channels = elrs_read_channels;
    return dev->init(dev);
}

bool rx_init(void)
{
    return elrs_init(&g_elrs_receiver);
}
