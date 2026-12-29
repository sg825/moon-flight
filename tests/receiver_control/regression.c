/* Host-only regression. Link the real rx/elrs.c and fc/flight_control.c.
 * Stubs below only supply RT-Thread, byte input and time. No hardware is used. */
#include "elrs.h"
#include "flight_control.h"
#include "flight_schedule.h"
#include <setjmp.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "%s:%d failed: %s\n", __FILE__, __LINE__, #x); exit(1); \
} } while (0)
#define NEAR(a, b) CHECK(fabsf((a) - (b)) < 1e-5f)

enum { LOW = 172, MID = 992, HIGH = 1811 };
static uint32_t now;
static unsigned lock_depth;
static bool fail_read;
static uint8_t fifo[512], frame[26];
static size_t queued;
static elrsDev_t rx;
static flight_control_t fc;
static void (*rx_worker)(void *);
static jmp_buf rx_exit;
static bool check_schedule;
static unsigned rx_polls;

void rt_enter_critical(void) { CHECK(lock_depth == 0); ++lock_depth; }
void rt_exit_critical(void) { CHECK(lock_depth == 1); --lock_depth; }
uint32_t rt_tick_get_millisecond(void) { return now; }
rt_tick_t rt_tick_get(void) { return now; }
rt_tick_t rt_tick_from_millisecond(int32_t ms) { return (rt_tick_t)ms; }
int rt_thread_delay(rt_tick_t ticks) { now += ticks; return RT_EOK; }
int rt_thread_delay_until(rt_tick_t *previous, rt_tick_t increment)
{
    CHECK(check_schedule && increment == 2 && now - *previous < increment);
    *previous += increment;
    now = *previous;
    return RT_EOK;
}
rt_thread_t rt_thread_create(const char *name, void (*entry)(void *), void *arg,
                             int stack, int prio, int tick)
{
    (void)name; (void)stack;
    CHECK(prio == FC_PRIORITY_RX && tick == FC_SLICE_TICKS);
    rx_worker = entry;
    return arg;
}
int rt_thread_startup(rt_thread_t thread) { CHECK(thread != NULL); return RT_EOK; }
void rt_thread_delete(rt_thread_t thread) { (void)thread; }
rt_device_t rt_device_find(const char *name) { (void)name; return fifo; }
int rt_device_control(rt_device_t dev, int op, struct serial_configure *cfg)
{
    CHECK(dev == fifo && op == RT_DEVICE_CTRL_CONFIG);
    CHECK(cfg->bufsz >= (int)sizeof(fifo));
    return RT_EOK;
}
int rt_device_open(rt_device_t dev, int flags)
{
    CHECK(dev == fifo && (flags & RT_DEVICE_FLAG_DMA_RX));
    return RT_EOK;
}
void rt_device_close(rt_device_t dev) { (void)dev; }

rt_ssize_t rt_device_read(rt_device_t dev, int offset, void *dst, size_t len)
{
    CHECK(dev == fifo && offset == 0 && !lock_depth);
    if (check_schedule)
    {
        static const uint32_t expected[] = {100,102,104,112,114};
        CHECK(rx_polls < sizeof(expected) / sizeof(expected[0]) && now == expected[rx_polls]);
        if (++rx_polls == 5)
            longjmp(rx_exit,1);
        now += rx_polls == 3 ? 7U : 1U;
    }
    if (fail_read)
        return -1;
    size_t n = queued < len ? queued : len;
    memcpy(dst, fifo, n);
    queued -= n;
    memmove(fifo, fifo + n, queued);
    return (rt_ssize_t)n;
}

static void append(const uint8_t *data, size_t n)
{
    CHECK(queued + n <= sizeof(fifo));
    memcpy(fifo + queued, data, n);
    queued += n;
}

static bool poll_rx(void)
{
    return g_elrs_receiver.read_channels(&g_elrs_receiver);
}

/* Independent bit-by-bit generator, CRC covers type and payload. */
static uint8_t frame_crc(void)
{
    unsigned crc = 0;
    for (int i = 2; i < 25; ++i)
        for (int b = 7; b >= 0; --b)
        {
            unsigned msb = ((crc >> 7) ^ (frame[i] >> b)) & 1;
            crc = ((crc << 1) & 255) ^ (msb ? 0xd5 : 0);
        }
    return (uint8_t)crc;
}

static void pack_axes(int roll, int pitch, int yaw, int throttle, int arm, int mode)
{
    memset(frame, 0, sizeof(frame));
    frame[0] = 0xc8;
    frame[1] = 24;
    frame[2] = 0x16;
    for (int i = 0; i < 16; ++i)
    {
        int value = i == 0 ? roll : i == 1 ? pitch : i == 2 ? throttle :
                    i == 3 ? yaw : i == 4 ? arm : i == 6 ? mode : MID;
        for (int bit = 0; bit < 11; ++bit)
        {
            int pos = i * 11 + bit;
            if ((value >> bit) & 1)
                frame[3 + pos / 8] |= (uint8_t)(1 << (pos % 8));
        }
    }
    frame[25] = frame_crc();
}

static void pack(int roll, int throttle, int arm, int mode)
{
    pack_axes(roll, MID, MID, throttle, arm, mode);
}

static void safe_snapshot(void)
{
    CHECK(!rx_get_snapshot(&rx) && !rx.is_connected);
    CHECK(rx.ch3_throttle == -1000 && rx.ch5_arm == -1000 && !rx.ch1_roll);
}

static void valid_snapshot(int roll)
{
    CHECK(rx_get_snapshot(&rx) && rx.last_update_time == now && rx.is_connected);
    CHECK(rx.raw_channels[0] == roll && rx.raw_channels[15] == MID);
}

static void parse_checks(void)
{
    int payload = 0, checksum = 0;
    for (int roll = LOW; roll <= HIGH; ++roll)
    {
        ++now;
        pack(roll, LOW, LOW, LOW);
        payload += memchr(frame + 3, 0xc8, 22) != NULL;
        checksum += frame[25] == 0xc8;
        append(frame, 26);
        CHECK(poll_rx());
        valid_snapshot(roll);
        CHECK(rx.ch5_arm == -1000 && rx.ch3_throttle == -1000);
    }
    CHECK(payload == 7 && checksum == 7);
    puts("PASS 1640/1640 RC frames, including 7 payload C8 and 7 CRC C8");

    for (int cut = 1; cut < 26; ++cut)
    {
        ++now;
        pack(968, LOW, LOW, LOW);
        append(frame, cut);
        CHECK(!poll_rx());
        ++now;
        append(frame + cut, 26 - cut);
        CHECK(poll_rx());
        valid_snapshot(968);
        ++now;
        pack(978, LOW, LOW, LOW);
        append(frame, cut);
        pack(1092, LOW, LOW, LOW);
        append(frame, 26);
        CHECK(poll_rx());
        valid_snapshot(1092);
    }
    puts("PASS all 25 split points and 25 truncated-prefix recoveries");

    ++now;
    pack(MID, LOW, LOW, LOW);
    append(frame, 11);
    CHECK(!poll_rx());
    /* Expire the partial frame even while RX continues polling on schedule. */
    for (int i = 0; i < 10; ++i)
    {
        now += 2;
        CHECK(!poll_rx());
    }
    append(frame + 11, 15);
    CHECK(!poll_rx());
    uint32_t before = g_elrs_receiver.last_update_time;
    for (int i = 0; i < 256; ++i)
    {
        if (i == 24)
            continue;
        ++now;
        pack(968, LOW, LOW, LOW);
        frame[1] = (uint8_t)i;
        append(frame, 26);
        CHECK(!poll_rx());
    }
    pack(968, LOW, LOW, LOW);
    frame[2] = 0x14;
    frame[25] = frame_crc();
    append(frame, 26);
    CHECK(!poll_rx());
    pack(968, LOW, LOW, LOW);
    frame[25] ^= 1;
    append(frame, 26);
    CHECK(!poll_rx() && g_elrs_receiver.last_update_time == before);
    puts("PASS partial-frame timeout, 255 invalid lengths, wrong type and bad CRC");

    ++now;
    for (int i = 0; i < 18; ++i)
    {
        pack(MID + i, LOW, LOW, LOW);
        append(frame, 26);
    }
    CHECK(poll_rx() && queued == 0);
    valid_snapshot(1009);
    fail_read = true;
    CHECK(!poll_rx());
    safe_snapshot();
    fail_read = false;
    now += 500;
    append(frame, 26);
    CHECK(!poll_rx() && queued == 0);
    safe_snapshot();
    now = 0xfffffff0;
    CHECK(!poll_rx());
    append(frame, 26);
    CHECK(poll_rx());
    valid_snapshot(1009);
    for (int i = 0; i < 249; ++i) { now += 2; CHECK(!poll_rx()); }
    ++now;
    CHECK(rx_get_snapshot(&rx));
    ++now;
    safe_snapshot();
    puts("PASS 468-byte burst, UART error, stale FIFO and tick wrap");
}

/* Same input mapping and call order as control_step(), without board/sensor I/O. */
static void update(void)
{
    bool valid = rx_get_control_snapshot(&rx, fc.armed);
    if (valid)
        flight_control_set_rc(&fc, rx.ch1_roll * 0.001f, rx.ch2_pitch * 0.001f,
                              rx.ch4_yaw * 0.001f, (rx.ch3_throttle + 1000) / 2000.0f);
    flight_control_switches(&fc, valid, valid ? rx.ch5_arm : 0, valid ? rx.ch7_mode : 0);
    flight_control_update(&fc);
}

static void input(int roll, int throttle, int arm, int mode)
{
    now += 2;
    pack(roll, throttle, arm, mode);
    append(frame, 26);
    CHECK(poll_rx());
    update();
}

static void stopped(void)
{
    CHECK(!fc.armed);
    for (int i = 0; i < 4; ++i)
    {
        NEAR(fc.motor[i], 0.0f);
        CHECK(flight_motor_command(fc.motor[i], fc.armed) == 0);
    }
}

static void arm_low_throttle(void)
{
    input(MID, LOW, LOW, LOW);
    stopped();
    CHECK(fc.arm_permitted);
    input(MID, LOW, HIGH, LOW);
    CHECK(fc.armed && fc.mode == FLIGHT_MODE_ACRO);
}

static void link_checks(void)
{
    flight_control_init(&fc);
    input(MID, LOW, HIGH, LOW);
    stopped();
    arm_low_throttle();
    input(MID, MID, HIGH, LOW);
    for (int i = 0; i < 4; ++i)
    {
        NEAR(fc.motor[i], 0.5f);
        CHECK(flight_motor_command(fc.motor[i], fc.armed) == 1047);
    }
    input(968, LOW, LOW, LOW);
    CHECK(frame[3] == 0xc8 && frame[25] == 0x44);
    stopped();
    puts("PASS startup high switch refused, low-high arm, mid throttle, C8 disarm");

    input(MID, MID, HIGH, LOW);
    stopped();
    input(MID, LOW, HIGH, LOW);
    stopped();
    arm_low_throttle();
    input(MID, MID, HIGH, LOW);
    for (int ms = 1; ms <= 500; ++ms)
    {
        ++now;
        if (!(ms % 2))
            CHECK(!poll_rx());
        for (int tick = 0; tick < 4; ++tick)
        {
            update();
            if (ms < 500)
                CHECK(fc.armed);
            else
                stopped();
        }
    }
    safe_snapshot();
    CHECK(!fc.arm_permitted);
    input(MID, LOW, HIGH, LOW);
    stopped();
    arm_low_throttle();
    flight_control_inhibit(&fc);
    stopped();
    update();
    stopped();
    puts("PASS high throttle refusal, 500ms silence, reconnect and re-arm interlock");
}

static void mixer_checks(void)
{
    arm_low_throttle();
    input(1401, MID, HIGH, LOW);
    NEAR(fc.desired_rate_roll, 180.0f);
    NEAR(fc.motor[0], 0.806f);
    NEAR(fc.motor[1], 0.194f);
    NEAR(fc.motor[2], fc.motor[0]);
    NEAR(fc.motor[3], fc.motor[1]);

    flight_control_set_rc(&fc, 0, 0.5f, 0, 0.5f);
    flight_control_update(&fc);
    CHECK(fc.motor[0] < 0.5f && fc.motor[1] < 0.5f && fc.motor[2] > 0.5f && fc.motor[3] > 0.5f);
    flight_control_set_rc(&fc, 0, 0, 1, 0.5f);
    flight_control_update(&fc);
    NEAR(fc.motor[0], 0.0f);
    NEAR(fc.motor[1], 1.0f);
    NEAR(fc.motor[2], 1.0f);
    NEAR(fc.motor[3], 0.0f);

    flight_control_set_attitude(&fc, 2, -2, 0);
    input(MID, MID, HIGH, MID);
    CHECK(fc.mode == FLIGHT_MODE_ANGLE && fc.desired_rate_roll < 0 && fc.desired_rate_pitch > 0);
    flight_control_set_attitude(&fc, 0, 0, 0);
    CHECK(!flight_motor_command(NAN, true) && !flight_motor_command(0.5f, false));
    CHECK(!flight_motor_command(-0.01f, true) && !flight_motor_command(1.01f, true));
    CHECK(flight_motor_command(1, true) == 2047);
    puts("PASS ACRO, ANGLE self-level, X mixer signs, saturation and motor conversion");
}

static void delayed_poll_checks(void)
{
    arm_low_throttle();
    input(MID, MID, HIGH, LOW);
    now += 11;
    CHECK(!poll_rx());
    update();
    CHECK(fc.armed);
    pack(MID, LOW, LOW, LOW);
    append(frame, 26);
    now += 12;
    CHECK(!poll_rx() && !queued);
    update();
    stopped();
    CHECK(!fc.arm_permitted);
    safe_snapshot();
    input(MID, LOW, HIGH, LOW);
    stopped();
    arm_low_throttle();
    input(MID, MID, HIGH, LOW);
    uint32_t last_good = now;
    ++now;
    pack(MID, HIGH, HIGH, LOW);
    append(frame, 26);
    /* The thread resumes just before the link timeout. The data in the DMA
     * buffer was received at t+1, not at t+499. It cannot extend the lease. */
    now = last_good + 499;
    CHECK(!poll_rx() && !queued);
    update();
    stopped();
    CHECK(rx.last_update_time == last_good);
    NEAR(fc.rc_throttle, 0.0f);
    ++now;
    update();
    stopped();
    safe_snapshot();
    CHECK(!fc.arm_permitted);
    input(MID, LOW, HIGH, LOW);
    stopped();

    /* A missed poll also invalidates the partial frame predating the gap. */
    pack(MID, LOW, LOW, LOW);
    append(frame, 9);
    now += 2;
    CHECK(!poll_rx());
    now += 12;
    CHECK(!poll_rx());
    append(frame + 9, 17);
    now += 2;
    CHECK(!poll_rx());
    update();
    CHECK(!fc.arm_permitted);
    arm_low_throttle();
    puts("PASS 11/12ms FIFO cutoff, immediate lockout, stale partial discard, re-arm confirmed");
}

static void event_checks(void)
{
    uint8_t pair[52], pad[103] = {0};
    /* No control read between the two frames. Split at every byte across polls,
     * then force an internal 128-byte read boundary just before the first CRC. */
    for (int kind = 0; kind < 7; ++kind)
    for (int cut = 0; cut <= 53; ++cut)
    {
        if (kind < 2)
            arm_low_throttle();
        else
            input(MID, LOW, LOW, LOW);
        pack_axes(kind == 4 ? HIGH : MID, kind == 5 ? LOW : MID, kind == 6 ? HIGH : MID,
                  kind == 2 ? MID : LOW, kind == 0 ? LOW : kind == 1 ? MID : HIGH,
                  kind == 3 ? HIGH : LOW);
        memcpy(pair, frame, 26);
        pack(MID, kind < 2 ? HIGH : LOW, HIGH, LOW);
        memcpy(pair + 26, frame, 26);
        if (cut <= 52)
        {
            ++now;
            append(pair, cut);
            poll_rx();
            CHECK(rx_get_snapshot(&rx)); /* telemetry must never acknowledge events */
            append(pair + cut, 52 - cut);
        }
        else
        {
            append(pad, sizeof(pad));
            append(pair, sizeof(pair));
        }
        ++now;
        poll_rx();
        CHECK(!queued && rx_get_snapshot(&rx) && rx.ch5_arm == 1000);
        update();
        stopped();
        CHECK(!fc.arm_permitted);
        input(MID, LOW, HIGH, LOW);
        stopped();
    }
    arm_low_throttle();
    /* The link failed and recovered before the next control read. */
    now += 12;
    CHECK(!poll_rx());
    input(MID, LOW, HIGH, LOW);
    stopped();
    /* A reconnect exactly at expiration must consume an earlier low switch. */
    input(MID, LOW, LOW, LOW);
    for (int i = 0; i < 249; ++i) { now += 2; CHECK(!poll_rx()); }
    input(MID, LOW, HIGH, LOW);
    stopped();
    CHECK(!fc.arm_permitted);
    arm_low_throttle();
    puts("PASS 378 split/burst cases, latched stop, unsafe arm, telemetry isolation, 500ms reconnect");
}

static void threshold_checks(void)
{
    input(MID, LOW, LOW, LOW);
    input(1032, 212, HIGH, 1401);
    CHECK(fc.armed && rx.ch1_roll == 50 && rx.ch3_throttle == -951 && rx.ch7_mode == 500);
    input(MID, LOW, LOW, LOW);
    input(1033, 212, HIGH, 1401);
    stopped();
    CHECK(!fc.arm_permitted);
    input(MID, LOW, LOW, LOW);
    input(950, 213, HIGH, 1401);
    stopped();
    input(MID, LOW, LOW, LOW);
    input(950, 212, HIGH, 1402);
    stopped();
    input(MID, LOW, LOW, LOW);
    input(950, 212, HIGH, 1401);
    CHECK(fc.armed && rx.ch1_roll == -50);
    now += 12;
    update(); /* control can reject a stalled receiver even before it drains */
    stopped();
    CHECK(!poll_rx());
    pack(MID, LOW, LOW, LOW);
    append(frame, sizeof(frame));
    fail_read = true;
    CHECK(!poll_rx() && queued == sizeof(frame));
    fail_read = false;
    CHECK(!poll_rx() && !queued);
    update();
    stopped();
    CHECK(!fc.arm_permitted);
    input(MID, LOW, HIGH, LOW);
    stopped();
    arm_low_throttle();
    puts("PASS exact scaled stick/mode limits, adjacent throttle levels, stalled reader and error drain");
}

static void hold_checks(void)
{
    flight_control_set_position(&fc, 10, 20, 3);
    fc.ekf_ready = 1;
    fc.heading_valid = false;
    input(MID, MID, HIGH, HIGH);
    CHECK(fc.mode == FLIGHT_MODE_ANGLE && fc.hold_inhibited);
    fc.heading_valid = true;
    fc.heading_deg = 0;
    update();
    CHECK(fc.mode == FLIGHT_MODE_ANGLE);
    input(MID, MID, HIGH, MID);
    fc.ekf_ready = 0;
    input(MID, MID, HIGH, HIGH);
    CHECK(fc.mode == FLIGHT_MODE_ANGLE && fc.hold_inhibited);
    fc.ekf_ready = 1;
    input(MID, MID, HIGH, MID);
    input(MID, MID, HIGH, HIGH);
    CHECK(fc.mode == FLIGHT_MODE_HOLD && !fc.hold_inhibited);
    NEAR(fc.desired_pos_n, 10.0f);
    NEAR(fc.desired_pos_e, 20.0f);
    NEAR(fc.desired_alt, 3.0f);

    flight_control_set_position(&fc, 9, 19, 2.9f);
    for (int i = 0; i < 16; ++i)
        update();
    NEAR(fc.desired_pos_n, 10.0f);
    NEAR(fc.desired_pos_e, 20.0f);
    NEAR(fc.desired_alt, 3.0f);
    NEAR(fc.roll_trim, 1.0f);
    NEAR(fc.pitch_trim, 1.0f);
    CHECK(fc.motor[0] < fc.motor[2] && fc.motor[1] < fc.motor[3]);
    NEAR(fc.altitude_compensation, 0.1f);
    CHECK(fc.motor[0] > 0.5f);
    flight_control_set_position(&fc, 9, 19, 3.1f);
    fc.heading_deg = 90;
    for (int i = 0; i < 16; ++i)
        update();
    NEAR(fc.roll_trim, -1.0f);
    NEAR(fc.pitch_trim, 1.0f);
    CHECK(fc.motor[0] < fc.motor[2] && fc.motor[1] < fc.motor[3]);
    NEAR(fc.altitude_compensation, -0.1f);
    CHECK(fc.motor[0] < 0.5f);
    puts("PASS HOLD gating, target latch, heading rotation and altitude correction signs");

    fc.heading_deg = NAN;
    update();
    CHECK(fc.armed && fc.mode == FLIGHT_MODE_ANGLE && fc.hold_inhibited);
    NEAR(fc.altitude_compensation, 0.0f);
    NEAR(fc.roll_trim, 0.0f);
    fc.heading_deg = 0;
    update();
    CHECK(fc.mode == FLIGHT_MODE_ANGLE);
    input(MID, MID, HIGH, MID);
    input(MID, MID, HIGH, HIGH);
    CHECK(fc.mode == FLIGHT_MODE_HOLD);
    NEAR(fc.desired_alt, 3.1f);
    fc.ekf_ready = 0;
    flight_control_update(&fc);
    CHECK(fc.mode == FLIGHT_MODE_ANGLE && fc.hold_inhibited);
    fc.ekf_ready = 1;
    input(MID, MID, HIGH, MID);
    input(MID, MID, HIGH, HIGH);
    CHECK(fc.mode == FLIGHT_MODE_HOLD);
    fc.pos_alt = NAN;
    update();
    CHECK(fc.armed && fc.mode == FLIGHT_MODE_ANGLE && fc.hold_inhibited);
    flight_control_set_gyro(&fc, 0, NAN, 0);
    update();
    stopped();
    flight_control_set_gyro(&fc, 0, 0, 0);
    input(MID, LOW, HIGH, LOW);
    stopped();
    arm_low_throttle();
    flight_control_set_attitude(&fc, NAN, 0, 0);
    update();
    stopped();
    puts("PASS navigation fault fallback, mode re-selection and invalid IMU lockout");
}

int main(void)
{
    CHECK(rx_init() && !rx_get_snapshot(NULL) && !rx_get_snapshot(&g_elrs_receiver));
    safe_snapshot();
    link_checks();
    delayed_poll_checks();
    event_checks();
    threshold_checks();
    mixer_checks();
    hold_checks();
    parse_checks();
    CHECK(!lock_depth && !queued);
    now = 100;
    fail_read = false;
    check_schedule = true;
    if (setjmp(rx_exit) == 0)
        rx_worker(&g_elrs_receiver);
    CHECK(rx_polls == 5 && fc_schedule_rx_missed() == 3);
    puts("PASS receiver thread 2 ms phase, overrun skip and missed counter");
    return 0;
}
