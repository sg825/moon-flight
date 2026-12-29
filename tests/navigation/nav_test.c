/* Host-only replay. Compile the production functions, mock HAL and time only. */
#include <stdio.h>
#include "../../driver/gps/bz121.c"
#include "../../driver/baro/bmp280.c"
#include "../../navigation/position_ekf.c"
#include "../../navigation/position_init.c"

position_ekf_t g_position_ekf;
static bool spi_error;
static uint8_t chip_id = BMP280_CHIP_ID, sensor_status;

bool spi_write_reg(struct rt_spi_device *dev, uint8_t reg, uint8_t value)
{
    (void)dev; (void)reg; (void)value;
    return !spi_error;
}

bool spi_read_regs(struct rt_spi_device *dev, uint8_t reg, uint8_t *buf, uint8_t len)
{
    (void)dev;
    if (spi_error)
        return false;
    /* Bosch BMP280 reference sample: adc_T 519888, adc_P 415148. */
    static const int16_t coeff[] = {
        27504, 26435, -1000, -29059 /* uint16: 36477 */, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000
    };
    static const uint8_t sample[] = {0x65,0x5a,0xc0,0x7e,0xed,0x00};
    switch (reg)
    {
    case BMP280_CHIPID_REG: *buf = chip_id; break;
    case BMP280_STATUS_REG: *buf = sensor_status; break;
    case BMP280_CONFIG_REG: *buf = 0; break;
    case BMP280_DIG_T1_LSB_REG:
        assert(len == sizeof(coeff));
        memcpy(buf, coeff, len);
        break;
    case BMP280_PRESSURE_MSB_REG:
        assert(len == sizeof(sample));
        memcpy(buf, sample, len);
        break;
    default: assert(0);
    }
    return true;
}

static void feed(const uint8_t *frame, size_t len)
{
    for (size_t i = 0; i < len; ++i)
        g_bz121_gps.update(&g_bz121_gps,frame[i]);
}

static void make_packet(uint8_t *frame, uint32_t tow, uint8_t fix, uint8_t flags, uint16_t dop)
{
    static const uint8_t header[100] = {0xB5,0x62,1,7,92,0};
    memcpy(frame, header, sizeof(header));
    uint8_t *p = frame + 6;
    memcpy(p, &tow, 4);
    p[20] = fix;
    p[21] = flags;
    p[28] = 157;
    p[48] = 0xe8; p[49] = 3;
    p[60] = 13; p[68] = 44;
    memcpy(p + 76, &dop, 2);
    for (int i = 2; i < 98; ++i)
    {
        frame[98] += frame[i];
        frame[99] += frame[98];
    }
}

static void packet(uint32_t tow, uint8_t fix, uint8_t flags, uint16_t dop,
                   int corrupt_offset, size_t n)
{
    uint8_t frame[100];
    make_packet(frame,tow,fix,flags,dop);
    if (corrupt_offset >= 0)
        frame[corrupt_offset] ^= 1;
    feed(frame,n);
}

static void test_time_resync(void)
{
    gpsDev_t *gps = &g_bz121_gps;
    assert(gps_init(gps));
    packet(0,0,0,0,-1,100);
    packet(100,3,0,150,-1,100);
    packet(200,3,1,0,-1,100);
    assert(!gps->data_ready(gps));
    for (uint32_t i = 0; i < 100; ++i)
    {
        uint32_t tow = 432000000U + 100U*i;
        clock_ms += 100;
        packet(tow,3,1,150,-1,100);
        assert(gps->data_ready(gps) && gps->data.itow_ms == tow);
    }
    assert(gps_init(gps));
    clock_ms = UINT32_MAX - 250U;
    packet(100000,3,1,150,-1,100);
    uint32_t stamp = gps->data.update_ms;
    clock_ms += 499;
    packet(200,3,1,150,-1,100);
    assert(gps->data_ready(gps) && gps->data.update_ms == stamp);
    ++clock_ms;
    packet(100000,3,1,150,-1,100);
    packet(300,3,1,150,-1,100);
    packet(300,3,1,150,-1,100);
    assert(!gps->data_ready(gps) && gps->data.update_ms == stamp);
    clock_ms += 100;
    packet(400,3,1,150,-1,100);
    assert(gps->data_ready(gps) && gps->data.itow_ms == 400);
    puts("PASS untrusted startup time, 100 second-half-week fixes, timeout and confirmed iTOW resync");
}

static void test_uart_fifo(void)
{
    float n,e,a;
    gpsDev_t *gps = &g_bz121_gps;
    clock_ms = UINT32_MAX - 100U;
    position_sensor_init();
    rt_device_t uart = bz121_get_uart_dev();
    last_loop_ms = clock_ms;
    make_packet(uart_fifo,100,3,1,140);
    uart_queued = 100;
    clock_ms += 600;
    position_poll(uart);
    assert(!uart_queued && !gps->data.sequence);
    clock_ms += 10;
    position_poll(uart);
    assert(g_bmp280_baro.valid && !position_get_snapshot(&n,&e,&a));

    uint32_t earliest = clock_ms;
    make_packet(uart_fifo,200,3,1,140);
    uart_queued = 100;
    clock_ms += 5;
    position_poll(uart);
    assert(gps->data.update_ms == earliest && position_get_snapshot(&n,&e,&a));
    uint8_t frame[100];
    make_packet(frame,300,3,1,140);
    memcpy(uart_fifo,frame,50);
    uart_queued = 50;
    clock_ms += 5;
    position_poll(uart);
    clock_ms += 44;
    position_poll(uart);
    assert(!gps->data_ready(gps) && !position_get_snapshot(&n,&e,&a));
    memcpy(uart_fifo,frame + 50,50);
    uart_queued = 50;
    clock_ms += 5;
    position_poll(uart);
    assert(!gps->data_ready(gps) && gps->data.itow_ms == 200);

    make_packet(uart_fifo,400,3,1,140);
    uart_queued = 100;
    uart_error = 1;
    position_poll(uart);
    uart_error = 0;
    position_poll(uart);
    assert(!uart_queued && !gps->data_ready(gps));
    make_packet(uart_fifo,500,3,1,140);
    uart_queued = 100;
    uart_delay = 44;
    position_poll(uart);
    position_poll(uart);
    assert(!uart_queued && !gps->data_ready(gps));
    make_packet(uart_fifo,600,3,1,140);
    uart_queued = 100;
    clock_ms += 43;
    position_poll(uart);
    assert(gps->data_ready(gps) && gps->data.itow_ms == 600);
    for (int i=0; i<3; ++i) {clock_ms += 10; position_poll(uart);}
    assert(position_get_snapshot(&n,&e,&a));
    puts("PASS stale UART FIFO, conservative timestamp, 43/44ms cutoff, split/error discard and recovery");
}

static void test_ubx(void)
{
    gpsDev_t *gps = &g_bz121_gps;
    assert(gps_init(gps));
    packet(100,3,1,170,-1,98);
    assert(!gps->data.sequence);
    clock_ms += 101;
    packet(100,3,1,170,98,100);
    packet(100,3,1,170,99,100);
    packet(100,3,1,170,37,100);
    packet(100,3,1,170,4,100);
    assert(!gps->data.sequence);
    packet(100,3,1,170,-1,100);
    assert(gps->data_ready(gps) && gps->data.sequence == 1);
    assert(gps->data.sAcc == 44 && gps->data.pDOP == 170 && gps->data.lat == 157);
    uint32_t stamp = gps->data.update_ms;
    clock_ms += 200;
    packet(100,3,1,170,-1,100);
    packet(99,3,1,170,-1,100);
    const uint8_t short_frame[] = {0xB5,0x62,1,7,1,0,0};
    feed(short_frame,sizeof(short_frame));
    assert(gps->data.update_ms == stamp && gps->data.sequence == 1);
    clock_ms += 300;
    assert(!gps->data_ready(gps));
    packet(200,5,1,170,-1,100);
    assert(!gps->data_ready(gps));
    packet(300,3,0,170,-1,100);
    assert(!gps->data_ready(gps));
    packet(400,3,1,0,-1,100);
    assert(!gps->data_ready(gps));
    assert(gps_init(gps));
    packet(604799999,3,1,140,-1,100);
    packet(5,3,1,130,-1,100);
    assert(gps->data.sequence == 2 && gps->data.itow_ms == 5);
    puts("PASS UBX framing, lengths, CK_A/B, timeouts, fields, duplicate/out-of-order, weekly wrap");
}

static void test_ekf(void)
{
    position_ekf_t e;
    position_ekf_reset(&e);
    position_ekf_update_baro(&e,-1.0f);
    assert(e.baro_valid && e.baro_alt == -1.0f && !position_ekf_ready(&e));
    for (int i = 0; i < 3; ++i)
        position_ekf_update_gps(&e,0,0,0,0,0);
    assert(!position_ekf_ready(&e) && isfinite(e.pos_n) && isfinite(e.P[0]));
    position_ekf_update_gps(&e,230000000,1080000000,1,0,100);
    assert(position_ekf_ready(&e));
    position_ekf_predict(&e,0.1f);
    assert(fabsf(e.pos_n - 0.1f) < 1e-5f);
    position_ekf_update_gps(&e,230000000,1080000001,1,0,100);
    assert(e.pos_e > 0.009f && e.pos_e < 0.011f);
    position_ekf_update_baro(&e,NAN);
    assert(!position_ekf_ready(&e));
    e.vel_n = NAN;
    position_ekf_predict(&e,0.1f);
    assert(!position_ekf_ready(&e) && isfinite(e.vel_n));
    puts("PASS EKF zero DOP, NaN, independent altitude, prediction, sub-metre resolution");
}

static void test_snapshot(void)
{
    baroDev_t *baro = &g_bmp280_baro;
    chip_id = 0;
    assert(!baro_init(baro) && !baro->read_press);
    chip_id = BMP280_CHIP_ID;
    clock_ms = UINT32_MAX - 17U;
    position_sensor_init();
    rt_device_t uart = bz121_get_uart_dev();
    last_loop_ms = clock_ms;
    float n = 7, e = 7, a = 7;
    assert(!position_get_snapshot(&n,&e,&a) && n == 0 && e == 0 && a == 0);
    packet(100,3,1,140,-1,100);
    position_poll(uart);
    assert(!position_get_snapshot(&n,&e,&a));
    clock_ms += 10;
    position_poll(uart);
    assert(position_get_snapshot(&n,&e,&a) && !irq_mask);
    assert(baro->temp == 2508 && baro->pressure == 100653);
    assert(a > 50 && a < 60 && fabsf(n - 0.01f) < 1e-5f);
    clock_ms += 10;
    position_poll(uart);
    assert(position_get_snapshot(&n,&e,&a) && fabsf(n - 0.02f) < 1e-5f);
    spi_error = true;
    clock_ms += 10;
    position_poll(uart);
    assert(!position_get_snapshot(&n,&e,&a) && a == 0 && !baro->valid);
    spi_error = false;
    for (int i = 0; i < 2; i++) { clock_ms += 10; position_poll(uart); }
    assert(position_get_snapshot(&n,&e,&a));
    clock_ms += BARO_MAX_AGE_MS;
    assert(!position_get_snapshot(&n,&e,&a));
    packet(200,2,1,100,-1,100);
    position_poll(uart);
    assert(!g_position_ekf.gps_valid);
    packet(300,3,1,100,-1,100);
    clock_ms += 10;
    position_poll(uart);
    assert(position_get_snapshot(&n,&e,&a));
    for(int i=0;i<50;i++){clock_ms += 10;position_poll(uart);}
    assert(!position_get_snapshot(&n,&e,&a) && !g_position_ekf.gps_valid);
    packet(400,3,1,140,-1,100);
    clock_ms += 10;
    position_poll(uart);
    assert(position_get_snapshot(&n,&e,&a));
    uart_error = 1;
    position_poll(uart);
    assert(!position_get_snapshot(&n,&e,&a));
    puts("PASS BMP280 reference data, bad ID, mixed rates, tick wrap, atomic snapshots, SPI/UART errors, fix loss and stale sensors");
}

int main(void)
{
    test_ubx();
    test_time_resync();
    test_uart_fifo();
    test_ekf();
    test_snapshot();
    uart_error = 0;
    test_schedule = 1;
    clock_ms = 100;
    if (setjmp(nav_exit) == 0)
        position_thread_entry(NULL);
    assert(nav_polls == 5 && fc_schedule_nav_missed() == 2);
    puts("PASS navigation thread 5 ms phase, overrun skip and missed counter");
    return 0;
}
