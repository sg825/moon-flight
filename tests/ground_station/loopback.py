"""Exercise both directions of the station/firmware protocol without a serial port."""
from pathlib import Path
import subprocess
import sys
import tempfile
sys.dont_write_bytecode = True
root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / "tools"))
import drone_ground_station as station
import station_link


def with_checksum(body):
    """Independent weighted-sum form, also used for invalid but correctly signed values."""
    data = body.encode('ascii')
    first = sum(data) % 256
    second = sum(i * byte for i, byte in enumerate(reversed(data), 1)) % 256
    return f'{body}{first:03d}{second:03d}'


def vectors():
    """A=apply, B=already armed, C=armed before lock acquisition, R=malformed."""
    fields = ('0.0101', '0.0202', '0.0303', '0.0404', '0.0505', '0.0606',
              '0.0707', '0.0808', '0.0909', '725')
    command, values = station_link.rate_packet(fields)
    assert command.startswith('fc_rates ') and command.endswith('\r\n')
    packet = command[9:-2]
    assert len(packet) == 56 and packet == with_checksum(packet[:50])
    yield 'B', packet, None
    yield 'C', packet, None
    for n in range(56):
        yield 'R', packet[:n], None
        yield 'R', packet[:n] + str((int(packet[n]) + 1) % 10) + packet[n+1:], None
    yield 'R', packet + '0', None
    yield 'R', packet + ' extra', None
    for n in range(56):
        changed = packet[:n] + 'x' + packet[n+1:]
        yield 'R', with_checksum(changed[:50]) if n < 50 else changed, None
    for n in range(9):
        i = n * 5
        yield 'R', with_checksum(packet[:i] + '32768' + packet[i+5:50]), None
    for bad in ('00000', '02001', '99999'):
        yield 'R', with_checksum(packet[:45] + bad), None
    # Decimal checksum bytes above 255 must not wrap when parsed.
    yield 'R', f'{packet[:50]}{int(packet[50:53])+256:03d}{packet[53:]}', None
    yield 'R', f'{packet[:53]}{int(packet[53:])+256:03d}', None
    yield 'A', packet, values
    for edge in (['3.2767'] * 9 + ['2000'], ['0'] * 9 + ['1'],
                 list(map(str, station_link.RATE_DEFAULTS))):
        wire, values = station_link.rate_packet(edge)
        yield 'A', wire[9:-2], values


with tempfile.TemporaryDirectory() as temp:
    work = Path(temp)
    (work / 'rtthread.h').write_text("""
#pragma once
#include <stdint.h>
#define MSH_CMD_EXPORT(...)
void mock_printf(const char *, ...);
void rt_enter_critical(void);
void rt_exit_critical(void);
#define rt_kprintf mock_printf
""")
    (work / 'rtdevice.h').write_text("""
#pragma once
struct rt_serial_device;
struct ops { int (*putc)(struct rt_serial_device *, char); };
struct rt_serial_device { struct ops *ops; };
struct rt_serial_device *rt_console_get_device(void);
""")
    (work / 'test.c').write_text(r"""
#include <assert.h>
#include <stdarg.h>
#include <string.h>
#include "rtdevice.h"
#include "ano_data.h"
#include "flight_params.c"
static FILE *capture;
static int locked, locks, arm_on_entry;
static char response[128];
void mock_printf(const char *format, ...)
{
    assert(!locked);
    va_list ap;
    va_start(ap,format);
    vsnprintf(response,sizeof(response),format,ap);
    va_end(ap);
}
void rt_enter_critical(void)
{
    assert(!locked);
    locked = 1;
    ++locks;
    if (arm_on_entry)
        g_flight_control.armed = 1;
}
void rt_exit_critical(void)
{
    assert(locked);
    locked = 0;
}
static int capture_byte(struct rt_serial_device *p, char c)
{
    return fputc((unsigned char)c, capture);
}
struct rt_serial_device *rt_console_get_device(void)
{
    static struct ops ops = {capture_byte};
    static struct rt_serial_device port = {&ops};
    return &port;
}
static void check_rates(flight_control_t *f)
{
    char line[128];
    capture = fopen("rates.bin", "wb");
    assert(capture);
    while (fgets(line,sizeof(line),stdin))
    {
        line[strcspn(line,"\r\n")] = 0;
        char mode = line[0];
        assert(!strncmp(line + 1," fc_rates ",10));
        char *packet = line + 11;
        char *extra = strchr(packet,' ');
        if (extra) *extra++ = 0;
        char *args[] = {"fc_rates",packet,extra,NULL};
        locks = 0;
        response[0] = 0;
        f->armed = mode == 'B';
        arm_on_entry = mode == 'C';
        flight_control_t before;
        memcpy(&before,f,sizeof(before));
        float limit = rate_limit_max;
        fc_rates(extra ? 3 : *packet ? 2 : 1,args);
        assert(!locked);
        if (mode != 'A')
        {
            if (arm_on_entry) before.armed = 1;
            assert(!memcmp(&before,f,sizeof(before)) && rate_limit_max == limit);
            if (mode == 'R')
                assert(!locks && !strcmp(response,"Rejected: invalid fc_rates\n"));
            else
                assert(locks == 1 && !strcmp(response,"Rejected: disarm before tuning\n"));
            continue;
        }
        assert(locks == 1 && !strcmp(response,"Updated fc_rates\n"));
        pid_controller_t *r=&f->pid_rate_roll, *p=&f->pid_rate_pitch, *y=&f->pid_rate_yaw;
        assert(r->limit == FC_RATE_OUTPUT_MAX && p->limit == FC_RATE_OUTPUT_MAX &&
               y->limit == FC_RATE_OUTPUT_MAX);
        ANO_DT_Send_PID_Params(r->kp,p->kp,y->kp,r->ki,p->ki,y->ki,
                               r->kd,p->kd,y->kd,rate_limit_max);
    }
    assert(fclose(capture) == 0);
}
int main(void)
{
    flight_control_t *f = &g_flight_control;
    flight_control_init(f);
    char *args[] = {"kp", "0.0020", "0.0021", "0.0022"};
    f->armed = true;
    fc_set_rate_kp(4, args);
    assert(f->pid_rate_roll.kp == 0.0017f);
    f->armed = false;
    args[2] = "NaN";
    fc_set_rate_kp(4, args);
    assert(f->pid_rate_roll.kp == 0.0017f);
    capture = fopen("out.bin", "wb");
    assert(capture);
    ANO_DT_Send_Euler_Angles(0.1f, 1.0f, 361.0f);
    ANO_DT_Send_IMU_RawData(1,2,3,4,5,6,0);
    ANO_DT_Send_Sensor_Data(1,2,3,4,5,0,0);
    ANO_DT_Send_RC_ChData(1,2,3,4,5,6,7,8,9,10);
    ANO_DT_Send_GPS_Data(3,10,1,2,3,4,5,6,7,8,9);
    ANO_DT_Send_PID_Params(f->pid_rate_roll.kp,f->pid_rate_pitch.kp,f->pid_rate_yaw.kp,
                           0,0,0,0,0,0,rate_limit_max);
    args[2] = "0.0021";
    fc_set_rate_kp(4, args);
    assert(f->pid_rate_roll.kp == 0.0020f && f->pid_rate_pitch.kp == 0.0021f);
    char *limit[] = {"limit","450"};
    fc_set_rate_limit(2, limit);
    assert(rate_limit_max == 450);
    assert(fclose(capture) == 0);
    check_rates(f);
    return 0;
}
""")
    subprocess.run(['cl','/nologo','/utf-8','/O2','/std:c11','/I.', '/I'+str(root/'fc'),
                    '/I'+str(root/'communication'), str(root/'communication/ano_data.c'),
                    str(root/'fc/flight_control.c'), 'test.c', '/Fe:loopback.exe'],
                   cwd=work,check=True)
    cases = list(vectors())
    commands = ''.join(f'{mode} fc_rates {packet}\n' for mode, packet, _ in cases)
    subprocess.run([str(work/'loopback.exe')], cwd=work, check=True, timeout=10,
                   input=commands.encode('ascii'))
    expected = [values for _, _, values in cases if values is not None]
    records = station_link.AnoStream().feed((work / 'rates.bin').read_bytes())
    decoded = [station_link.decode_rate_pid(frame) for frame in records]
    assert decoded == [tuple(v / 10000 for v in values[:9]) + (values[9],) for values in expected]
    print(f'PASS Python rate_packet -> C fc_rates -> F4: {len(expected)} full commits, '
          f'{len(cases)-len(expected)} unchanged rejects including arm-at-lock')
    raw = (work/'out.bin').read_bytes()
    stream = station.AnoStream()
    frames = [frame for b in raw for frame in stream.feed(bytes([b]),0)]
    assert [frame[2] for frame in frames] == [3,1,2,0x40,0x30,0xf4]
    assert b''.join(frames) == raw and b'\n' in raw
    assert station.decode_rate_pid(frames[-1]) == station.RATE_DEFAULTS
    ui = station.DroneGroundStation.__new__(station.DroneGroundStation)
    ui.gps_data = {}
    ui.append_data_log = lambda: None
    ui.parse_ano_frame(frames[4])
    assert station.GPS_FIX_LABELS[2] == "2D定位"
    assert station.GPS_FIX_LABELS[ui.gps_data["fix_sta"]] == "3D定位"
    assert (ui.gps_data["sacc"], ui.gps_data["vacc"]) == (800, 900)
    print("PASS C encoder to Python ground station: 6 frames, PID precision and disarmed-only tuning")
