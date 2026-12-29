"""Compile the actual firmware encoder, pass the bytes to the ground station."""
from pathlib import Path
import subprocess
import sys
import tempfile
sys.dont_write_bytecode = True
root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / "tools"))
import drone_ground_station as station

with tempfile.TemporaryDirectory() as temp:
    work = Path(temp)
    (work / 'rtthread.h').write_text("""
#pragma once
#include <stdint.h>
#define MSH_CMD_EXPORT(...)
#define rt_kprintf(...) ((void)0)
#define rt_enter_critical() ((void)0)
#define rt_exit_critical() ((void)0)
""")
    (work / 'rtdevice.h').write_text("""
#pragma once
struct rt_serial_device;
struct ops { int (*putc)(struct rt_serial_device *, char); };
struct rt_serial_device { struct ops *ops; };
struct rt_serial_device *rt_console_get_device(void);
""")
    (work / 'test.c').write_text("""
#include <assert.h>
#include "rtdevice.h"
#include "ano_data.h"
#include "flight_params.c"
static FILE *capture;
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
    return 0;
}
""")
    subprocess.run(['cl','/nologo','/utf-8','/O2','/std:c11','/I.', '/I'+str(root/'fc'),
                    '/I'+str(root/'communication'), str(root/'communication/ano_data.c'),
                    str(root/'fc/flight_control.c'), 'test.c', '/Fe:loopback.exe'],
                   cwd=work,check=True)
    subprocess.run([str(work/'loopback.exe')],cwd=work,check=True,timeout=10)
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
