"""Run from a VS 2022 developer prompt via python tests/imu/test_imu.py."""
from pathlib import Path
import subprocess
import tempfile
import re
repo = Path(__file__).resolve().parents[2]
def code(f):
    return re.sub(r'^#include .*', '', (repo/f).read_text(encoding='utf-8'), flags=re.M)
s = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define MOON_ENABLE_BENCH_COMMANDS 1
#define MSH_CMD_EXPORT(...)
#define GPIOC 0
#define GPIO_PINS_4 4
#define RT_EOK 0
#define RT_SPI_MODE_0 0
#define RT_SPI_MSB 0
#define rt_kprintf printf
#define rt_enter_critical() ((void)0)
#define rt_exit_critical() ((void)0)
static struct {bool armed;} g_flight_control;
struct rt_spi_device {int dummy;};
struct rt_spi_configuration {int mode, data_width, max_hz;};
static struct rt_spi_device spi;
static int fail_attach,fail_config,fail_read,fail_write,whoami,samples;
static int16_t frame[6]={0,0,2048,100,0,0};
static int rt_hw_spi_device_attach(const char *b,const char *d,int port,int pin){return fail_attach;}
static void *rt_device_find(const char *name){ return &spi; }
static int rt_spi_configure(void *d,void *c){return fail_config;}
static void rt_thread_mdelay(int n){}
static size_t rt_spi_send(void *d,const void *b,size_t n){return fail_write?0:n;}
static int rt_spi_send_then_recv(void *d,const uint8_t *addr,int size,uint8_t *buf,uint8_t n) {
 if(fail_read) return -1;
 if(*addr==0xf5) *buf=whoami;
 else if(*addr==0xcd) *buf=0;
 else if(*addr==0xcf){assert(n==2);buf[0]=buf[1]=3;}
 else {assert(*addr==0x9f && n==12); samples++;
       for(int i=0;i<6;i++){ buf[2*i]=(uint8_t)(frame[i]>>8);buf[2*i+1]=(uint8_t)frame[i];}}
 return 0;
}
"""
for f in ['driver/spi_dev/spi_dev.h','driver/spi_dev/spi_dev.c','driver/accgyro/icm42688.h','driver/accgyro/icm42688.c','flight/imu.h','flight/imu.c']:
    s+='\n'+code(f)
s+=r"""
typedef uint32_t rt_uint32_t;
typedef uint16_t rt_uint16_t;
typedef int rt_bool_t;
typedef int spi_type;
#define RT_FALSE 0
#define RT_TRUE 1
#define RESET 0
#define SPI_I2S_BF_FLAG 1
#define RT_TICK_PER_SECOND 1000
struct dma_config {volatile rt_bool_t dma_done;};
struct at32_spi_config {spi_type *spi_x;struct dma_config *dma_tx, *dma_rx;};
static struct {int LOAD, VAL;} tick = {287999,0};
#define SysTick (&tick)
static int spi_i2s_flag_get(spi_type *p, int flag){return *p;}
"""
drv=code('libraries/rt_drivers/drv_spi.c')
s+=drv[drv.index('static rt_bool_t spi_wait_flag'):drv.index('static void spi_abort_channel')]
s+=r"""
int main(void) {
    FLOAT_XYZ gyro={0,0,1},acc={0,0,1};
    FLOAT_ANGLE angle={0};
    fail_attach=1; assert(!IMU_init() && !IMU_Prepare_Data());
    fail_attach=0; fail_config=1; assert(!IMU_init());
    fail_config=0; fail_write=1; assert(!IMU_init());
    fail_write=0; assert(!IMU_init() && !IMU_Prepare_Data());
    whoami=0x47; frame[3]=2000; assert(!IMU_init());
    frame[3]=100; samples=0;
    assert(IMU_init() && samples==200 && g_icm_accgyro.gyroData_offset[0]==100);
    assert(IMU_Prepare_Data() && Gyr_filt.X==0.0f && Acc_filt.Z==1.0f);
    printf("PASS init failures, 200 stationary samples and 1g\n");
    fail_read=1; assert(!IMU_Prepare_Data()); fail_read=0;
    frame[2]=INT16_MIN; assert(!IMU_Prepare_Data());
    memset(frame,0,sizeof(frame)); assert(!IMU_Prepare_Data());
    memset(frame,-1,sizeof(frame)); assert(!IMU_Prepare_Data());
    for(int i=0;i<8000;i++) assert(IMUupdate(&gyro,&acc,&angle));
    assert(fabsf(angle.yaw-57.29578f)<0.02f);
    printf("PASS invalid sample flags, valid zero axes yaw=%.5f\n",angle.yaw);
    acc.Z=0; assert(IMUupdate(&gyro,&acc,&angle));
    acc.Z=NAN; assert(!IMUupdate(&gyro,&acc,&angle));
    memset(frame,0,sizeof(frame));frame[2]=2058;frame[3]=30;
    for(int i=0;i<2;i++) {
        samples=0; assert(icm42688_calibrate(&g_icm_accgyro,true));
        assert(samples==200 && g_icm_accgyro.accData_offset[2]==10 && g_icm_accgyro.gyroData_offset[0]==30);
    }
    assert(IMU_Prepare_Data() && Acc_filt.Z==1.0f);
    frame[0]=2048; frame[2]=0; assert(!icm42688_calibrate(&g_icm_accgyro,true));
    assert(g_icm_accgyro.accData_offset[2]==10);
    printf("PASS repeated calibration preserves gravity, rejects inclined level calibration\n");
    char *args[]={"imu_set_Kp","1.5"};
    g_flight_control.armed=true; imu_set_Kp(2,args); assert(imu_Kp==0.5f);
    g_flight_control.armed=false; imu_set_Kp(2,args); assert(imu_Kp==1.5f && fabsf(IMU_CalcDynamicKp(0,0,1)-1.6f)<0.001f);
    printf("PASS gain command when locked only\n");
    struct dma_config tx={1},rx={1};int busy=0;
    struct at32_spi_config cfg={&busy,&tx,&rx};
    assert(spi_wait_dma(&cfg,1,12,18000000));
    tx.dma_done=0;assert(!spi_wait_dma(&cfg,1,12,18000000));
    tx.dma_done=1;rx.dma_done=0;assert(!spi_wait_dma(&cfg,1,12,18000000));
    assert(spi_wait_dma(&cfg,0,12,18000000));
    busy=1;assert(!spi_wait_dma(&cfg,0,12,18000000));
    printf("PASS DMA completion and bounded waits with stalled SysTick\n");
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="moon-imu-") as t:
    Path(t, "imu-test.c").write_text(s, encoding="utf-8")
    for optimization in ("/Od", "/O2"):
        print("IMU + SPI wait:", optimization, flush=True)
        subprocess.run(["cl", "/nologo", "/utf-8", "/std:c11", optimization, "imu-test.c"], cwd=t, check=True)
        subprocess.run([str(Path(t, "imu-test.exe"))], cwd=t, check=True, timeout=10)
