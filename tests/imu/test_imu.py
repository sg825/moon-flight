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
static int locked;
#define rt_enter_critical() do { assert(!locked); locked = 1; } while (0)
#define rt_exit_critical() do { assert(locked); locked = 0; } while (0)
static struct {bool armed;} g_flight_control;
static bool flight_imu_fresh(void){assert(locked); return true;}
struct rt_spi_device {int dummy;};
struct rt_spi_configuration {int mode, data_width, max_hz;};
static struct rt_spi_device spi;
static int fail_attach,fail_config,fail_read,fail_write,whoami,samples;
static int16_t frame[6]={0,0,2048,10,0,0};
static uint8_t regs[3][128], bank, status = 8;
static int no_data, short_read, half_lsb, bad_odr;
static void rt_thread_mdelay(int n);
static int rt_hw_spi_device_attach(const char *b,const char *d,int port,int pin){return fail_attach;}
static void *rt_device_find(const char *name){ return &spi; }
static int rt_spi_configure(void *d, struct rt_spi_configuration *c){
 assert(c->mode==0 && c->data_width==8 && c->max_hz==18000000); return fail_config;
}
static int rt_spi_send_then_recv(void *d,const uint8_t *addr,int size,uint8_t *buf,uint8_t n) {
 assert(n>15 && !locked);
 memset(buf,0x5a,n); return fail_read?-1:0;
}
static int rt_spi_transfer(void *d, const uint8_t *tx, uint8_t *rx, int n) {
 assert(!locked && d==&spi && tx!=rx && n>1 && n<=16);
 memset(rx,0,n);
 const unsigned reg=tx[0]&127;
 if(!(tx[0]&128)) {
    assert(n==2);
    if(fail_write) return -1;
    if(reg==0x76){bank=tx[1]; assert(bank<3);}
    else if(bank==0 && reg==0x11) {
       memset(regs,0,sizeof(regs)); regs[0][0x64]=0x9a; regs[0][0x4d]=0x91;
    } else {
       assert(bank || reg!=0x4d);
       regs[bank][reg]=tx[1];
    }
    return n;
 }
 if(fail_read) return -1;
 for(int i=1;i<n;i++) assert(tx[i]==0xff);
 assert(bank==0);
 if(reg==0x75) rx[1]=whoami;
 else if(reg==0x2d) {assert(n==2);rx[1]=0x18;}
 else if(reg==0x1f) {
    assert(n==16); ++samples;
    for(int i=0;i<6;i++) {
       int16_t value=frame[i]+(half_lsb && i==3 && (samples&1));
       rx[1+2*i]=(uint8_t)(value>>8);rx[2+2*i]=(uint8_t)value;
    }
    rx[15]=samples<=no_data ? 0 : status;
 } else {
    memcpy(rx+1,&regs[0][reg],n-1);
    if(bad_odr && reg==0x4e) rx[2]=6;
 }
 return short_read?n-1:n;
}
"""
for f in ['driver/spi_dev/spi_dev.h','driver/spi_dev/spi_dev.c','driver/accgyro/icm42688.h','driver/accgyro/icm42688.c','flight/imu.h','flight/imu.c']:
    s+='\n'+code(f)
s+=r"""
typedef uint32_t rt_uint32_t;
typedef uint16_t rt_uint16_t;
typedef int rt_bool_t;
typedef struct {uint32_t sts;} spi_type;
#define RT_FALSE 0
#define RT_TRUE 1
#define RESET 0
#define SPI_I2S_BF_FLAG 0x80U
#define SPI_I2S_ROERR_FLAG 0x40U
#define SPI_MMERR_FLAG 0x20U
#define RT_TICK_PER_SECOND 1000
struct dma_config {volatile rt_bool_t dma_done;};
struct at32_spi_config {spi_type *spi_x;struct dma_config *dma_tx, *dma_rx;};
static struct at32_spi_config spi_config[2];
static volatile uint32_t spi_fault[2];
static struct {int LOAD, VAL;} tick = {287999,0};
static unsigned tick_step;
static void advance_timer(void){tick.VAL=(tick.VAL+288000U-tick_step)%288000U;}
#define SysTick (advance_timer(), &tick)
static int spi_i2s_flag_get(spi_type *p, int flag){return (p->sts & flag)!=0;}
static void spi_i2s_flag_clear(spi_type *p, int flag){p->sts &= ~flag;}
static int bench_ticks,arm_on_tick;
static void rt_thread_mdelay(int n){
    assert(!locked);
    if(bench_ticks && n==1){
        ++sample_sequence;
        if(++bench_ticks==arm_on_tick) g_flight_control.armed=true;
    }
}
"""
drv=code('libraries/rt_drivers/drv_spi.c')
s+=drv[drv.index('static rt_bool_t spi_wait_flag'):drv.index('static void spi_abort_channel')]
s+=drv[drv.index('static void spi_isr('):drv.index('void SPI1_IRQHandler(void)')].split('#ifdef BSP_USING_SPI1')[0]
s+=r"""
int main(void) {
    FLOAT_XYZ gyro={0,0,1},acc={0,0,1};
    FLOAT_ANGLE angle={0};
    fail_attach=1; assert(!IMU_init() && !IMU_Prepare_Data());
    fail_attach=0; fail_config=1; assert(!IMU_init());
    fail_config=0; fail_write=1; assert(!IMU_init());
    fail_write=0; assert(!IMU_init() && !IMU_Prepare_Data());
    whoami=0x47; bad_odr=1; assert(!IMU_init()); bad_odr=0;
    frame[3]=2000; assert(!IMU_init());
    frame[3]=0; frame[5]=82; assert(!IMU_init());
    frame[5]=21; assert(!IMU_init()); frame[5]=0;
    frame[2]=-2048; assert(!IMU_init());
    frame[0]=1024; frame[2]=1774; assert(IMU_init());
    assert(fabsf(Att_Angle.rol-30)<0.02f && fabsf(Att_Angle.pit)<0.01f);
    assert(IMU_Prepare_Data() && IMUupdate(&Gyr_filt,&Acc_filt,&Att_Angle));
    assert(fabsf(Att_Angle.rol-30)<0.02f);
    frame[0]=0; frame[1]=-1024; assert(IMU_init());
    assert(fabsf(Att_Angle.pit+30)<0.02f && fabsf(Att_Angle.rol)<0.01f);
    frame[1]=0;frame[2]=2048;
    status=0; samples=0; assert(!IMU_init() && samples==250); status=8;
    no_data=5; half_lsb=1; samples=0; assert(IMU_init() && samples==205);
    assert(g_icm_accgyro.gyroData_offset[0]==0.5f);
    no_data=half_lsb=0;
    frame[3]=10; samples=0;
    assert(IMU_init() && samples==200 && g_icm_accgyro.gyroData_offset[0]==10);
    assert(regs[0][0x64]==0xea && regs[0][0x4d]==0x91);
    assert(regs[0][0x4e]==15 && regs[0][0x4f]==3 && regs[0][0x50]==3 && regs[0][0x52]==255);
    assert(regs[1][12]==6 && regs[1][13]==36 && regs[1][14]==160);
    assert(regs[2][3]==12 && regs[2][4]==36 && regs[2][5]==160);
    assert(IMU_Prepare_Data() && Gyr_filt.X==0.0f && Acc_filt.Z==1.0f);
    printf("PASS ODR, AAF, reserved bits, tilt signs, inversion, slow yaw and bounded calibration\n");
    status=0;frame[3]=500;
    assert(IMU_Read_Sample()==IMU_SAMPLE_NONE && g_icm_accgyro.gyroData[0]==10 && gyro_state.X==0);
    status=0x18;assert(IMU_Read_Sample()==IMU_SAMPLE_ERROR);
    status=8; short_read=1;assert(IMU_Read_Sample()==IMU_SAMPLE_ERROR); short_read=0;
    assert(IMU_Read_Sample()==IMU_SAMPLE_NEW && Gyr_filt.X>0);
    float before=Gyr_filt.X;
    assert(IMU_Read_Sample()==IMU_SAMPLE_NEW && Gyr_filt.X>before);
    uint8_t large[24]; assert(spi_read_regs(&spi,0x88,large,24) && large[23]==0x5a);
    printf("PASS DRDY, unchanged data with new DRDY, reset, short transfer and long SPI reads\n");
    fail_read=1; assert(!IMU_Prepare_Data()); fail_read=0;
    frame[2]=INT16_MIN; assert(!IMU_Prepare_Data());
    memset(frame,0,sizeof(frame)); assert(!IMU_Prepare_Data());
    memset(frame,-1,sizeof(frame)); assert(!IMU_Prepare_Data());
    for(int i=0;i<8000;i++) assert(IMUupdate(&gyro,&acc,&angle));
    assert(fabsf(angle.yaw-57.29578f)<0.02f);
    printf("PASS invalid sample flags, valid zero axes yaw=%.5f\n",angle.yaw);
    acc.Z=0; assert(IMUupdate(&gyro,&acc,&angle));
    acc.Z=NAN; assert(!IMUupdate(&gyro,&acc,&angle));
    memset(frame,0,sizeof(frame));frame[2]=2048;
    assert(IMU_init());
    for(int i=0;i<16000;i++){
        FLOAT_XYZ move={0.5f,0,1};
        assert(IMUupdate(&Gyr_filt,&move,&Att_Angle));
    }
    assert(fabsf(Att_Angle.rol)<0.001f);
    printf("PASS 0.5 g lateral manoeuvre does not tilt attitude estimate\n");
    frame[2]=2058;frame[3]=15;
    for(int i=0;i<2;i++) {
        samples=0; assert(icm42688_calibrate(&g_icm_accgyro,true));
        assert(samples==200 && g_icm_accgyro.accData_offset[2]==10 && g_icm_accgyro.gyroData_offset[0]==15);
    }
    assert(IMU_Prepare_Data() && Acc_filt.Z==1.0f);
    frame[0]=2048; frame[2]=0; assert(!icm42688_calibrate(&g_icm_accgyro,true));
    assert(g_icm_accgyro.accData_offset[2]==10);
    printf("PASS repeated calibration preserves gravity, rejects inclined level calibration\n");
    char *args[]={"imu_set_Kp","1.5"};
    g_flight_control.armed=true; imu_set_Kp(2,args); assert(imu_Kp==0.5f);
    g_flight_control.armed=false; imu_set_Kp(2,args); assert(imu_Kp==1.5f && fabsf(IMU_CalcDynamicKp(0,0,1)-1.6f)<0.001f);
    printf("PASS gain command when locked only\n");
    g_icm_accgyro.accData[0]=0;g_icm_accgyro.accData[2]=2058;
    g_icm_accgyro.gyroData[0]=5;
    bench_ticks=1;arm_on_tick=20;samples=0;
    imu_calibrate(0,NULL);assert(g_flight_control.armed && g_icm_accgyro.gyroData_offset[0]==15);
    g_flight_control.armed=false;bench_ticks=1;arm_on_tick=0;sample_sequence=UINT32_MAX-1;
    imu_calibrate(0,NULL);assert(!samples && g_icm_accgyro.gyroData_offset[0]==5);
    printf("PASS bench calibration does not touch SPI, handles wrap and refuses armed commit\n");
    struct dma_config tx={1},rx={1};spi_type bus={0};
    spi_config[0]=(struct at32_spi_config){&bus,&tx,&rx};
    assert(spi_wait_dma(spi_config,1,16,18000000));
    tx.dma_done=0;assert(!spi_wait_dma(spi_config,1,16,18000000));
    tx.dma_done=1;rx.dma_done=0;assert(!spi_wait_dma(spi_config,1,16,18000000));
    assert(spi_wait_dma(spi_config,0,16,18000000));
    rx.dma_done=1;bus.sts=SPI_I2S_BF_FLAG;assert(!spi_wait_dma(spi_config,1,16,18000000));
    bus.sts=SPI_I2S_ROERR_FLAG;spi_isr(0);
    assert(!bus.sts && !spi_wait_dma(spi_config,1,16,18000000));
    spi_fault[0]=0;bus.sts=SPI_MMERR_FLAG;assert(!spi_wait_dma(spi_config,1,16,18000000));
    bus.sts=0;tick_step=23039;assert(spi_wait_dma(spi_config,1,16,18000000));
    tick_step=23040;assert(!spi_wait_dma(spi_config,1,16,18000000));
    printf("PASS DMA completion, latched SPI errors, SysTick wrap, 80 us boundary and stalled counter\n");
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="moon-imu-") as t:
    Path(t, "imu-test.c").write_text(s, encoding="utf-8")
    for optimization in ("/Od", "/O2"):
        print("IMU + SPI wait:", optimization, flush=True)
        subprocess.run(["cl", "/nologo", "/utf-8", "/std:c11", optimization, "imu-test.c"], cwd=t, check=True)
        subprocess.run([str(Path(t, "imu-test.exe"))], cwd=t, check=True, timeout=10)
