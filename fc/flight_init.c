#include "flight_init.h"
#include "at32f435_437_wk_config.h"
#include "bz121.h"
#include "bmp280.h"
#include "dshot600.h"
#include "elrs.h"
#include "flight_control.h"
#include "imu.h"
#include "position_init.h"

extern int ano_update_init(void);

// 飞行器初始化函数
bool flight_init(void)
{
    if (!rx_init() || !IMU_init() || !dshot600_init())
        return false;

    // 定位不可用时，ACRO 和 ANGLE 仍可独立运行。
    position_sensor_init();
    if (!flight_control_start())
        return false;
    if (ano_update_init() != 0)
        rt_kprintf("[FC] Telemetry unavailable\n");

    // 初始化定时器1,定时触发控制中断
    crm_periph_clock_enable(CRM_TMR1_PERIPH_CLOCK, TRUE);
    nvic_irq_enable(TMR1_OVF_TMR10_IRQn, 0, 0);
    wk_tmr1_init();

    return true;
}
