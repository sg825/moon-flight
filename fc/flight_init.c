#include "flight_init.h"
#include "ano_data.h"
#include "at32f435_437_wk_config.h"
#include "dshot600.h"
#include "elrs.h"
#include "flight_control.h"
#include "imu.h"
#include "position_init.h"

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

    // wk_tmr1_init 内的 tmr_base_init 会触发一次软件溢出以装载分频值。
    // 清除配置产生的事件后再接收真正的 8 kHz 硬件节拍。
    nvic_irq_disable(TMR1_OVF_TMR10_IRQn);
    crm_periph_clock_enable(CRM_TMR1_PERIPH_CLOCK, TRUE);
    wk_tmr1_init();
    tmr_flag_clear(TMR1, TMR_OVF_FLAG);
    NVIC_ClearPendingIRQ(TMR1_OVF_TMR10_IRQn);
    nvic_irq_enable(TMR1_OVF_TMR10_IRQn, 0, 0);

    return true;
}
