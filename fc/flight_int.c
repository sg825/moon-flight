#include "at32f435_437_conf.h"
#include <rtthread.h>
#include <stdint.h>

extern void flight_timer_tick(uint32_t irq_cycles);

void TMR1_OVF_TMR10_IRQHandler(void)
{
    const uint32_t irq_cycles = DWT->CYCCNT;
    rt_interrupt_enter();
    if (tmr_interrupt_flag_get(TMR1, TMR_OVF_FLAG) != RESET)
    {
        // 先清本次溢出，避免信号量操作结束后误清期间到达的下一拍。
        tmr_flag_clear(TMR1, TMR_OVF_FLAG);
        flight_timer_tick(irq_cycles);
    }
    rt_interrupt_leave();
}
