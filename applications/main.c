#include "ano_data.h"
#include "at32f435_437_wk_config.h"
#include "bmp280.h"
#include "drv_common.h"
#include "drv_gpio.h"
#include "flight_init.h"
#define FC_SCHEDULE_CONSTANTS_ONLY
#include "flight_schedule.h"
#include "imu.h"
#include "wk_system.h"
#include <rtdevice.h>
#include <rtthread.h>

#ifdef MOON_SD_BENCH
int main(void)
{
    rt_kprintf("SD bench only. Flight control, GPS and LED disabled.\n");
    return 0;
}
#else
/* defined the led1 pin: pc2 */
#define LED1_PIN GET_PIN(C, 2)
static volatile rt_uint32_t speed = 100;

void flight_init_entry(void *parameter)
{
    if (flight_init())
        speed = 500;
    else
        rt_kprintf("[FC] Startup failed. Motor control disabled.\n");
}

int main(void)
{
    /* PC2 is not configured in the SD-only build. */
    rt_pin_mode(LED1_PIN, PIN_MODE_OUTPUT);

    rt_thread_t worker = rt_thread_create("fc_init", flight_init_entry, RT_NULL, 3072,
                                           FC_PRIORITY_INIT, FC_SLICE_TICKS);
    if (!worker || rt_thread_startup(worker) != RT_EOK)
    {
        if (worker)
            rt_thread_delete(worker);
        rt_kprintf("[FC] Cannot start initialization thread\n");
    }

    while (1)
    {
        rt_pin_write(LED1_PIN, PIN_LOW);
        rt_thread_mdelay(speed);

        rt_pin_write(LED1_PIN, PIN_HIGH);
        rt_thread_mdelay(speed);
    }
}
#endif
