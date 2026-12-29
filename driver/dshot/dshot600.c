/**
 **************************************************************************
 * @file     dshot600.c
 * @brief    AT32F435/437 DShot600 四路输出
 **************************************************************************
 * Copyright (c) 2025, Artery Technology
 **************************************************************************
 */
#include "dshot600.h"
#include "at32f435_437.h"
#include "at32f435_437_crm.h"
#include "at32f435_437_dma.h"
#include "at32f435_437_wk_config.h"
#include <rtthread.h>

/* Private variables ---------------------------------------------------------*/
// DMA缓冲区（4通道独立缓冲区）
static uint16_t dshot_dma_buffer[DSHOT_CHANNEL_MAX][DSHOT_BITBANG_DMA_BUFFER_SIZE] = {0};

static dma_channel_type *const channels[DSHOT_CHANNEL_MAX] = {
    DSHOT_DMA_CHANNEL_1, DSHOT_DMA_CHANNEL_2, DSHOT_DMA_CHANNEL_3, DSHOT_DMA_CHANNEL_4
};
static volatile uint32_t *const outputs[DSHOT_CHANNEL_MAX] = {
    DSHOT_TMR3_CH1_CCR, DSHOT_TMR3_CH2_CCR, DSHOT_TMR4_CH1_CCR, DSHOT_TMR4_CH2_CCR
};
#define COMPLETE_MASK (DMA1_FDT3_FLAG | DMA1_FDT4_FLAG | DMA1_FDT5_FLAG | DMA1_FDT6_FLAG)
#define ERROR_MASK (DMA1_DTERR3_FLAG | DMA1_DTERR4_FLAG | DMA1_DTERR5_FLAG | DMA1_DTERR6_FLAG)
#define CLEAR_MASK (DMA1_GL3_FLAG | DMA1_GL4_FLAG | DMA1_GL5_FLAG | DMA1_GL6_FLAG)

static bool in_flight;
static bool prepared;

// 计算DShot数据包校验和（对12位数据计算4位校验和）
static uint8_t dshot600_calc_checksum(uint16_t packet)
{
    uint8_t  checksum = 0;
    uint16_t temp     = packet;
    for (uint8_t i = 0; i < 3; i++)
    {
        checksum ^= temp & 0x0F;
        temp >>= 4;
    }
    return checksum & 0x0F;
}

/**
 * @brief  构建DShot数据包（含校验和）
 * @param  value: 油门值(48-2047)或命令值(0-47)
 * @param  telemetry: 是否请求遥测
 * @retval 完整数据包（16bit）
 */
static uint16_t dshot600_compose_packet(uint16_t value, uint8_t telemetry)
{
    uint16_t packet_value;

    // 检查是命令还是油门值
    if (value <= DSHOT_THROTTLE_MAX_CMD)
    {
        // 命令模式：值0-47直接使用
        packet_value = value;
    }
    else
    {
        // 油门模式：限制在有效范围内
        if (value < DSHOT_THROTTLE_MIN)
            packet_value = DSHOT_THROTTLE_MIN;
        else if (value > DSHOT_THROTTLE_MAX)
            packet_value = DSHOT_THROTTLE_MAX;
        else
            packet_value = value;
    }

    // 构建基础数据包（11bit值 + 1bit遥测）
    uint16_t packet = (packet_value << 1) | (telemetry ? 1 : 0);
    // 添加4bit校验和
    uint8_t checksum = dshot600_calc_checksum(packet);

    packet = (packet << 4) | checksum;

    return packet;
}

/**
 * @brief  填充DMA缓冲区（单通道）
 * @param  dma_buf: DMA缓冲区指针
 * @param  packet: DShot数据包
 * @retval 无
 *
 * 根据betaflight实现，添加帧间隔位以避免CRC错误：
 * - 填充16位DShot数据
 * - 添加1位间隔位保持线路在空闲状态（低电平）
 * - 确保ESC能正确采样最后的bit
 */
static void dshot600_fill_dma_buffer(uint16_t *dma_buf, uint16_t packet)
{
    // 按位填充16位DShot数据（MSB先行）
    for (uint8_t i = 0; i < DSHOT_PACKET_LENGTH; i++)
    {
        if (packet & (0x8000 >> i))
        {
            dma_buf[i] = DSHOT600_BIT_1_CCR; // 逻辑1
        }
        else
        {
            dma_buf[i] = DSHOT600_BIT_0_CCR; // 逻辑0
        }
    }
    dma_buf[DSHOT_PACKET_LENGTH] = 0;
}

/* Only the control worker stages frames. No ISR rewrites compare values.
 * Normal frame time is 17 / 600 kHz = 28.33 us. The bounded wait is only
 * needed when a stop follows a recent send, or a DMA channel has stalled. */
static bool finish_previous(void)
{
    bool ok = true;
    if (in_flight)
    {
        const uint32_t start = DWT->CYCCNT;
        unsigned spins = 12000U;
        for (;;)
        {
            const uint32_t flags = DMA1->sts;
            if (flags & ERROR_MASK)
            {
                ok = false;
                break;
            }
            if ((flags & COMPLETE_MASK) == COMPLETE_MASK)
                break;
            if (!--spins || (uint32_t)(DWT->CYCCNT - start) >= SystemCoreClock / 25000U)
            {
                ok = false;
                break;
            }
        }
    }
    for (unsigned i = 0; i < DSHOT_CHANNEL_MAX; ++i)
    {
        dma_channel_enable(channels[i], FALSE);
        if (channels[i]->ctrl_bit.chen || (in_flight && dma_data_number_get(channels[i])))
            ok = false;
    }
    in_flight = false;
    dma_flag_clear(CLEAR_MASK);
    if (!ok)
        for (unsigned i = 0; i < DSHOT_CHANNEL_MAX; ++i)
            *outputs[i] = 0;
    return ok;
}

bool dshot600_prepare(const uint16_t values[DSHOT_CHANNEL_MAX])
{
    prepared = false;
    if (!finish_previous())
        return false;
    for (unsigned i = 0; i < DSHOT_CHANNEL_MAX; ++i)
    {
        uint16_t value = values[i];
        if ((value && value < DSHOT_THROTTLE_MIN) || value > DSHOT_THROTTLE_MAX)
            return false;
        dshot600_fill_dma_buffer(dshot_dma_buffer[i], dshot600_compose_packet(value, 0));
        wk_dma_channel_config(channels[i], (uint32_t)outputs[i],
                              (uint32_t)dshot_dma_buffer[i], DSHOT_BITBANG_DMA_BUFFER_SIZE);
    }
    __DMB();
    prepared = true;
    return true;
}

/* Called inside the short, final deadline check. No encoding or waits here. */
void dshot600_commit(void)
{
    if (!prepared)
        return;
    prepared = false;
    in_flight = true;
    for (unsigned i = 0; i < DSHOT_CHANNEL_MAX; ++i)
        dma_channel_enable(channels[i], TRUE);
}

bool dshot600_init(void)
{
    crm_periph_clock_enable(CRM_TMR3_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_TMR4_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_DMA1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);

    /* Completion is checked in the next batch, not in 4 interrupts per frame. */
    nvic_irq_disable(DMA1_Channel3_IRQn);
    nvic_irq_disable(DMA1_Channel4_IRQn);
    nvic_irq_disable(DMA1_Channel5_IRQn);
    nvic_irq_disable(DMA1_Channel6_IRQn);
    rt_thread_mdelay(100);
    wk_dma1_channel3_init();
    wk_dma1_channel4_init();
    wk_dma1_channel5_init();
    wk_dma1_channel6_init();
    for (unsigned i = 0; i < DSHOT_CHANNEL_MAX; ++i)
        dma_interrupt_enable(channels[i], DMA_FDT_INT, FALSE);
    in_flight = false;
    const uint16_t zero[DSHOT_CHANNEL_MAX] = {0};
    if (!dshot600_prepare(zero))
        return false;
    dshot600_commit();
    wk_tmr3_init();
    wk_tmr4_init();
    rt_thread_mdelay(5);
    return finish_previous();
}
