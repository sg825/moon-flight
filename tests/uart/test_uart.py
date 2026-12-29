"""Exercise AT32 USART/DMA interrupt logic with register stubs under MSVC."""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess

root = Path(__file__).resolve().parents[2]
source = (root / "libraries/rt_drivers/drv_usart.c").read_text(encoding="utf-8")
def part(start, end):
    a = source.index(start)
    return source[a:source.index(end, a)]

test = r"""
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <assert.h>
#define RT_NULL NULL
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_ASSERT assert
#define RT_SERIAL_USING_DMA 1
#define RT_SERIAL_EVENT_RX_IND 1
#define RT_SERIAL_EVENT_RX_DMADONE 2
#define DMA_HDT_FLAG 4u
#define DMA_FDT_FLAG 2u
#define RESET 0
#define USART_IDLEF_FLAG 1
#define USART_RDBF_FLAG 2
#define USART_ROERR_FLAG 4
#define USART_PERR_FLAG 8
#define USART_FERR_FLAG 16
#define USART_NERR_FLAG 32
#define USART_CTSCF_FLAG 64
#define USART_BFF_FLAG 128
#define rt_container_of(p,t,f) ((t *)((char *)(p)-offsetof(t,f)))
typedef size_t rt_size_t;
typedef uintptr_t rt_ubase_t;
typedef uint32_t rt_uint32_t;
typedef int rt_bool_t;
typedef struct {unsigned sts, clr;} dma_type;
typedef struct {unsigned flags, enabled;} usart_type;
struct dma_config {void *dma_channel; dma_type *dma_x; int channel_index, dma_done;};
struct rt_serial_device {struct {unsigned bufsz;} config; void *serial_rx;};
struct at32_uart {usart_type *uart_x; struct dma_config *dma_rx; size_t last_index; struct rt_serial_device serial;};
static unsigned remaining, received, interrupt_rx;
#define USART_TDBE_FLAG 256
#define USART_TDC_FLAG 512
#define SystemCoreClock 288000000U
static struct { uint32_t CYCCNT; } mock_time;
#define DWT (&mock_time)
typedef int rt_base_t;
static int masked, tx_count, tx_byte;
static int rt_hw_interrupt_disable(void) { assert(!masked); masked=1; return 0; }
static void rt_hw_interrupt_enable(int key) { assert(!key && masked); masked=0; }
static void usart_data_transmit(usart_type *u, uint8_t ch) {
    assert(masked && (u->flags & USART_TDBE_FLAG));
    ++tx_count; tx_byte=ch;
}
static int usart_interrupt_flag_get(usart_type *u, int f) { return u->flags & u->enabled & f; }
static int usart_flag_get(usart_type *u, int f) { return u->flags & f; }
static void usart_flag_clear(usart_type *u, int f) { u->flags &= ~f; }
static int usart_data_receive(usart_type *u) { u->flags=0; return 0; }
static unsigned dma_data_number_get(void *ch) { return remaining; }
static void rt_hw_serial_isr(struct rt_serial_device *s, unsigned evt) {
    if (evt == RT_SERIAL_EVENT_RX_IND) {interrupt_rx++;return;}
    assert((evt&255)==RT_SERIAL_EVENT_RX_DMADONE && (evt>>8)<=s->config.bufsz);
    received+=evt>>8;
}
"""
test += part("static int at32_putc(", "static int at32_getc(")
test += part("static void _dma_base_channel_check(", "#endif")
test += part("static rt_size_t uart_rx_delta(", "void dma_tx_isr(")
test += part("static void usart_isr(", "#ifdef BSP_USING_UART1")
test += r"""
int main(void) {
    struct dma_config dma={0};
    _dma_base_channel_check(NULL);
    _dma_base_channel_check(&dma);
    dma.dma_channel=(void *)(uintptr_t)0x40026080u;
    _dma_base_channel_check(&dma);
    assert((uintptr_t)dma.dma_x==0x40026000u && dma.channel_index==7 && dma.dma_done);
    puts("PASS disabled DMA, RX-only channel 7");
    usart_type u={USART_IDLEF_FLAG, USART_RDBF_FLAG};
    struct at32_uart dev={&u,NULL,0,{{512},&u}};
    assert(at32_putc(&dev.serial,'A') < 0 && tx_count == 0 && !masked);
    u.flags=USART_TDBE_FLAG;
    assert(at32_putc(&dev.serial,'B') < 0 && tx_count == 1 && !masked);
    u.flags|=USART_TDC_FLAG;
    assert(at32_putc(&dev.serial,(char)0xff) == 1 && tx_count == 2 && tx_byte == 255 && !masked);
    puts("PASS bounded TX before/after write when DWT stalls, IRQ state restored");
    u.flags=USART_IDLEF_FLAG;
    usart_isr(&dev.serial);
    u.flags=USART_RDBF_FLAG;
    usart_isr(&dev.serial);
    assert(interrupt_rx==1 && !received);
    puts("PASS interrupt-only port ignores stale IDLE");
    dma_type hw={0}; dma.dma_x=&hw; dev.dma_rx=&dma;
    u.flags=USART_IDLEF_FLAG | USART_RDBF_FLAG; u.enabled=USART_IDLEF_FLAG;
    remaining=512-26; usart_isr(&dev.serial);
    assert(received==26 && interrupt_rx==1);
    remaining=256; hw.sts=DMA_HDT_FLAG<<24; dma_rx_isr(&dev.serial);
    assert(received==256 && hw.clr==hw.sts);
    hw.sts=0; u.flags=USART_IDLEF_FLAG; usart_isr(&dev.serial);
    assert(received==256);
    remaining=6; u.flags=USART_IDLEF_FLAG; usart_isr(&dev.serial);
    remaining=509; hw.sts=DMA_FDT_FLAG<<24; dma_rx_isr(&dev.serial);
    assert(received==515 && dev.last_index==3);
    hw.sts=0; u.flags=USART_IDLEF_FLAG; usart_isr(&dev.serial);
    assert(received==515);
    puts("PASS IDLE, half-transfer, delayed wrap, duplicate notification");
    remaining=0; hw.sts=DMA_FDT_FLAG<<24; dma_rx_isr(&dev.serial);
    assert(received==1024 && dev.last_index==0);
    remaining=512; hw.sts=0; u.flags=USART_IDLEF_FLAG; usart_isr(&dev.serial);
    assert(received==1024);
    hw.sts=(DMA_FDT_FLAG|DMA_HDT_FLAG)<<24; dma_rx_isr(&dev.serial);
    assert(received==1536);
    puts("PASS zero counter, circular reload and coalesced full buffer");
    return 0;
}
"""
with TemporaryDirectory(prefix="moon-uart-") as tmp:
    Path(tmp, "uart.c").write_text(test, encoding="utf-8")
    subprocess.run(["cl", "/nologo", "/utf-8", "/std:c11", "/O2", "uart.c"], cwd=tmp, check=True)
    subprocess.run([str(Path(tmp, "uart.exe"))], cwd=tmp, check=True)
