/*
 * Spreadtrum SC8830 UART (as driven by drivers/tty/serial/serial_sprd_dt.c)
 *
 * Register map (32-bit):
 *   0x00 TXD     write a byte
 *   0x04 RXD     read a byte
 *   0x08 STS0    raw interrupt / line status
 *   0x0C STS1    [7:0] RX FIFO count, [15:8] TX FIFO count
 *   0x10 IEN     interrupt enable
 *   0x14 ICLR    interrupt clear (write 1s)
 *   0x18 CTL0..0x20 CTL2, 0x24 CLKD0, 0x28 CLKD1  (stored, ignored)
 *   0x2C STS2    masked interrupt status (raw & IEN)
 * Interrupt bits: 0 RX FIFO full (>= watermark), 1 TX FIFO empty,
 * 13 RX timeout, 15 TX over (shift register empty).  Transmission is instantaneous, so the TX FIFO is always
 * empty and TX count always reads 0.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "chardev/char-fe.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "hw/arm/sc8830.h"

OBJECT_DECLARE_SIMPLE_TYPE(SprdUartState, SPRD_UART)

#define RX_FIFO_SIZE    128

#define R_TXD   0x00
#define R_RXD   0x04
#define R_STS0  0x08
#define R_STS1  0x0c
#define R_IEN   0x10
#define R_ICLR  0x14
#define R_CTL0  0x18
#define R_CTL1  0x1c
#define R_CTL2  0x20
#define R_CLKD0 0x24
#define R_CLKD1 0x28
#define R_STS2  0x2c

#define INT_RX_FULL     (1 << 0)
#define INT_TX_EMPTY    (1 << 1)
#define INT_RX_TIMEOUT  (1 << 13)
#define STS_TX_OVER     (1 << 15)   /* polled by Linux's earlycon */

struct SprdUartState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    CharBackend chr;
    qemu_irq irq;

    uint8_t rx_fifo[RX_FIFO_SIZE];
    uint32_t rx_head;
    uint32_t rx_count;
    uint32_t ien;
    uint32_t ctl[3];
    uint32_t clkd[2];
};

static uint32_t sprd_uart_raw(SprdUartState *s)
{
    uint32_t raw = INT_TX_EMPTY | STS_TX_OVER;
    /* CTL2[6:0] is the RX FIFO watermark; treat 0 as 1 */
    uint32_t wm = s->ctl[2] & 0x7f;

    if (wm == 0) {
        wm = 1;
    }
    if (s->rx_count >= wm) {
        raw |= INT_RX_FULL;
    }
    if (s->rx_count) {
        raw |= INT_RX_TIMEOUT;   /* behaves like an idle-line timeout */
    }
    return raw;
}

static void sprd_uart_update(SprdUartState *s)
{
    qemu_set_irq(s->irq, (sprd_uart_raw(s) & s->ien) != 0);
}

static uint64_t sprd_uart_read(void *opaque, hwaddr off, unsigned size)
{
    SprdUartState *s = opaque;
    uint32_t v = 0;

    switch (off) {
    case R_RXD:
        if (s->rx_count) {
            v = s->rx_fifo[s->rx_head];
            s->rx_head = (s->rx_head + 1) % RX_FIFO_SIZE;
            s->rx_count--;
            qemu_chr_fe_accept_input(&s->chr);
        }
        sprd_uart_update(s);
        break;
    case R_STS0:
        v = sprd_uart_raw(s);
        break;
    case R_STS1:
        v = s->rx_count & 0xff;          /* TX count [15:8] always 0 */
        break;
    case R_IEN:
        v = s->ien;
        break;
    case R_CTL0: case R_CTL1: case R_CTL2:
        v = s->ctl[(off - R_CTL0) / 4];
        break;
    case R_CLKD0: case R_CLKD1:
        v = s->clkd[(off - R_CLKD0) / 4];
        break;
    case R_STS2:
        v = sprd_uart_raw(s) & s->ien;
        break;
    default:
        break;
    }
    return v;
}

static void sprd_uart_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    SprdUartState *s = opaque;
    uint8_t ch;

    switch (off) {
    case R_TXD:
        ch = val;
        qemu_chr_fe_write_all(&s->chr, &ch, 1);
        break;
    case R_IEN:
        s->ien = val;
        break;
    case R_ICLR:
        break;                      /* status is level-derived */
    case R_CTL0: case R_CTL1: case R_CTL2:
        s->ctl[(off - R_CTL0) / 4] = val;
        break;
    case R_CLKD0: case R_CLKD1:
        s->clkd[(off - R_CLKD0) / 4] = val;
        break;
    default:
        break;
    }
    sprd_uart_update(s);
}

static const MemoryRegionOps sprd_uart_ops = {
    .read = sprd_uart_read,
    .write = sprd_uart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static int sprd_uart_can_receive(void *opaque)
{
    SprdUartState *s = opaque;
    return RX_FIFO_SIZE - s->rx_count;
}

static void sprd_uart_receive(void *opaque, const uint8_t *buf, int size)
{
    SprdUartState *s = opaque;

    for (int i = 0; i < size && s->rx_count < RX_FIFO_SIZE; i++) {
        s->rx_fifo[(s->rx_head + s->rx_count) % RX_FIFO_SIZE] = buf[i];
        s->rx_count++;
    }
    sprd_uart_update(s);
}

static void sprd_uart_reset(DeviceState *dev)
{
    SprdUartState *s = SPRD_UART(dev);

    s->rx_head = s->rx_count = 0;
    s->ien = 0;
    memset(s->ctl, 0, sizeof(s->ctl));
    memset(s->clkd, 0, sizeof(s->clkd));
    qemu_set_irq(s->irq, 0);
}

static void sprd_uart_realize(DeviceState *dev, Error **errp)
{
    SprdUartState *s = SPRD_UART(dev);

    qemu_chr_fe_set_handlers(&s->chr, sprd_uart_can_receive,
                             sprd_uart_receive, NULL, NULL, s, NULL, true);
}

static void sprd_uart_init(Object *obj)
{
    SprdUartState *s = SPRD_UART(obj);

    memory_region_init_io(&s->iomem, obj, &sprd_uart_ops, s,
                          TYPE_SPRD_UART, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    /* for a test that plays the other end of the line */
    object_property_add_uint32_ptr(obj, "divisor", &s->clkd[0],
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "ctl1", &s->ctl[1],
                                   OBJ_PROP_FLAG_READ);
}

static const VMStateDescription vmstate_sprd_uart = {
    .name = TYPE_SPRD_UART,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(rx_fifo, SprdUartState, RX_FIFO_SIZE),
        VMSTATE_UINT32(rx_head, SprdUartState),
        VMSTATE_UINT32(rx_count, SprdUartState),
        VMSTATE_UINT32(ien, SprdUartState),
        VMSTATE_UINT32_ARRAY(ctl, SprdUartState, 3),
        VMSTATE_UINT32_ARRAY(clkd, SprdUartState, 2),
        VMSTATE_END_OF_LIST()
    }
};

static Property sprd_uart_props[] = {
    DEFINE_PROP_CHR("chardev", SprdUartState, chr),
    DEFINE_PROP_END_OF_LIST(),
};

static void sprd_uart_class_init(ObjectClass *oc, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = sprd_uart_realize;
    device_class_set_legacy_reset(dc, sprd_uart_reset);
    dc->vmsd = &vmstate_sprd_uart;
    device_class_set_props(dc, sprd_uart_props);
}

static const TypeInfo sprd_uart_info = {
    .name = TYPE_SPRD_UART,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdUartState),
    .instance_init = sprd_uart_init,
    .class_init = sprd_uart_class_init,
};

static void sprd_uart_register(void)
{
    type_register_static(&sprd_uart_info);
}
type_init(sprd_uart_register)
