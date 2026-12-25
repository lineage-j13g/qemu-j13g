/*
 * Spreadtrum SC8830 I2C controller ("sprd,i2c").
 *
 * Follows drivers/i2c/busses/i2c-sprd.c (j13g kernel), which drives the
 * controller one byte at a time and polls:
 *   0x00 CTL   bit0 INT (command done), bit3 IE, bit4 EN, bit5/6 SCL/SDA
 *   0x04 CMD   write: bit0 INT_ACK (clear INT), bit1 TX_ACK, bit2 WRITE,
 *                     bit3 READ, bit4 STOP, bit5 START, [15:8] data
 *              read:  bit6 ACK (1 = no acknowledge), bit7 BUSY,
 *                     [15:8] last byte received
 *   0x08/0x0c CLKD0/1, 0x10 RST, 0x14 CMD_BUF, 0x18 CMD_BUF_CTL
 * Commands complete instantly: INT is set and, with IE, the IRQ raised.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/i2c/i2c.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "hw/arm/sc8830.h"

#define R_CTL       0x00
#define R_CMD       0x04
#define R_CLKD0     0x08
#define R_CLKD1     0x0c
#define R_RST       0x10
#define R_CMD_BUF   0x14
#define R_CMDBUF_CTL 0x18

#define CTL_INT     (1u << 0)
#define CTL_IE      (1u << 3)
#define CTL_EN      (1u << 4)
#define CTL_SCL     (1u << 5)
#define CTL_SDA     (1u << 6)

#define CMD_INT_ACK (1u << 0)
#define CMD_WRITE   (1u << 2)
#define CMD_READ    (1u << 3)
#define CMD_STOP    (1u << 4)
#define CMD_START   (1u << 5)
#define CMD_NACK    (1u << 6)

OBJECT_DECLARE_SIMPLE_TYPE(SprdI2cState, SPRD_I2C)

struct SprdI2cState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    I2CBus *bus;

    uint32_t ctl;
    uint32_t cmd;       /* readback: NACK bit and received data */
    uint32_t clkd0, clkd1, rst, cmd_buf, cmdbuf_ctl;
    bool active;        /* a transfer is open on the bus */
};

static void sprd_i2c_update_irq(SprdI2cState *s)
{
    qemu_set_irq(s->irq, (s->ctl & CTL_INT) && (s->ctl & CTL_IE));
}

static void sprd_i2c_exec(SprdI2cState *s, uint32_t val)
{
    uint8_t data = val >> 8;
    bool nack = false;

    if (val & CMD_START) {
        /* address byte: [7:1] address, bit0 read */
        nack = i2c_start_transfer(s->bus, data >> 1, data & 1) != 0;
        s->active = !nack;
    } else if (val & CMD_WRITE) {
        nack = !s->active || i2c_send(s->bus, data) != 0;
    } else if (val & CMD_READ) {
        data = s->active ? i2c_recv(s->bus) : 0xff;
        if (s->active && (val & CMD_STOP)) {
            i2c_nack(s->bus);
        }
    }

    if ((val & CMD_STOP) || nack) {
        if (s->active || nack) {
            i2c_end_transfer(s->bus);
        }
        s->active = false;
    }

    s->cmd = ((uint32_t)data << 8) | (nack ? CMD_NACK : 0);
    s->ctl |= CTL_INT;
    sprd_i2c_update_irq(s);
}

static uint64_t sprd_i2c_read(void *opaque, hwaddr off, unsigned size)
{
    SprdI2cState *s = opaque;

    switch (off) {
    case R_CTL:        return s->ctl | CTL_SCL | CTL_SDA;   /* lines idle high */
    case R_CMD:        return s->cmd;
    case R_CLKD0:      return s->clkd0;
    case R_CLKD1:      return s->clkd1;
    case R_RST:        return s->rst;
    case R_CMD_BUF:    return s->cmd_buf;
    case R_CMDBUF_CTL: return s->cmdbuf_ctl;
    default:
        return 0;
    }
}

static void sprd_i2c_write(void *opaque, hwaddr off, uint64_t val,
                           unsigned size)
{
    SprdI2cState *s = opaque;

    switch (off) {
    case R_CTL:
        /* INT is status, only cleared through CMD_INT_ACK */
        s->ctl = (s->ctl & CTL_INT) | (val & ~CTL_INT);
        if (!(s->ctl & CTL_EN) && s->active) {
            i2c_end_transfer(s->bus);
            s->active = false;
        }
        sprd_i2c_update_irq(s);
        break;
    case R_CMD:
        if (val & (CMD_START | CMD_WRITE | CMD_READ | CMD_STOP)) {
            sprd_i2c_exec(s, val);
        } else if (val & CMD_INT_ACK) {
            s->ctl &= ~CTL_INT;
            sprd_i2c_update_irq(s);
        }
        break;
    case R_CLKD0:      s->clkd0 = val; break;
    case R_CLKD1:      s->clkd1 = val; break;
    case R_RST:
        s->rst = val;
        if ((val & 1) && s->active) {
            i2c_end_transfer(s->bus);
            s->active = false;
        }
        break;
    case R_CMD_BUF:    s->cmd_buf = val; break;
    case R_CMDBUF_CTL: s->cmdbuf_ctl = val; break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "sprd-i2c: bad write @0x%" HWADDR_PRIx
                      "\n", off);
    }
}

static const MemoryRegionOps sprd_i2c_ops = {
    .read = sprd_i2c_read,
    .write = sprd_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void sprd_i2c_reset(DeviceState *dev)
{
    SprdI2cState *s = SPRD_I2C(dev);

    if (s->active) {
        i2c_end_transfer(s->bus);
    }
    s->active = false;
    s->ctl = s->cmd = 0;
    s->clkd0 = s->clkd1 = s->rst = s->cmd_buf = s->cmdbuf_ctl = 0;
    qemu_set_irq(s->irq, 0);
}

static void sprd_i2c_init(Object *obj)
{
    SprdI2cState *s = SPRD_I2C(obj);

    memory_region_init_io(&s->iomem, obj, &sprd_i2c_ops, s, TYPE_SPRD_I2C,
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->bus = i2c_init_bus(DEVICE(obj), "i2c");
}

static const VMStateDescription vmstate_sprd_i2c = {
    .name = TYPE_SPRD_I2C,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctl, SprdI2cState),
        VMSTATE_UINT32(cmd, SprdI2cState),
        VMSTATE_UINT32(clkd0, SprdI2cState),
        VMSTATE_UINT32(clkd1, SprdI2cState),
        VMSTATE_UINT32(rst, SprdI2cState),
        VMSTATE_UINT32(cmd_buf, SprdI2cState),
        VMSTATE_UINT32(cmdbuf_ctl, SprdI2cState),
        VMSTATE_BOOL(active, SprdI2cState),
        VMSTATE_END_OF_LIST()
    }
};

static void sprd_i2c_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, sprd_i2c_reset);
    dc->vmsd = &vmstate_sprd_i2c;
    dc->desc = "Spreadtrum SC8830 I2C controller";
}

static const TypeInfo sprd_i2c_info = {
    .name = TYPE_SPRD_I2C,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdI2cState),
    .instance_init = sprd_i2c_init,
    .class_init = sprd_i2c_class_init,
};

static void sprd_i2c_register_types(void)
{
    type_register_static(&sprd_i2c_info);
}

type_init(sprd_i2c_register_types)
