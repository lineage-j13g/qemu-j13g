/*
 * Simple I2C register-file slaves for the j13g's sensor/charger/MUIC chips.
 *
 * Byte mode (default): first written byte selects the register, further
 * written bytes store with auto-increment, reads return from the selected
 * register with auto-increment (K2HH accelerometer, SM5701 charger, SM5504
 * MUIC).  Word mode ("word=on"): SMBus word registers, the command byte
 * selects a 16-bit little-endian register (CM36672P proximity sensor).
 *
 * "init" presets registers: "reg=val,reg=val" (hex), e.g. the K2HH
 * WHO_AM_I and a resting 1 g on Z, or the MUIC's chip ID.  Registers the
 * guest writes read back what was written; nothing else is modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/irq.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "hw/arm/sc8830.h"

OBJECT_DECLARE_SIMPLE_TYPE(J13gI2cRegsState, J13G_I2C_REGS)

struct J13gI2cRegsState {
    I2CSlave parent_obj;
    uint8_t regs[512];      /* byte mode uses 256, word mode 256 x 2 */
    uint8_t initial[512];
    uint16_t ptr;           /* byte index into regs */
    bool have_ptr;          /* first byte of this write selected ptr */
    bool word;
    char *init;
    uint8_t int_reg;            /* reading it clears the interrupt */
    uint8_t off_reg, off_mask;  /* bits that read 0 while "off" is high */
    bool off;
    qemu_irq irq;               /* low after a poke, until int_reg is read */
};

static unsigned j13g_i2c_regs_span(J13gI2cRegsState *s)
{
    return s->word ? 512 : 256;
}

static int j13g_i2c_regs_event(I2CSlave *i2c, enum i2c_event event)
{
    J13gI2cRegsState *s = J13G_I2C_REGS(i2c);

    if (event == I2C_START_SEND) {
        s->have_ptr = false;
    }
    return 0;
}

static int j13g_i2c_regs_send(I2CSlave *i2c, uint8_t data)
{
    J13gI2cRegsState *s = J13G_I2C_REGS(i2c);

    if (!s->have_ptr) {
        s->ptr = s->word ? data * 2 : data;
        s->have_ptr = true;
        return 0;
    }
    s->regs[s->ptr] = data;
    s->ptr = (s->ptr + 1) % j13g_i2c_regs_span(s);
    return 0;
}

static uint8_t j13g_i2c_regs_recv(I2CSlave *i2c)
{
    J13gI2cRegsState *s = J13G_I2C_REGS(i2c);
    uint8_t v = s->regs[s->ptr];

    if (s->ptr == s->int_reg) {
        qemu_irq_raise(s->irq);
    }
    if (s->off && s->ptr == s->off_reg) {
        v &= ~s->off_mask;
    }

    s->ptr = (s->ptr + 1) % j13g_i2c_regs_span(s);
    return v;
}

static void j13g_i2c_regs_reset(DeviceState *dev)
{
    J13gI2cRegsState *s = J13G_I2C_REGS(dev);

    memcpy(s->regs, s->initial, sizeof(s->regs));
    s->ptr = 0;
    s->have_ptr = false;
}

static void j13g_i2c_regs_realize(DeviceState *dev, Error **errp)
{
    J13gI2cRegsState *s = J13G_I2C_REGS(dev);
    g_auto(GStrv) items = NULL;

    memset(s->initial, 0, sizeof(s->initial));
    if (!s->init || !*s->init) {
        return;
    }
    items = g_strsplit(s->init, ",", -1);
    for (int i = 0; items[i]; i++) {
        unsigned long reg, val;
        const char *eq;

        if (qemu_strtoul(items[i], &eq, 16, &reg) || *eq != '=' ||
            qemu_strtoul(eq + 1, NULL, 16, &val) || reg > 0xff) {
            error_setg(errp, "j13g-i2c-regs: bad init item '%s'", items[i]);
            return;
        }
        if (s->word) {
            s->initial[reg * 2] = val;
            s->initial[reg * 2 + 1] = val >> 8;
        } else {
            s->initial[reg] = val;
        }
    }
}

static void j13g_i2c_regs_off(void *opaque, int n, int level)
{
    J13G_I2C_REGS(opaque)->off = level;
}

uint8_t j13g_i2c_regs_peek(Object *obj, uint8_t reg)
{
    return J13G_I2C_REGS(obj)->regs[reg];
}

/* "poke": 0xRRVV sets register RR to VV, for tests */
static void j13g_i2c_regs_poke(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    uint16_t val;

    if (visit_type_uint16(v, name, &val, errp)) {
        J13G_I2C_REGS(obj)->regs[val >> 8] = val;
        qemu_irq_lower(J13G_I2C_REGS(obj)->irq);
    }
}

/* "poke-quiet": the same without an interrupt */
static void j13g_i2c_regs_poke_quiet(Object *obj, Visitor *v, const char *name,
                                     void *opaque, Error **errp)
{
    uint16_t val;

    if (visit_type_uint16(v, name, &val, errp)) {
        J13G_I2C_REGS(obj)->regs[val >> 8] = val;
    }
}

static void j13g_i2c_regs_init(Object *obj)
{
    qdev_init_gpio_in_named(DEVICE(obj), j13g_i2c_regs_off, "off", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &J13G_I2C_REGS(obj)->irq, "int", 1);
    object_property_add(obj, "poke", "uint16", NULL, j13g_i2c_regs_poke,
                        NULL, NULL);
    object_property_add(obj, "poke-quiet", "uint16", NULL,
                        j13g_i2c_regs_poke_quiet, NULL, NULL);
}

static Property j13g_i2c_regs_props[] = {
    DEFINE_PROP_BOOL("word", J13gI2cRegsState, word, false),
    DEFINE_PROP_STRING("init", J13gI2cRegsState, init),
    DEFINE_PROP_UINT8("int-reg", J13gI2cRegsState, int_reg, 0),
    DEFINE_PROP_UINT8("off-reg", J13gI2cRegsState, off_reg, 0),
    DEFINE_PROP_UINT8("off-mask", J13gI2cRegsState, off_mask, 0),
    DEFINE_PROP_END_OF_LIST(),
};

static const VMStateDescription vmstate_j13g_i2c_regs = {
    .name = TYPE_J13G_I2C_REGS,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, J13gI2cRegsState),
        VMSTATE_UINT8_ARRAY(regs, J13gI2cRegsState, 512),
        VMSTATE_UINT16(ptr, J13gI2cRegsState),
        VMSTATE_BOOL(have_ptr, J13gI2cRegsState),
        VMSTATE_END_OF_LIST()
    }
};

static void j13g_i2c_regs_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    dc->realize = j13g_i2c_regs_realize;
    device_class_set_legacy_reset(dc, j13g_i2c_regs_reset);
    device_class_set_props(dc, j13g_i2c_regs_props);
    dc->vmsd = &vmstate_j13g_i2c_regs;
    dc->desc = "j13g I2C register-file slave (sensors, charger, MUIC)";
    k->event = j13g_i2c_regs_event;
    k->send = j13g_i2c_regs_send;
    k->recv = j13g_i2c_regs_recv;
}

static const TypeInfo j13g_i2c_regs_info = {
    .name = TYPE_J13G_I2C_REGS,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(J13gI2cRegsState),
    .instance_init = j13g_i2c_regs_init,
    .class_init = j13g_i2c_regs_class_init,
};

static void j13g_i2c_regs_register_types(void)
{
    type_register_static(&j13g_i2c_regs_info);
}

type_init(j13g_i2c_regs_register_types)
