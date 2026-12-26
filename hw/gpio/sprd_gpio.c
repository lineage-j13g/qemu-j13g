/*
 * Spreadtrum SC8830 digital GPIO controller ("sprd,d-gpio-gpio").
 *
 * Follows drivers/gpio/gpio-eic.c (j13g kernel): 256 pins in 16 groups of
 * 16, one 0x80-byte register bank per group:
 *   0x00 DATA  0x04 DMSK  0x08 DIR  0x0c IS  0x10 IBE  0x14 IEV  0x18 IE
 *   0x1c RIS   0x20 MIS   0x24 IC (write 1 to clear)    0x28 INEN
 * One combined interrupt line goes to the GIC.
 *
 * Pin model: an output pin (DIR=1) drives DATA; an input pin floats high
 * (the board pulls the lines we care about up), and whatever is connected
 * to the pin's GPIO input can pull it low.  The effective level goes out on
 * the pin's GPIO output, so a bit-banged I2C bus (i2c-gpio switches SDA/SCL
 * between "input" and "output low") works by wiring both directions.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "hw/arm/sc8830.h"

#define SPRD_GPIO_GROUPS    16
#define SPRD_GPIO_PINS      (SPRD_GPIO_GROUPS * 16)
#define SPRD_GPIO_STRIDE    0x80

enum {
    R_DATA = 0x00, R_DMSK = 0x04, R_DIR = 0x08, R_IS = 0x0c, R_IBE = 0x10,
    R_IEV = 0x14, R_IE = 0x18, R_RIS = 0x1c, R_MIS = 0x20, R_IC = 0x24,
    R_INEN = 0x28,
};

OBJECT_DECLARE_SIMPLE_TYPE(SprdGpioState, SPRD_GPIO)

typedef struct SprdGpioGroup {
    uint16_t data, dmsk, dir, is, ibe, iev, ie, ris, inen;
    uint16_t ext;       /* external drive: 1 = released/high, 0 = pulled low */
    uint16_t level;     /* last effective pin level */
    uint16_t drive;     /* last level the SoC itself drives (to out[]) */
} SprdGpioGroup;

struct SprdGpioState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq out[SPRD_GPIO_PINS];
    SprdGpioGroup g[SPRD_GPIO_GROUPS];
    uint32_t boot_high;         /* output pin left high at reset */
};

/* what the SoC drives: DATA on outputs, released (high) on inputs */
static uint16_t sprd_gpio_drive(SprdGpioGroup *g)
{
    return (g->dir & g->data) | ~g->dir;
}

/* the wire: an external device can still hold the line low */
static uint16_t sprd_gpio_level(SprdGpioGroup *g)
{
    return sprd_gpio_drive(g) & g->ext;
}

static void sprd_gpio_update_irq(SprdGpioState *s)
{
    bool pending = false;

    for (int i = 0; i < SPRD_GPIO_GROUPS; i++) {
        pending |= (s->g[i].ris & s->g[i].ie) != 0;
    }
    qemu_set_irq(s->irq, pending);
}

/* Recompute pin levels of group @n, latch edges/levels, drive outputs. */
static void sprd_gpio_update(SprdGpioState *s, int n)
{
    SprdGpioGroup *g = &s->g[n];
    uint16_t old = g->level, now = sprd_gpio_level(g);
    uint16_t changed = old ^ now;
    uint16_t rise = changed & now, fall = changed & ~now;
    uint16_t edge = g->ibe ? (g->ibe & changed) : 0;

    edge |= ~g->ibe & ((g->iev & rise) | (~g->iev & fall));
    g->ris |= edge & ~g->is;
    /* level-sensitive pins: RIS follows the level while it matches IEV */
    g->ris = (g->ris & ~g->is) | (g->is & ~(now ^ g->iev));
    g->level = now;

    /*
     * out[] carries only the SoC's own drive, so a bit-banged I2C slave
     * doesn't see its own ACK reflected back as master activity.
     */
    uint16_t drive = sprd_gpio_drive(g), dchg = drive ^ g->drive;

    g->drive = drive;
    for (int b = 0; b < 16; b++) {
        if (dchg & (1u << b)) {
            qemu_set_irq(s->out[n * 16 + b], (drive >> b) & 1);
        }
    }
    sprd_gpio_update_irq(s);
}

static void sprd_gpio_set_input(void *opaque, int pin, int level)
{
    SprdGpioState *s = opaque;
    SprdGpioGroup *g = &s->g[pin / 16];
    uint16_t bit = 1u << (pin % 16);

    g->ext = level ? (g->ext | bit) : (g->ext & ~bit);
    sprd_gpio_update(s, pin / 16);
}

static uint64_t sprd_gpio_read(void *opaque, hwaddr off, unsigned size)
{
    SprdGpioState *s = opaque;
    unsigned n = off / SPRD_GPIO_STRIDE;
    SprdGpioGroup *g;

    if (n >= SPRD_GPIO_GROUPS) {
        return 0;
    }
    g = &s->g[n];
    switch (off % SPRD_GPIO_STRIDE) {
    case R_DATA:
        /*
         * The driver read-modify-writes DATA, so outputs read back the
         * latch; inputs read the pin.
         */
        return ((g->dir & g->data) | (~g->dir & g->level)) & 0xffff;
    case R_DMSK: return g->dmsk;
    case R_DIR:  return g->dir;
    case R_IS:   return g->is;
    case R_IBE:  return g->ibe;
    case R_IEV:  return g->iev;
    case R_IE:   return g->ie;
    case R_RIS:  return g->ris;
    case R_MIS:  return g->ris & g->ie;
    case R_INEN: return g->inen;
    default:     return 0;
    }
}

static void sprd_gpio_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    SprdGpioState *s = opaque;
    unsigned n = off / SPRD_GPIO_STRIDE;
    SprdGpioGroup *g;

    if (n >= SPRD_GPIO_GROUPS) {
        return;
    }
    g = &s->g[n];
    val &= 0xffff;
    switch (off % SPRD_GPIO_STRIDE) {
    case R_DATA: g->data = val; break;
    case R_DMSK: g->dmsk = val; break;
    case R_DIR:  g->dir = val;  break;
    case R_IS:   g->is = val;   break;
    case R_IBE:  g->ibe = val;  break;
    case R_IEV:  g->iev = val;  break;
    case R_IE:   g->ie = val;   break;
    case R_IC:   g->ris &= ~val; break;
    case R_INEN: g->inen = val; break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "sprd-gpio: bad write @0x%"
                      HWADDR_PRIx "\n", off);
        return;
    }
    sprd_gpio_update(s, n);
}

static const MemoryRegionOps sprd_gpio_ops = {
    .read = sprd_gpio_read,
    .write = sprd_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void sprd_gpio_reset(DeviceState *dev)
{
    SprdGpioState *s = SPRD_GPIO(dev);

    for (int i = 0; i < SPRD_GPIO_GROUPS; i++) {
        uint16_t ext = s->g[i].ext;

        memset(&s->g[i], 0, sizeof(s->g[i]));
        s->g[i].ext = ext;
        if (s->boot_high / 16 == i) {   /* the boot loader drives it high */
            s->g[i].data = s->g[i].dir = s->g[i].dmsk =
                1u << (s->boot_high % 16);
        }
        s->g[i].level = sprd_gpio_level(&s->g[i]);
        s->g[i].drive = sprd_gpio_drive(&s->g[i]);
    }
    sprd_gpio_update_irq(s);
}

static void sprd_gpio_init(Object *obj)
{
    SprdGpioState *s = SPRD_GPIO(obj);
    DeviceState *dev = DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &sprd_gpio_ops, s, TYPE_SPRD_GPIO,
                          SPRD_GPIO_GROUPS * SPRD_GPIO_STRIDE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in(dev, sprd_gpio_set_input, SPRD_GPIO_PINS);
    qdev_init_gpio_out(dev, s->out, SPRD_GPIO_PINS);
    for (int i = 0; i < SPRD_GPIO_GROUPS; i++) {
        s->g[i].ext = 0xffff;       /* nothing pulls the pins low */
    }
}

static const VMStateDescription vmstate_sprd_gpio_group = {
    .name = "sprd-gpio-group",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(data, SprdGpioGroup),
        VMSTATE_UINT16(dmsk, SprdGpioGroup),
        VMSTATE_UINT16(dir, SprdGpioGroup),
        VMSTATE_UINT16(is, SprdGpioGroup),
        VMSTATE_UINT16(ibe, SprdGpioGroup),
        VMSTATE_UINT16(iev, SprdGpioGroup),
        VMSTATE_UINT16(ie, SprdGpioGroup),
        VMSTATE_UINT16(ris, SprdGpioGroup),
        VMSTATE_UINT16(inen, SprdGpioGroup),
        VMSTATE_UINT16(ext, SprdGpioGroup),
        VMSTATE_UINT16(level, SprdGpioGroup),
        VMSTATE_UINT16(drive, SprdGpioGroup),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_sprd_gpio = {
    .name = TYPE_SPRD_GPIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(g, SprdGpioState, SPRD_GPIO_GROUPS, 1,
                             vmstate_sprd_gpio_group, SprdGpioGroup),
        VMSTATE_END_OF_LIST()
    }
};

static Property sprd_gpio_props[] = {
    DEFINE_PROP_UINT32("boot-high", SprdGpioState, boot_high, UINT32_MAX),
    DEFINE_PROP_END_OF_LIST(),
};

static void sprd_gpio_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, sprd_gpio_reset);
    dc->vmsd = &vmstate_sprd_gpio;
    device_class_set_props(dc, sprd_gpio_props);
    dc->desc = "Spreadtrum SC8830 GPIO controller";
}

static const TypeInfo sprd_gpio_info = {
    .name = TYPE_SPRD_GPIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdGpioState),
    .instance_init = sprd_gpio_init,
    .class_init = sprd_gpio_class_init,
};

static void sprd_gpio_register_types(void)
{
    type_register_static(&sprd_gpio_info);
}

type_init(sprd_gpio_register_types)
