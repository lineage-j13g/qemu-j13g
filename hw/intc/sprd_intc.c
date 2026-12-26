/*
 * Spreadtrum SC8830 / SC7727S secondary interrupt controllers.
 *
 * INTC0..3 (one 32-bit bank per 32 GIC SPIs) and the AON interrupt mux sit
 * beside the GIC.  Per bank:
 *   0x00 masked status, 0x04 raw status, 0x08 enable (write 1 to set, reads
 *   back the enable mask), 0x0c disable (write 1 to clear),
 *   0x20/0x28/0x2c the same for FIQ.
 *
 * Every SPI of the machine passes through this device on its way to the
 * GIC.  By default lines are passed through whatever the enables say, which
 * is what the older kernels were tested with.  With "strict=on" a line only
 * reaches the GIC while its bank bit, and its AON mux bit if it has one, are
 * enabled.  That proves a kernel mirrors its GIC masks correctly.  Whether
 * the silicon gates delivery the same way is NOT known; treat strict mode as
 * a test of the driver, not as a statement about the hardware.
 *
 * The SPI to mux bit table is arch/arm/mach-sc/irq.c of the 3.10 kernel.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "hw/arm/sc8830.h"

OBJECT_DECLARE_SIMPLE_TYPE(SprdIntcState, SPRD_INTC)

#define NUM_SPI     128
#define NUM_BANKS   4
#define AON         NUM_BANKS       /* index of the AON mux in the arrays */

typedef struct SprdIntcWindow {
    struct SprdIntcState *s;
    unsigned idx;
    MemoryRegion iomem;
} SprdIntcWindow;

struct SprdIntcState {
    SysBusDevice parent_obj;
    SprdIntcWindow win[NUM_BANKS + 1];
    qemu_irq out[NUM_SPI];
    uint32_t en[NUM_BANKS + 1];
    uint32_t fiq_en[NUM_BANKS + 1];
    uint32_t level[NUM_BANKS];
    bool strict;
};

static const struct { uint8_t spi, bit; } sprd_aon_mux[] = {
    {  30,  2 }, {  31,  2 }, {  28,  2 }, { 121,  2 }, { 120,  2 },
    { 119,  2 }, { 118,  2 }, {  29,  2 },
    {  21,  3 }, {  22,  3 }, {  23,  3 }, {  24,  3 },
    {  35,  4 }, {  36,  4 }, {  38,  4 }, {  25,  4 }, {  27,  4 },
    {  20,  4 }, {  34,  4 },
    {  41,  5 }, {  40,  5 }, {  42,  5 }, {  44,  5 }, {  45,  5 },
    {  43,  5 },
    {  39,  6 },
    {  85,  7 }, {  84,  7 }, {  83,  7 },
    {  67,  8 }, {  68,  8 }, {  69,  8 },
    {  70,  9 }, {  71,  9 }, {  72,  9 },
    {  73, 10 }, {  74, 10 },
    { 123, 11 }, { 124, 11 },
    {  26, 12 }, { 122, 12 },
    {  86, 13 }, {  37, 14 },
};

static bool sprd_intc_enabled(SprdIntcState *s, unsigned spi)
{
    if (!s->strict) {
        return true;
    }
    if (!(s->en[spi / 32] & (1u << (spi % 32)))) {
        return false;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(sprd_aon_mux); i++) {
        if (sprd_aon_mux[i].spi == spi) {
            return s->en[AON] & (1u << sprd_aon_mux[i].bit);
        }
    }
    return true;
}

static void sprd_intc_update(SprdIntcState *s)
{
    for (unsigned spi = 0; spi < NUM_SPI; spi++) {
        bool lvl = s->level[spi / 32] & (1u << (spi % 32));

        qemu_set_irq(s->out[spi], lvl && sprd_intc_enabled(s, spi));
    }
}

static void sprd_intc_set(void *opaque, int spi, int level)
{
    SprdIntcState *s = opaque;
    uint32_t bit = 1u << (spi % 32);

    if (level) {
        s->level[spi / 32] |= bit;
    } else {
        s->level[spi / 32] &= ~bit;
    }
    qemu_set_irq(s->out[spi], level && sprd_intc_enabled(s, spi));
}

/* an enabled interrupt is waiting: this wakes the chip */
bool sprd_intc_pending(DeviceState *dev)
{
    SprdIntcState *s = SPRD_INTC(dev);

    for (unsigned i = 0; i < NUM_BANKS; i++) {
        if (s->level[i] & s->en[i]) {
            return true;
        }
    }
    return false;
}

/* tell a GIC that has lost its power about the lines again */
void sprd_intc_resync(DeviceState *dev)
{
    SprdIntcState *s = SPRD_INTC(dev);

    for (unsigned spi = 0; spi < NUM_SPI; spi++) {
        qemu_set_irq(s->out[spi], 0);
    }
    sprd_intc_update(s);
}

static uint32_t sprd_intc_raw(SprdIntcState *s, unsigned idx)
{
    uint32_t v = 0;

    if (idx < NUM_BANKS) {
        return s->level[idx];
    }
    for (unsigned i = 0; i < ARRAY_SIZE(sprd_aon_mux); i++) {
        unsigned spi = sprd_aon_mux[i].spi;

        if (s->level[spi / 32] & (1u << (spi % 32))) {
            v |= 1u << sprd_aon_mux[i].bit;
        }
    }
    return v;
}

static uint64_t sprd_intc_read(void *opaque, hwaddr off, unsigned size)
{
    SprdIntcWindow *w = opaque;
    SprdIntcState *s = w->s;

    switch (off) {
    case 0x00:
        return sprd_intc_raw(s, w->idx) & s->en[w->idx];
    case 0x04:
        return sprd_intc_raw(s, w->idx);
    case 0x08:
        return s->en[w->idx];
    case 0x20:
        return sprd_intc_raw(s, w->idx) & s->fiq_en[w->idx];
    case 0x28:
        return s->fiq_en[w->idx];
    default:
        return 0;
    }
}

FILE *sprd_reglog_file(void);

static void sprd_intc_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    SprdIntcWindow *w = opaque;
    SprdIntcState *s = w->s;
    FILE *lf = sprd_reglog_file();

    if (lf) {
        fprintf(lf, "intc%u %02x %08x\n", w->idx, (unsigned)off,
                (unsigned)val);
    }
    switch (off) {
    case 0x08:
        s->en[w->idx] |= val;
        break;
    case 0x0c:
        s->en[w->idx] &= ~val;
        break;
    case 0x28:
        s->fiq_en[w->idx] |= val;
        break;
    case 0x2c:
        s->fiq_en[w->idx] &= ~val;
        break;
    default:
        return;
    }
    if (s->strict) {
        sprd_intc_update(s);
    }
}

static const MemoryRegionOps sprd_intc_ops = {
    .read = sprd_intc_read,
    .write = sprd_intc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void sprd_intc_reset(DeviceState *dev)
{
    SprdIntcState *s = SPRD_INTC(dev);

    memset(s->en, 0, sizeof(s->en));
    memset(s->fiq_en, 0, sizeof(s->fiq_en));
    for (int i = 0; i < NUM_SPI; i++) {
        qemu_set_irq(s->out[i], 0);
    }
}

static void sprd_intc_init(Object *obj)
{
    SprdIntcState *s = SPRD_INTC(obj);

    for (unsigned i = 0; i <= NUM_BANKS; i++) {
        s->win[i].s = s;
        s->win[i].idx = i;
        memory_region_init_io(&s->win[i].iomem, obj, &sprd_intc_ops,
                              &s->win[i], TYPE_SPRD_INTC, 0x1000);
        sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->win[i].iomem);
    }
    qdev_init_gpio_in(DEVICE(obj), sprd_intc_set, NUM_SPI);
    qdev_init_gpio_out(DEVICE(obj), s->out, NUM_SPI);
}

static Property sprd_intc_props[] = {
    DEFINE_PROP_BOOL("strict", SprdIntcState, strict, false),
    DEFINE_PROP_END_OF_LIST(),
};

static void sprd_intc_class_init(ObjectClass *oc, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, sprd_intc_reset);
    device_class_set_props(dc, sprd_intc_props);
}

static const TypeInfo sprd_intc_info = {
    .name = TYPE_SPRD_INTC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdIntcState),
    .instance_init = sprd_intc_init,
    .class_init = sprd_intc_class_init,
};

static void sprd_intc_register(void)
{
    type_register_static(&sprd_intc_info);
}
type_init(sprd_intc_register)
