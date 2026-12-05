/*
 * Spreadtrum SC8830 AON/AP general purpose timers and the SYSCNT counter.
 *
 * Modelled after arch/arm/mach-sc/timer_sc8830.c in the j13g kernel.
 *
 * sprd-timer: one block of three 32-bit down counters, 0x20 bytes each:
 *   +0x00 LOAD    reload value
 *   +0x04 VALUE   current value
 *   +0x08 CTL     bit6 periodic, bit7 enable, bit8 "new" (ignored)
 *   +0x0C INT     bit0 enable, bit1 raw, bit2 masked (read);
 *                 bit3 clear (write); bit4 load-busy (always 0)
 *   +0x10 CNT_RD  current value (shadow)
 * Each counter has its own IRQ line.  On SC7727S ("t-shark") they all run
 * from the 32.768 kHz clock; the kernel uses them as per-CPU clockevents,
 * the broadcast clockevent, and (GPTIMER0 timer1) the clocksource and
 * sched_clock.
 *
 * sprd-syscnt: free-running millisecond counter
 *   +0x04 COUNT, +0x08 CTL, +0x0C SHADOW_CNT
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/ptimer.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/timer.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "hw/arm/sc8830.h"

#define NUM_TIMERS      3
#define TIMER_FREQ      32768

#define CTL_PERIOD      (1 << 6)
#define CTL_ENABLE      (1 << 7)
#define INT_EN          (1 << 0)
#define INT_RAW         (1 << 1)
#define INT_MASKED      (1 << 2)
#define INT_CLR         (1 << 3)

OBJECT_DECLARE_SIMPLE_TYPE(SprdTimerState, SPRD_TIMER)

typedef struct SprdTimerChan {
    struct SprdTimerState *parent;
    ptimer_state *pt;
    qemu_irq irq;
    uint32_t load;
    uint32_t ctl;
    uint32_t int_en;
    uint32_t raw;
} SprdTimerChan;

struct SprdTimerState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    SprdTimerChan ch[NUM_TIMERS];
};

static void sprd_timer_update_irq(SprdTimerChan *c)
{
    qemu_set_irq(c->irq, c->raw && c->int_en);
}

static void sprd_timer_tick(void *opaque)
{
    SprdTimerChan *c = opaque;

    c->raw = 1;
    if (!(c->ctl & CTL_PERIOD)) {
        ptimer_stop(c->pt);           /* one-shot: stop at zero */
        ptimer_set_count(c->pt, 0);
    }
    sprd_timer_update_irq(c);
}

/* call inside a ptimer transaction */
static void sprd_timer_apply_ctl(SprdTimerChan *c, uint32_t newctl)
{
    bool was_on = c->ctl & CTL_ENABLE;
    bool on = newctl & CTL_ENABLE;

    c->ctl = newctl;
    if (on && !was_on) {
        uint32_t load = c->load ? c->load : 1;

        ptimer_set_limit(c->pt, load, 1);
        ptimer_run(c->pt, !(newctl & CTL_PERIOD));
    } else if (!on && was_on) {
        ptimer_stop(c->pt);
    }
}

static uint64_t sprd_timer_read(void *opaque, hwaddr off, unsigned size)
{
    SprdTimerState *s = opaque;
    unsigned n = off / 0x20;
    SprdTimerChan *c;

    if (n >= NUM_TIMERS) {
        return 0;
    }
    c = &s->ch[n];
    switch (off & 0x1f) {
    case 0x00:
        return c->load;
    case 0x04:
    case 0x10:
        return ptimer_get_count(c->pt);
    case 0x08:
        return c->ctl;
    case 0x0c:
        return (c->int_en ? INT_EN : 0) | (c->raw ? INT_RAW : 0) |
               ((c->raw && c->int_en) ? INT_MASKED : 0);
    default:
        return 0;
    }
}

static void sprd_timer_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size)
{
    SprdTimerState *s = opaque;
    unsigned n = off / 0x20;
    SprdTimerChan *c;

    if (n >= NUM_TIMERS) {
        return;
    }
    c = &s->ch[n];
    ptimer_transaction_begin(c->pt);
    switch (off & 0x1f) {
    case 0x00:
        c->load = val;
        if (c->ctl & CTL_ENABLE) {
            /* re-arm with the new reload value */
            ptimer_set_limit(c->pt, c->load ? c->load : 1, 1);
        }
        break;
    case 0x08:
        sprd_timer_apply_ctl(c, val);
        break;
    case 0x0c:
        c->int_en = val & INT_EN;
        if (val & INT_CLR) {
            c->raw = 0;
        }
        break;
    default:
        break;
    }
    ptimer_transaction_commit(c->pt);
    sprd_timer_update_irq(c);
}

static const MemoryRegionOps sprd_timer_ops = {
    .read = sprd_timer_read,
    .write = sprd_timer_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void sprd_timer_reset(DeviceState *dev)
{
    SprdTimerState *s = SPRD_TIMER(dev);

    for (int i = 0; i < NUM_TIMERS; i++) {
        SprdTimerChan *c = &s->ch[i];

        ptimer_transaction_begin(c->pt);
        ptimer_stop(c->pt);
        ptimer_set_count(c->pt, 0);
        ptimer_transaction_commit(c->pt);
        c->load = c->ctl = c->int_en = c->raw = 0;
        qemu_irq_lower(c->irq);
    }
}

static void sprd_timer_realize(DeviceState *dev, Error **errp)
{
    SprdTimerState *s = SPRD_TIMER(dev);

    for (int i = 0; i < NUM_TIMERS; i++) {
        SprdTimerChan *c = &s->ch[i];

        c->parent = s;
        c->pt = ptimer_init(sprd_timer_tick, c, PTIMER_POLICY_LEGACY);
        ptimer_transaction_begin(c->pt);
        ptimer_set_freq(c->pt, TIMER_FREQ);
        ptimer_transaction_commit(c->pt);
    }
}

static void sprd_timer_init(Object *obj)
{
    SprdTimerState *s = SPRD_TIMER(obj);

    memory_region_init_io(&s->iomem, obj, &sprd_timer_ops, s,
                          TYPE_SPRD_TIMER, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    for (int i = 0; i < NUM_TIMERS; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->ch[i].irq);
    }
}

static const VMStateDescription vmstate_sprd_timer_chan = {
    .name = "sprd-timer-chan",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_PTIMER(pt, SprdTimerChan),
        VMSTATE_UINT32(load, SprdTimerChan),
        VMSTATE_UINT32(ctl, SprdTimerChan),
        VMSTATE_UINT32(int_en, SprdTimerChan),
        VMSTATE_UINT32(raw, SprdTimerChan),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_sprd_timer = {
    .name = TYPE_SPRD_TIMER,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(ch, SprdTimerState, NUM_TIMERS, 1,
                             vmstate_sprd_timer_chan, SprdTimerChan),
        VMSTATE_END_OF_LIST()
    }
};

static void sprd_timer_class_init(ObjectClass *oc, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = sprd_timer_realize;
    device_class_set_legacy_reset(dc, sprd_timer_reset);
    dc->vmsd = &vmstate_sprd_timer;
}

static const TypeInfo sprd_timer_info = {
    .name = TYPE_SPRD_TIMER,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdTimerState),
    .instance_init = sprd_timer_init,
    .class_init = sprd_timer_class_init,
};

/* ------------------------------------------------------------------ */

OBJECT_DECLARE_SIMPLE_TYPE(SprdSyscntState, SPRD_SYSCNT)

struct SprdSyscntState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t ctl;
};

static uint64_t sprd_syscnt_read(void *opaque, hwaddr off, unsigned size)
{
    SprdSyscntState *s = opaque;
    uint32_t ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);

    switch (off) {
    case 0x04:
    case 0x0c:
        return ms;
    case 0x08:
        return s->ctl;
    default:
        return 0;
    }
}

static void sprd_syscnt_write(void *opaque, hwaddr off, uint64_t val,
                              unsigned size)
{
    SprdSyscntState *s = opaque;

    if (off == 0x08) {
        s->ctl = val;
    }
}

static const MemoryRegionOps sprd_syscnt_ops = {
    .read = sprd_syscnt_read,
    .write = sprd_syscnt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 2, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void sprd_syscnt_init(Object *obj)
{
    SprdSyscntState *s = SPRD_SYSCNT(obj);

    memory_region_init_io(&s->iomem, obj, &sprd_syscnt_ops, s,
                          TYPE_SPRD_SYSCNT, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const TypeInfo sprd_syscnt_info = {
    .name = TYPE_SPRD_SYSCNT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdSyscntState),
    .instance_init = sprd_syscnt_init,
};

static void sprd_timer_register(void)
{
    type_register_static(&sprd_timer_info);
    type_register_static(&sprd_syscnt_info);
}
type_init(sprd_timer_register)
