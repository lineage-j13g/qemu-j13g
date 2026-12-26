/*
 * Spreadtrum VSP video codec: registers, interrupt and the rules for its
 * power and clocks.  Nothing is decoded.
 *
 * Writing N to the last word (which the chip does not have) makes the "codec"
 * finish with status N, so that a test can see its interrupt arrive.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "exec/address-spaces.h"
#include "exec/memory.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "hw/arm/sc8830.h"
#include "qom/object.h"

OBJECT_DECLARE_SIMPLE_TYPE(SprdVspState, SPRD_VSP)

struct SprdVspState {
    SysBusDevice parent_obj;
    MemoryRegion mr;
    qemu_irq irq;
    uint32_t regs[0xa000 / 4];
    uint32_t acc, sts, errors, jobs;
};

static uint32_t rd(hwaddr a)
{
    return address_space_ldl_le(&address_space_memory, a,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static bool vsp_ok(SprdVspState *s, hwaddr off)
{
    const char *why = NULL;

    if (rd(SC8830_PMU_BASE + 0x1c) & (1 << 25)) {
        why = "power domain off";
    } else if (!(rd(SC8830_AONAPB_BASE) & (1 << 25))) {
        why = "MM_EB off";
    } else if (!(rd(SC8830_MMAHB_BASE) & (1 << 6)) ||
               (rd(SC8830_MMAHB_BASE + 8) & 0x180) != 0x180) {
        why = "bus clocks off";
    } else if (!(rd(SC8830_MMAHB_BASE) & (1 << 3)) ||
               !(rd(SC8830_MMAHB_BASE + 8) & (1 << 5))) {
        why = "VSP clocks off";
    } else if (rd(SC8830_MMAHB_BASE + 4) & (1 << 4)) {
        why = "in reset";
    }
    if (why) {
        s->errors++;
        error_report("j13g vsp: access to 0x%x with %s", (unsigned)off, why);
    }
    return !why;
}

static void vsp_update(SprdVspState *s)
{
    qemu_set_irq(s->irq, s->acc != 0 || s->sts != 0);
}

static uint64_t vsp_read(void *opaque, hwaddr off, unsigned size)
{
    SprdVspState *s = opaque;

    if (!vsp_ok(s, off)) {
        return 0;
    }
    switch (off) {
    case 0x10:
        return s->acc;
    case 0x1000:
        return s->sts;
    default:
        return s->regs[off / 4];
    }
}

static void vsp_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SprdVspState *s = opaque;

    if (!vsp_ok(s, off)) {
        return;
    }
    switch (off) {
    case 0x18:
        s->acc &= ~val;
        break;
    case 0x1008:
        s->sts &= ~val;
        break;
    case 0x9ffc:
        s->sts |= val;
        s->acc |= 4;
        s->jobs++;
        break;
    default:
        s->regs[off / 4] = val;
    }
    vsp_update(s);
}

static const MemoryRegionOps vsp_ops = {
    .read = vsp_read,
    .write = vsp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void vsp_init(Object *obj)
{
    SprdVspState *s = SPRD_VSP(obj);

    memory_region_init_io(&s->mr, obj, &vsp_ops, s, TYPE_SPRD_VSP, 0xa000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mr);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    object_property_add_uint32_ptr(obj, "errors", &s->errors,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "jobs", &s->jobs, OBJ_PROP_FLAG_READ);
}

static void vsp_reset(DeviceState *dev)
{
    SprdVspState *s = SPRD_VSP(dev);

    s->acc = s->sts = 0;
}

static void vsp_class_init(ObjectClass *oc, void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(oc), vsp_reset);
}

static const TypeInfo vsp_info = {
    .name = TYPE_SPRD_VSP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdVspState),
    .instance_init = vsp_init,
    .class_init = vsp_class_init,
};

static void vsp_register(void)
{
    type_register_static(&vsp_info);
}
type_init(vsp_register)
