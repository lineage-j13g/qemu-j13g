/*
 * IOMMU of the Spreadtrum SCX30G's multimedia block.
 *
 * A page table of 32768 words, one for each 4 KiB of a window of 128 MiB, and
 * a control register.  Codec and camera reach memory through it.  Like the
 * chip, it keeps what it has looked up, "no page" too, until its TLB is
 * switched off; and it forgets the table with the block's power.
 *
 * What the chip does with addresses outside of the window is not known.  They
 * pass here, but count in "outside" while the IOMMU is on.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "exec/address-spaces.h"
#include "exec/memory.h"
#include "hw/sysbus.h"
#include "hw/arm/sc8830.h"
#include "qom/object.h"

OBJECT_DECLARE_SIMPLE_TYPE(SprdMmIommuState, SPRD_MM_IOMMU)

#define PAGES 0x8000
#define CTRL  (PAGES * 4)

struct SprdMmIommuState {
    SysBusDevice parent_obj;
    MemoryRegion mr;
    uint32_t ctrl, power_cuts;
    uint32_t table[PAGES], tlb[PAGES];
    uint8_t known[PAGES];               /* tlb[] is valid */
    uint32_t errors, outside, translated;
};

static SprdMmIommuState *the_iommu;

static uint32_t rd(hwaddr a)
{
    return address_space_ldl_le(&address_space_memory, a,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static void iommu_error(SprdMmIommuState *s, const char *what, hwaddr a)
{
    if (s->errors++ < 20) {
        error_report("j13g mm-iommu: %s, 0x%" HWADDR_PRIx, what, a);
    }
}

static void iommu_check_power(SprdMmIommuState *s)
{
    if (s->power_cuts != sprd_mm_power_cuts()) {
        s->power_cuts = sprd_mm_power_cuts();
        s->ctrl = 0;
        memset(s->known, 0, sizeof(s->known));
        memset(s->table, 0x5a, sizeof(s->table));
    }
}

/* one page at a time */
static bool iommu_translate(SprdMmIommuState *s, hwaddr a, hwaddr *to)
{
    uint32_t start = s->ctrl & 0xfff00000, i = (a - start) >> 12, page;

    *to = a;
    if (!(s->ctrl & 1)) {
        return true;
    }
    if (a < start || i >= PAGES) {
        s->outside++;
        return true;
    }
    if (!s->known[i]) {
        s->tlb[i] = s->table[i];
        s->known[i] = !!(s->ctrl & 2);
    }
    page = s->tlb[i];
    if (page != s->table[i]) {
        iommu_error(s, "an old entry was used", a);
    }
    if (page == 0xffffffff || (page & 0xfff)) {
        iommu_error(s, "no page for address", a);
        return false;
    }
    s->translated++;
    *to = page | (a & 0xfff);
    return true;
}

/* how codec and camera reach memory */
void sprd_mm_rw(hwaddr a, void *buf, size_t len, bool write)
{
    uint8_t *b = buf;

    if (the_iommu) {
        iommu_check_power(the_iommu);
    }
    while (len) {
        size_t n = MIN(len, 0x1000 - (a & 0xfff));
        hwaddr to = a;

        if (!the_iommu || iommu_translate(the_iommu, a, &to)) {
            address_space_rw(&address_space_memory, to,
                             MEMTXATTRS_UNSPECIFIED, b, n, write);
        } else if (!write) {
            memset(b, 0, n);
        }
        a += n;
        b += n;
        len -= n;
    }
}

static bool iommu_ok(SprdMmIommuState *s, hwaddr off)
{
    iommu_check_power(s);
    if ((rd(SC8830_PMU_BASE + 0x1c) & (1 << 25)) ||
        !(rd(SC8830_AONAPB_BASE) & (1 << 25)) ||
        (rd(SC8830_MMAHB_BASE) & 0xc0) != 0xc0) {
        iommu_error(s, "used without power or clock", off);
        return false;
    }
    return true;
}

static uint64_t iommu_read(void *opaque, hwaddr off, unsigned size)
{
    SprdMmIommuState *s = opaque;

    if (!iommu_ok(s, off)) {
        return 0;
    }
    return off < CTRL ? s->table[off / 4] : off == CTRL ? s->ctrl : 0;
}

static void iommu_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SprdMmIommuState *s = opaque;

    if (!iommu_ok(s, off)) {
        return;
    }
    if (off < CTRL) {
        if (!(s->ctrl & 4)) {
            iommu_error(s, "the table has no clock", off);
        }
        s->table[off / 4] = val;
    } else if (off == CTRL) {
        s->ctrl = val;
        if (!(val & 2)) {
            memset(s->known, 0, sizeof(s->known));
        }
    }
}

static const MemoryRegionOps iommu_ops = {
    .read = iommu_read,
    .write = iommu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void iommu_init(Object *obj)
{
    SprdMmIommuState *s = SPRD_MM_IOMMU(obj);

    the_iommu = s;
    memory_region_init_io(&s->mr, obj, &iommu_ops, s, TYPE_SPRD_MM_IOMMU,
                          CTRL + 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mr);
    object_property_add_uint32_ptr(obj, "errors", &s->errors,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "outside", &s->outside,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "translated", &s->translated,
                                   OBJ_PROP_FLAG_READ);
}

static const TypeInfo iommu_info = {
    .name = TYPE_SPRD_MM_IOMMU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdMmIommuState),
    .instance_init = iommu_init,
};

static void iommu_register(void)
{
    type_register_static(&iommu_info);
}
type_init(iommu_register)
