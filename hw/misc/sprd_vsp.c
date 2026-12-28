/*
 * Spreadtrum VSP video codec: registers, interrupt and the rules for its
 * power and clocks.
 *
 * Of H.264 it decodes what needs no arithmetic: slices with CAVLC whose
 * macroblocks are sent as samples (I_PCM) or skipped without motion.  Such a
 * clip comes out of tests/avc/clip.py in android_hardware_sprd_sc7727s-common.
 * All else becomes a gray picture, and counts in the property "undecoded".
 *
 * Writing N to the last word (which the chip does not have) makes the "codec"
 * finish with status N, so that a test can see its interrupt arrive.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/units.h"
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
    uint32_t acc, sts, errors, jobs, undecoded;
    /* reader for bits, without the emulation prevention bytes */
    uint8_t *bits;
    uint32_t n_bits, pos;
    uint32_t shown, found;
};

#define R(off) s->regs[(off) / 4]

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

static void vsp_bad(SprdVspState *s, const char *what)
{
    s->errors++;
    error_report("j13g vsp: %s", what);
}

static uint32_t get_bits(SprdVspState *s, unsigned n)
{
    uint32_t v = 0;

    for (; n; n--, s->pos++) {
        v = v << 1 | (s->pos < s->n_bits ?
                      s->bits[s->pos / 8] >> (7 - s->pos % 8) & 1 : 0);
    }
    return v;
}

static uint32_t get_ue(SprdVspState *s)
{
    unsigned n = 0;

    while (n < 32 && s->pos < s->n_bits && !get_bits(s, 1)) {
        n++;
    }
    return n > 31 ? 0 : (1u << n) - 1 + get_bits(s, n);
}

/* anything besides the closing bits? */
static bool more_bits(SprdVspState *s)
{
    uint32_t end = s->n_bits;

    while (end && !(s->bits[(end - 1) / 8] >> (7 - (end - 1) % 8) & 1)) {
        end--;
    }
    return end && s->pos < end - 1;
}

/* a write to 0x8000: look for a start code, or get ready to read */
static void vsp_open_stream(SprdVspState *s, uint32_t size)
{
    hwaddr at = (hwaddr)R(0x1060) << 3;
    uint32_t from = R(0x8004) & 0x3fffffff, out = 0, zeros = 0, i;
    g_autofree uint8_t *data = NULL;

    if (size <= from || size > 4 * MiB) {
        vsp_bad(s, "a stream of an odd size");
        return;
    }
    data = g_malloc0(size + 4);
    address_space_read(&address_space_memory, at + from,
                       MEMTXATTRS_UNSPECIFIED, data, size - from);
    size -= from;
    if (R(0x8004) & 0x40000000) {
        for (i = 0; i + 3 <= size; i++) {
            if (!data[i] && !data[i + 1] && data[i + 2] == 1) {
                break;
            }
        }
        R(0x8034) = i + 3 <= size ? i + 3 : size;
        s->found = 4;
        return;
    }
    /* the unit ends at the next start code or with the driver's mark */
    for (i = 0; i < size; i++) {
        if (zeros >= 2 && data[i] == 3) {
            zeros = 0;
            continue;
        }
        if ((zeros >= 2 && data[i] == 1) ||
            (i + 4 <= size && ldl_be_p(data + i) == 0xf4f3f2f1)) {
            break;
        }
        zeros = data[i] ? 0 : zeros + 1;
        data[out++] = data[i];
    }
    g_free(s->bits);
    s->bits = g_memdup2(data, out);
    s->n_bits = out * 8;
    s->pos = 0;
}

static void copy_rows(hwaddr to, hwaddr a, hwaddr b, uint32_t stride, int rows)
{
    uint8_t x[16], y[16];

    for (; rows; rows--, to += stride, a += stride, b += stride) {
        address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                           x, 16);
        if (b != a) {
            address_space_read(&address_space_memory, b,
                               MEMTXATTRS_UNSPECIFIED, y, 16);
            for (int i = 0; i < 16; i++) {
                x[i] = (x[i] + y[i] + 1) >> 1;
            }
        }
        address_space_write(&address_space_memory, to, MEMTXATTRS_UNSPECIFIED,
                            x, 16);
    }
}

static void put_pcm(SprdVspState *s, hwaddr luma, hwaddr chroma,
                    uint32_t stride)
{
    uint8_t row[16], color[128];
    int i, r;

    s->pos = QEMU_ALIGN_UP(s->pos, 8);
    for (r = 0; r < 16; r++) {
        for (i = 0; i < 16; i++) {
            row[i] = get_bits(s, 8);
        }
        address_space_write(&address_space_memory, luma + r * stride,
                            MEMTXATTRS_UNSPECIFIED, row, 16);
    }
    for (i = 0; i < 128; i++) {
        color[(i % 64) * 2 + i / 64] = get_bits(s, 8);
    }
    for (r = 0; r < 8; r++) {
        address_space_write(&address_space_memory, chroma + r * stride,
                            MEMTXATTRS_UNSPECIFIED, color + 16 * r, 16);
    }
}

/* one slice, all at once */
static void vsp_decode(SprdVspState *s)
{
    uint32_t w = R(0x1024) & 0xff, h = R(0x1024) >> 8 & 0xff, stride = w * 16;
    uint32_t type = R(0x103c) & 7, mb = R(0x1044) >> 16 & 0x1fff;
    uint32_t total = w * h, skip = 0, kind;
    static const uint32_t pcm[] = { 25, 30, 48 };
    hwaddr y = (hwaddr)R(0x1800) << 3, uv = (hwaddr)R(0x1804) << 3;
    hwaddr y0 = (hwaddr)R(0x1880) << 3, uv0 = (hwaddr)R(0x1900) << 3;
    hwaddr y1 = type == 2 ? (hwaddr)R(0x18c0) << 3 : y0;
    hwaddr uv1 = type == 2 ? (hwaddr)R(0x1940) << 3 : uv0;
    bool can = !(R(0x1048) & (1 << 14)) && type < 3, fresh = true;

    if (!total || total != (R(0x103c) >> 3 & 0x1fff) || mb >= total || !y ||
        uv != y + total * 256 || !R(0x1808) || !R(0x180c) ||
        R(0x1010) != 0x30828 || R(0x14) != 4) {
        vsp_bad(s, "a slice that makes no sense");
        s->regs[0x100c / 4] = 0x10;
        s->sts |= 0x10;
        s->acc |= 4;
        return;
    }
    while (can && mb < total) {
        hwaddr at = (hwaddr)(mb / w) * 16 * stride + mb % w * 16;
        hwaddr cat = (hwaddr)(mb / w) * 8 * stride + mb % w * 16;

        if (type && fresh) {
            if (!more_bits(s)) {
                break;
            }
            skip = get_ue(s);
            fresh = false;
        }
        if (skip) {
            copy_rows(y + at, y0 + at, y1 + at, stride, 16);
            copy_rows(uv + cat, uv0 + cat, uv1 + cat, stride, 8);
            skip--;
            mb++;
            continue;
        }
        if (!more_bits(s)) {
            break;
        }
        kind = get_ue(s);
        if (kind != pcm[type]) {
            can = false;
            break;
        }
        put_pcm(s, y + at, uv + cat, stride);
        fresh = true;
        mb++;
    }
    if (!can) {
        g_autofree uint8_t *gray = g_malloc(stride);

        memset(gray, 128, stride);
        for (uint32_t r = 0; r < h * 24; r++) {
            address_space_write(&address_space_memory, y + r * stride,
                                MEMTXATTRS_UNSPECIFIED, gray, stride);
        }
        s->undecoded++;
        mb = total;
    }
    mb--;
    R(0x1100) = mb / w | mb % w << 8;
    R(0x100c) = 0;
    s->sts |= mb == total - 1 ? 4 : 2;
    s->acc |= 4;
    s->jobs++;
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
    case 0x0004:
    case 0x101c:
        return 0;                       /* the bus is never busy */
    case 0x8010:
        return s->shown;
    case 0x8014:
        return s->pos;
    case 0x8018:
        return 0xc;                     /* neither is the reader */
    case 0x801c:
        return s->found;
    case 0x8020:
        return 1;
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
    case 0x1028:
        if (val & 1) {
            vsp_decode(s);
        }
        break;
    case 0x8000:
        vsp_open_stream(s, val & 0x7fffffff);
        break;
    case 0x8004:
        s->regs[off / 4] = val;
        s->found = 0;
        break;
    case 0x8008:
        if (val >> 24) {
            uint32_t pos = s->pos;

            s->shown = get_bits(s, val >> 24);
            s->pos = val & 1 ? s->pos : pos;
        }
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
    object_property_add_uint32_ptr(obj, "undecoded", &s->undecoded,
                                   OBJ_PROP_FLAG_READ);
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
