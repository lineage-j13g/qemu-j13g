/*
 * Spreadtrum SC8830 display controller (DISPC), OSD layer only.
 *
 * Follows drivers/video/fbdev/sprdfb/sprdfb_dispc.c (j13g kernel):
 *   0x00 CTRL, 0x04 SIZE_XY (w | h << 16), 0x10 STS
 *   0x40 OSD_CTRL   bit0 enable, [7:4] format (3 = 32bpp ABGR, 5 = RGB565),
 *                   bit15 R/B swap
 *   0x44 OSD_BASE_ADDR  physical address of the frame in DDR
 *   0x48 OSD_SIZE_XY, 0x4c OSD_PITCH (pixels)
 *   0x70 INT_EN, 0x74 INT_CLR, 0x78 INT_STATUS (= RAW & EN), 0x7c INT_RAW
 * Every refresh (~60 Hz) the OSD frame is copied from guest RAM to the QEMU
 * console and DONE / UPDATE_DONE / DPI_VSYNC are raised, which is what
 * sprdfb's pan_display and Android's vsync wait for.
 *
 * Pixel format: with format 3 ("ABGR") plus the R/B switch bit, which
 * sprdfb programs for 32bpp, the panel shows memory bytes R,G,B,A.  Verified
 * on a real J100H: Lineage recovery built as BGRA_8888 showed its teal
 * accent (#167c80) as olive (#807c16).  Without the switch: B,G,R,A.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "ui/console.h"
#include "ui/pixel_ops.h"
#include "exec/address-spaces.h"
#include "sysemu/dma.h"
#include "qemu/timer.h"
#include "qemu/module.h"
#include "qemu/error-report.h"
#include "qom/object.h"
#include "hw/arm/sc8830.h"

OBJECT_DECLARE_SIMPLE_TYPE(SprdDispcState, SPRD_DISPC)

#define R_CTRL          0x00
#define   CTRL_RUN      (1 << 4)
#define R_SIZE_XY       0x04
#define R_OSD_CTRL      0x40
#define R_OSD_BASE      0x44
#define R_OSD_SIZE      0x48
#define R_OSD_PITCH     0x4c
#define R_INT_EN        0x70
#define R_INT_CLR       0x74
#define R_INT_STATUS    0x78
#define R_INT_RAW       0x7c

#define INT_DONE        (1 << 0)
#define INT_UPDATE_DONE (1 << 4)
#define INT_DPI_VSYNC   (1 << 5)

#define DEFAULT_W       480
#define DEFAULT_H       800
#define REFRESH_NS      (NANOSECONDS_PER_SECOND / 60)

struct SprdDispcState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    QemuConsole *con;
    QEMUTimer *vsync;
    qemu_irq irq;

    uint32_t regs[0x100 / 4];
    uint32_t int_raw;
    uint32_t width, height;
    uint8_t *line;
    DeviceState *dsi;
    bool lit;
    uint32_t boot_fb;           /* picture S-Boot leaves on screen, or 0 */
};

static void sprd_dispc_update_irq(SprdDispcState *s)
{
    qemu_set_irq(s->irq, (s->int_raw & s->regs[R_INT_EN / 4]) != 0);
}

static void sprd_dispc_vsync(void *opaque)
{
    SprdDispcState *s = opaque;

    s->lit = !s->dsi || (sprd_dsi_lit(s->dsi) &&
                         (s->regs[R_CTRL / 4] & CTRL_RUN));
    s->int_raw |= INT_DONE | INT_UPDATE_DONE | INT_DPI_VSYNC;
    sprd_dispc_update_irq(s);
    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + REFRESH_NS);
}

static void sprd_dispc_gfx_update(void *opaque)
{
    SprdDispcState *s = opaque;
    uint32_t base = s->regs[R_OSD_BASE / 4];
    uint32_t osd = s->regs[R_OSD_CTRL / 4];
    uint32_t sz = s->regs[R_OSD_SIZE / 4] ? s->regs[R_OSD_SIZE / 4]
                                          : s->regs[R_SIZE_XY / 4];
    uint32_t w = sz & 0xfff, h = (sz >> 16) & 0xfff;
    uint32_t fmt = (osd >> 4) & 0xf;
    bool swap = osd & (1 << 15);
    unsigned bpp = (fmt == 5) ? 2 : 4;
    uint32_t pitch;
    DisplaySurface *surf;

    if (!w || !h) {
        w = DEFAULT_W;
        h = DEFAULT_H;
    }
    if (w != s->width || h != s->height) {
        s->width = w;
        s->height = h;
        qemu_console_resize(s->con, w, h);
        g_free(s->line);
        s->line = g_malloc(w * 4);
    }
    surf = qemu_console_surface(s->con);
    if (!s->lit) {              /* panel dark */
        memset(surface_data(surf), 0,
               surface_stride(surf) * surface_height(surf));
        dpy_gfx_update_full(s->con);
        return;
    }
    if (!base || !(osd & 1) || surface_bits_per_pixel(surf) != 32) {
        return;
    }
    pitch = s->regs[R_OSD_PITCH / 4] ? s->regs[R_OSD_PITCH / 4] : w;

    for (uint32_t y = 0; y < h; y++) {
        uint32_t *dst = (uint32_t *)(surface_data(surf) +
                                     y * surface_stride(surf));

        cpu_physical_memory_read(base + (hwaddr)y * pitch * bpp,
                                 s->line, w * bpp);
        for (uint32_t x = 0; x < w; x++) {
            uint8_t r, g, b;

            if (bpp == 2) {
                uint16_t p = lduw_le_p(s->line + x * 2);

                r = (p >> 8) & 0xf8;
                g = (p >> 3) & 0xfc;
                b = (p << 3) & 0xf8;
            } else {
                uint32_t p = ldl_le_p(s->line + x * 4);

                /* ABGR + R/B switch = bytes R,G,B,A (real J100H) */
                if (swap) {         /* bytes R,G,B,A */
                    r = p;
                    g = p >> 8;
                    b = p >> 16;
                } else {            /* bytes B,G,R,A */
                    b = p;
                    g = p >> 8;
                    r = p >> 16;
                }
            }
            dst[x] = rgb_to_pixel32(r, g, b);
        }
    }
    dpy_gfx_update_full(s->con);
}

static void sprd_dispc_invalidate(void *opaque)
{
    SprdDispcState *s = opaque;

    s->width = s->height = 0;
}

static const GraphicHwOps sprd_dispc_gfx_ops = {
    .invalidate = sprd_dispc_invalidate,
    .gfx_update = sprd_dispc_gfx_update,
};

/* on the chip, an access without the AHB clock stops the bus */
static bool dispc_clocked(hwaddr off)
{
    uint32_t v = 0;

    cpu_physical_memory_read(0x20d00000, &v, 4);
    if (!(le32_to_cpu(v) & 2)) {
        error_report("dispc: register %#x used without clock", (int)off);
        return false;
    }
    return true;
}

static uint64_t sprd_dispc_read(void *opaque, hwaddr off, unsigned size)
{
    SprdDispcState *s = opaque;

    dispc_clocked(off);
    switch (off) {
    case R_INT_RAW:
        return s->int_raw;
    case R_INT_STATUS:
        return s->int_raw & s->regs[R_INT_EN / 4];
    default:
        return off < sizeof(s->regs) ? s->regs[off / 4] : 0;
    }
}

static void sprd_dispc_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size)
{
    SprdDispcState *s = opaque;

    if (!dispc_clocked(off)) {
        return;
    }
    if (off == R_INT_CLR) {
        s->int_raw &= ~val;
    } else if (off < sizeof(s->regs)) {
        s->regs[off / 4] = val;
    }
    sprd_dispc_update_irq(s);
}

static const MemoryRegionOps sprd_dispc_ops = {
    .read = sprd_dispc_read,
    .write = sprd_dispc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void sprd_dispc_reset(DeviceState *dev)
{
    SprdDispcState *s = SPRD_DISPC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->int_raw = 0;
    qemu_set_irq(s->irq, 0);
    if (s->boot_fb) {
        /*
         * S-Boot hands over with the panel lit and layer OSD1 scanning a
         * 16bpp RGB565 frame (seen on a phone: 32bpp data came out doubled
         * and in false colours), at the address it passes as lcd_base.
         */
        s->regs[R_CTRL / 4] = 0xd1;      /* read on a phone */
        s->regs[R_SIZE_XY / 4] = DEFAULT_H << 16 | DEFAULT_W;
        s->regs[R_OSD_CTRL / 4] = 2 << 8 | 5 << 4 | 1 << 2 | 1;
        s->regs[R_OSD_BASE / 4] = s->boot_fb;
        s->regs[R_OSD_SIZE / 4] = DEFAULT_H << 16 | DEFAULT_W;
        s->regs[R_OSD_PITCH / 4] = DEFAULT_W;
    }
    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + REFRESH_NS);
}

static void sprd_dispc_realize(DeviceState *dev, Error **errp)
{
    SprdDispcState *s = SPRD_DISPC(dev);

    s->con = graphic_console_init(dev, 0, &sprd_dispc_gfx_ops, s);
    qemu_console_resize(s->con, DEFAULT_W, DEFAULT_H);
    s->vsync = timer_new_ns(QEMU_CLOCK_VIRTUAL, sprd_dispc_vsync, s);
}

static void sprd_dispc_init(Object *obj)
{
    SprdDispcState *s = SPRD_DISPC(obj);

    memory_region_init_io(&s->iomem, obj, &sprd_dispc_ops, s,
                          TYPE_SPRD_DISPC, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static Property sprd_dispc_props[] = {
    DEFINE_PROP_UINT32("boot-fb", SprdDispcState, boot_fb, 0),
    DEFINE_PROP_LINK("dsi", SprdDispcState, dsi, TYPE_DEVICE, DeviceState *),
    DEFINE_PROP_END_OF_LIST(),
};

static void sprd_dispc_class_init(ObjectClass *oc, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = sprd_dispc_realize;
    device_class_set_props(dc, sprd_dispc_props);
    device_class_set_legacy_reset(dc, sprd_dispc_reset);
}

static const TypeInfo sprd_dispc_info = {
    .name = TYPE_SPRD_DISPC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdDispcState),
    .instance_init = sprd_dispc_init,
    .class_init = sprd_dispc_class_init,
};

static void sprd_dispc_register(void)
{
    type_register_static(&sprd_dispc_info);
}
type_init(sprd_dispc_register)
