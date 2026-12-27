/*
 * Spreadtrum SC8830 display controller (DISPC): layer IMG with OSD above it.
 *
 * Follows drivers/video/fbdev/sprdfb/sprdfb_dispc.c (j13g kernel):
 *   0x00 CTRL, 0x04 SIZE_XY (w | h << 16), 0x10 STS
 *   0x40 OSD_CTRL   bit0 enable, [7:4] format (3 = 32bpp ABGR, 5 = RGB565),
 *                   bit15 R/B swap
 *   0x44 OSD_BASE_ADDR  physical address of the frame in DDR
 *   0x48 OSD_SIZE_XY, 0x4c OSD_PITCH (pixels)
 *   0x20-0x38 the same for IMG, which can also do YUV 4:2:2 and 4:2:0
 *   0x70 INT_EN, 0x74 INT_CLR, 0x78 INT_STATUS (= RAW & EN), 0x7c INT_RAW
 *   0x80 DPI_CTRL   bit5 use the new settings, bit4 at once instead of at
 *                   the next frame
 *   0xc0-0x114 the settings in use, read only
 * What a driver writes counts from the frame after DPI_CTRL bit 5, and only
 * then UPDATE_DONE is raised.  DPI_VSYNC comes with every frame.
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
#define R_IMG_CTRL      0x20
#define R_IMG_Y         0x24
#define R_IMG_UV        0x28
#define R_IMG_SIZE      0x30
#define R_IMG_PITCH     0x34
#define R_IMG_XY        0x38
#define R_BG            0x3c
#define R_RSTN          0x08
#define R_OSD_CTRL      0x40
#define R_OSD_BASE      0x44
#define R_OSD_SIZE      0x48
#define R_OSD_PITCH     0x4c
#define R_OSD_XY        0x50
#define R_OSD_ALPHA     0x54
#define R_Y2R_Y         0x64
#define R_Y2R_U         0x68
#define R_Y2R_V         0x6c
#define R_INT_EN        0x70
#define R_INT_CLR       0x74
#define R_INT_STATUS    0x78
#define R_INT_RAW       0x7c

#define R_DPI_CTRL      0x80
#define   DPI_SW_ONLY   (1 << 4)
#define   DPI_UPDATE    (1 << 5)
#define R_SHADOW        0xc0

#define INT_DONE        (1 << 0)
#define INT_ERR         (1 << 2)
#define INT_UPDATE_DONE (1 << 4)
#define INT_DPI_VSYNC   (1 << 5)

#define DEFAULT_W       480
#define DEFAULT_H       800
/* what "fault" can do */
#define FAULT_NO_IRQ    1       /* interrupts never arrive */
#define FAULT_UNDERFLOW 2       /* the buffer runs dry all the time */

struct SprdDispcState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    QemuConsole *con;
    QEMUTimer *vsync;
    qemu_irq irq;

    uint32_t regs[0x120 / 4];
    uint32_t now[0x90 / 4];     /* what is on the screen */
    uint32_t frames, updates, bad, resets;
    uint32_t hz;                /* slower than 60 makes any guest "fast" */
    uint32_t fault;
    uint32_t int_raw;
    uint32_t width, height;
    uint8_t *line;
    DeviceState *dsi;
    bool lit;
    uint32_t boot_fb;           /* picture S-Boot leaves on screen, or 0 */
};

static void sprd_dispc_update_irq(SprdDispcState *s)
{
    if (s->fault & FAULT_UNDERFLOW) {
        s->int_raw |= INT_ERR;
    }
    qemu_set_irq(s->irq, !(s->fault & FAULT_NO_IRQ) &&
                 (s->int_raw & s->regs[R_INT_EN / 4]) != 0);
}

static void sprd_dispc_latch(SprdDispcState *s)
{
    memcpy(s->now, s->regs, sizeof(s->now));
    s->regs[R_DPI_CTRL / 4] &= ~DPI_UPDATE;
    s->int_raw |= INT_UPDATE_DONE;
    s->updates++;
}

static void sprd_dispc_vsync(void *opaque)
{
    SprdDispcState *s = opaque;
    bool run = s->regs[R_CTRL / 4] & CTRL_RUN;

    /* RSTN is wired to the panel's reset on some boards: keep it high */
    s->lit = !s->dsi || (sprd_dsi_lit(s->dsi) && run &&
                         (s->regs[R_RSTN / 4] & 1));
    if (run) {
        if (s->regs[R_DPI_CTRL / 4] & DPI_UPDATE) {
            sprd_dispc_latch(s);
        }
        s->int_raw |= INT_DPI_VSYNC;
        s->frames++;
    }
    sprd_dispc_update_irq(s);
    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              NANOSECONDS_PER_SECOND / (s->hz ? s->hz : 60));
}

static uint8_t clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

typedef struct Layer {
    uint32_t ctrl, y, uv, w, h, pitch, dx, dy;
} Layer;

/* one line of a layer as bytes R,G,B,A */
static void layer_line(SprdDispcState *s, const Layer *l, uint32_t line,
                       uint8_t *out)
{
    uint32_t fmt = l->ctrl >> 4 & 0xf;
    bool swap = l->ctrl & (1 << 15);
    unsigned bpp = fmt < 2 ? 1 : fmt == 5 ? 2 : 4;
    g_autofree uint8_t *in = g_malloc0(l->w * 4 + 8), *uv = NULL;

    cpu_physical_memory_read(l->y + (hwaddr)line * l->pitch * bpp, in,
                             l->w * bpp);
    if (fmt < 2) {
        /* endian 1 is plain bytes; the chroma order is an assumption */
        uint32_t cl = fmt == 1 ? line / 2 : line;

        uv = g_malloc0(l->w + 8);
        cpu_physical_memory_read(l->uv + (hwaddr)cl * l->pitch, uv, l->w);
    }
    for (uint32_t x = 0; x < l->w; x++, out += 4) {
        out[3] = 255;
        if (fmt < 2) {
            int c = s->now[R_Y2R_Y / 4] & 0x3ff;
            int sat = s->now[R_Y2R_U / 4] & 0x3ff;
            int bright = (int16_t)(s->now[R_Y2R_Y / 4] >> 16);
            int y = (in[x] - 16) * c / 256 + bright;
            int u = (uv[(x & ~1) + swap] - 128) * sat / 256;
            int v = (uv[(x & ~1) + !swap] - 128) * sat / 256;

            out[0] = clamp8(y + v * 1402 / 1000);
            out[1] = clamp8(y - u * 344 / 1000 - v * 714 / 1000);
            out[2] = clamp8(y + u * 1772 / 1000);
        } else if (bpp == 2) {
            uint16_t p = lduw_le_p(in + x * 2);

            out[0] = (p >> 8) & 0xf8;
            out[1] = (p >> 3) & 0xfc;
            out[2] = (p << 3) & 0xf8;
        } else {
            /* ABGR + R/B switch = bytes R,G,B,A (real J100H) */
            out[0] = in[x * 4 + (swap ? 0 : 2)];
            out[1] = in[x * 4 + 1];
            out[2] = in[x * 4 + (swap ? 2 : 0)];
            out[3] = in[x * 4 + 3];
        }
    }
}

static Layer get_layer(SprdDispcState *s, uint32_t r, bool osd)
{
    uint32_t *n = s->now, sz = n[(osd ? R_OSD_SIZE : R_IMG_SIZE) / 4];
    uint32_t xy = n[(osd ? R_OSD_XY : R_IMG_XY) / 4];
    Layer l = {
        .ctrl = n[r / 4], .y = n[r / 4 + 1], .uv = osd ? 0 : n[R_IMG_UV / 4],
        .w = sz & 0xfff, .h = sz >> 16 & 0xfff,
        .pitch = n[(osd ? R_OSD_PITCH : R_IMG_PITCH) / 4],
        .dx = xy & 0xfff, .dy = xy >> 16 & 0xfff,
    };

    if (!l.y) {
        l.ctrl = 0;
    }
    if ((l.ctrl & 1) && (l.dx + l.w > s->width || l.dy + l.h > s->height ||
                         l.pitch < l.w)) {
        if (!s->bad++) {
            error_report("dispc: layer %ux%u+%u+%u pitch %u does not fit",
                         l.w, l.h, l.dx, l.dy, l.pitch);
        }
        l.ctrl = 0;
    }
    return l;
}

static void sprd_dispc_gfx_update(void *opaque)
{
    SprdDispcState *s = opaque;
    uint32_t sz = s->now[R_SIZE_XY / 4], bg = s->now[R_BG / 4];
    uint32_t w = sz & 0xfff, h = (sz >> 16) & 0xfff;
    DisplaySurface *surf;
    Layer img, osd;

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
    if (surface_bits_per_pixel(surf) != 32) {
        return;
    }
    img = get_layer(s, R_IMG_CTRL, false);
    osd = get_layer(s, R_OSD_CTRL, true);

    for (uint32_t y = 0; y < h; y++) {
        uint32_t *dst = (uint32_t *)(surface_data(surf) +
                                     y * surface_stride(surf));

        for (uint32_t x = 0; x < w; x++) {
            dst[x] = rgb_to_pixel32(bg >> 16 & 255, bg >> 8 & 255, bg & 255);
        }
        if ((img.ctrl & 1) && y >= img.dy && y < img.dy + img.h) {
            layer_line(s, &img, y - img.dy, s->line);
            for (uint32_t x = 0; x < img.w; x++) {
                uint8_t *p = s->line + x * 4;

                dst[img.dx + x] = rgb_to_pixel32(p[0], p[1], p[2]);
            }
        }
        if ((osd.ctrl & 1) && y >= osd.dy && y < osd.dy + osd.h) {
            bool block = osd.ctrl & (1 << 2);
            bool premul = (osd.ctrl >> 16 & 3) == 2;

            layer_line(s, &osd, y - osd.dy, s->line);
            for (uint32_t x = 0; x < osd.w; x++) {
                uint8_t *p = s->line + x * 4;
                uint32_t *d = &dst[osd.dx + x], o = *d;
                unsigned a = block ? s->now[R_OSD_ALPHA / 4] & 255 : p[3];
                unsigned m = !block && premul ? 255 : a;

                *d = rgb_to_pixel32(
                    clamp8((p[0] * m + (o >> 16 & 255) * (255 - a)) / 255),
                    clamp8((p[1] * m + (o >> 8 & 255) * (255 - a)) / 255),
                    clamp8((p[2] * m + (o & 255) * (255 - a)) / 255));
            }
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
    case R_SHADOW ... R_SHADOW + 0x38:
        return s->now[(R_IMG_CTRL + off - R_SHADOW) / 4];
    case 0x100 ... 0x10c:       /* Y2R */
        return s->now[(0x60 + off - 0x100) / 4];
    case 0x110 ... 0x114:       /* timing */
        return s->now[(0x84 + off - 0x110) / 4];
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
    } else if (off < R_SHADOW) {
        s->regs[off / 4] = val;
        if (off == R_DPI_CTRL && (val & DPI_UPDATE) && (val & DPI_SW_ONLY)) {
            sprd_dispc_latch(s);
        }
    }
    sprd_dispc_update_irq(s);
}

/* AP_AHB's soft reset for this block */
void sprd_dispc_soft_reset(DeviceState *dev)
{
    SprdDispcState *s = SPRD_DISPC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->now, 0, sizeof(s->now));
    s->int_raw = 0;
    s->resets++;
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
    memset(s->now, 0, sizeof(s->now));
    s->int_raw = 0;
    s->frames = s->updates = s->bad = 0;
    qemu_set_irq(s->irq, 0);
    if (s->boot_fb) {
        /*
         * S-Boot hands over with the panel lit and layer OSD1 scanning a
         * 16bpp RGB565 frame (seen on a phone: 32bpp data came out doubled
         * and in false colours), at the address it passes as lcd_base.
         */
        s->regs[R_CTRL / 4] = 0xd1;      /* read on a phone */
        s->regs[R_RSTN / 4] = 1;
        s->regs[R_SIZE_XY / 4] = DEFAULT_H << 16 | DEFAULT_W;
        s->regs[R_OSD_CTRL / 4] = 2 << 8 | 5 << 4 | 1 << 2 | 1;
        s->regs[R_OSD_BASE / 4] = s->boot_fb;
        s->regs[R_OSD_SIZE / 4] = DEFAULT_H << 16 | DEFAULT_W;
        s->regs[R_OSD_PITCH / 4] = DEFAULT_W;
        /* the rest as read on a phone, with the white background */
        s->regs[R_OSD_ALPHA / 4] = 0xff;
        s->regs[R_BG / 4] = 0x00ffffff;
        s->regs[R_Y2R_Y / 4] = 0x00000100;
        s->regs[R_Y2R_U / 4] = 0x00800100;
        s->regs[R_Y2R_V / 4] = 0x00800100;
        s->regs[R_DPI_CTRL / 4] = 0x80;
        s->regs[0x84 / 4] = 0x05405a28;
        s->regs[0x88 / 4] = 0x01000c04;
        memcpy(s->now, s->regs, sizeof(s->now));
    }
    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              NANOSECONDS_PER_SECOND / (s->hz ? s->hz : 60));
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
    object_property_add_uint32_ptr(obj, "frames", &s->frames,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "updates", &s->updates,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "bad", &s->bad, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "resets", &s->resets,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "hz", &s->hz, OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "fault", &s->fault,
                                   OBJ_PROP_FLAG_READWRITE);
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
