/*
 * Spreadtrum SCX30G DSI link (Synopsys DWC MIPI DSI host 1.21a, second
 * generation D-PHY) with an S6D77A1 panel at its end.
 *
 * The point is to catch a driver that switches the display off and on in a
 * way the real parts would not follow: registers read as zero while a clock
 * is off, the PHY locks only with the PLL and range values the vendor tables
 * give, and the panel wants its reset pulse, its waits and its commands in
 * order.  Everything out of order is printed and counted in "errors".
 *
 * Timing and sequences: sprdfb/dsi_1_21a/ and the panel's device tree of the
 * vendor 3.10 kernel.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "qapi/visitor.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "exec/address-spaces.h"
#include "hw/arm/sc8830.h"

OBJECT_DECLARE_SIMPLE_TYPE(SprdDsiState, SPRD_DSI)

#define R_PWR_UP    0x04
#define R_MODE      0x34
#define R_CMD_MODE  0x68
#define R_HDR       0x6c
#define R_PLD       0x70
#define R_PKT       0x74
#define R_LPCLK     0x94
#define R_RSTZ      0xa0
#define R_IF_CFG    0xa4
#define R_STATUS    0xb0
#define R_TST0      0xb4
#define R_TST1      0xb8

struct SprdDsiState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t regs[0x100 / 4];
    /* PHY test interface */
    uint8_t phy[256], code, loop_hi;
    bool phy_lost;              /* powered down since it was set up */
    /* fault injection: 1 PHY never locks, 2 command FIFO stuck */
    uint32_t fault;
    /* long packet being collected */
    uint8_t pld[256];
    unsigned npld;
    /* panel */
    int rst;
    int64_t t_rst, t_ready;     /* no command before t_ready */
    bool reset_done, awake, shown;
    unsigned inits;
    uint32_t errors, offs, ons;
};

static uint32_t bus(hwaddr a)
{
    uint32_t v = 0;

    cpu_physical_memory_read(a, &v, 4);
    return le32_to_cpu(v);
}

static int64_t now_us(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1000;
}

static void G_GNUC_PRINTF(2, 3) oops(SprdDsiState *s, const char *fmt, ...)
{
    va_list ap;
    g_autofree char *m = NULL;

    va_start(ap, fmt);
    m = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    s->errors++;
    error_report("dsi: %s", m);
}

static bool host_clocked(void)
{
    return bus(0x20d00000) & 1;
}

static bool phy_powered(void)
{
    return !(bus(0x402e0024) & (1 << 12)) && (bus(0x20d03008) & 3) == 3;
}

/* lane rate in kHz, 0 if the settings do not belong together */
static uint32_t phy_rate(SprdDsiState *s)
{
    uint32_t n = s->phy[0x17] + 1;
    uint32_t m = ((s->phy[0x18] & 0x1f) | (s->loop_hi & 0x1f) << 5) + 1;
    uint32_t khz = 26000 / n * m;

    if ((s->phy[0x19] & 0x30) != 0x30 || (m & 1)) {
        return 0;
    }
    /* only the range this panel needs: 400 < rate <= 450 Mbit/s */
    if (khz > 400000 && khz <= 450999 && s->phy[0x44] == 0x06 << 1 &&
        s->phy[0x10] == 0x90 && s->phy[0x11] == 0x06 && s->phy[0x12] == 0xc4) {
        return khz;
    }
    return 0;
}

static bool phy_locked(SprdDsiState *s)
{
    return !(s->fault & 1) && phy_powered() && !s->phy_lost &&
           (s->regs[R_RSTZ / 4] & 7) == 7 && phy_rate(s) == 416000 &&
           (s->regs[R_IF_CFG / 4] & 3) == 1;
}

/* called by the display controller for each picture */
bool sprd_dsi_lit(void *opaque)
{
    SprdDsiState *s = opaque;

    if (!phy_powered()) {
        s->phy_lost = true;     /* settings do not survive power down */
    }
    return host_clocked() && phy_locked(s) && (s->regs[R_PWR_UP / 4] & 1) &&
           !(s->regs[R_MODE / 4] & 1) && (s->regs[R_LPCLK / 4] & 1) &&
           s->awake && s->shown;
}

static void panel_command(SprdDsiState *s, uint8_t type, const uint8_t *d,
                          unsigned len)
{
    int64_t t = now_us();

    if (s->rst) {
        oops(s, "command %02x while in reset", d[0]);
        return;
    }
    if (t < s->t_ready) {
        oops(s, "command %02x comes %d us too early", d[0],
             (int)(s->t_ready - t));
    }
    if ((s->regs[R_CMD_MODE / 4] & 0x01ffff00) != 0x01ffff00) {
        oops(s, "command %02x not in low power mode", d[0]);
    }
    if (type != (len == 1 ? 0x05 : len == 2 ? 0x15 : 0x39)) {
        oops(s, "command %02x with type %02x, length %u", d[0], type, len);
    }
    switch (d[0]) {
    case 0x11:
        if (s->reset_done && s->inits < 21) {
            oops(s, "woken with %u of 21 settings", s->inits);
        }
        s->awake = true;
        s->t_ready = t + 120000;
        break;
    case 0x10:
        if (s->shown) {
            oops(s, "sleep with the picture on");
        }
        s->awake = false;
        s->t_ready = t + 120000;
        s->offs++;
        break;
    case 0x28:
        s->shown = false;
        break;
    case 0x29:
        if (!s->awake) {
            oops(s, "picture on while asleep");
        }
        s->shown = true;
        s->ons++;
        break;
    default:
        s->inits++;
        break;
    }
}

static void phy_test(SprdDsiState *s, uint32_t old, uint32_t val)
{
    uint32_t in = s->regs[R_TST1 / 4];

    if (val & 1) {
        memset(s->phy, 0, sizeof(s->phy));
        s->loop_hi = 0;
        s->phy_lost = !phy_powered();
        return;
    }
    if ((old & 2) && !(val & 2) && (in & 0x10000)) {
        s->code = in;                       /* falling edge: address */
    } else if (!(old & 2) && (val & 2) && !(in & 0x10000)) {
        if (s->code == 0x18 && (in & 0x80)) {
            s->loop_hi = in;
        } else if ((in & 0x100ff) == in) {
            /* the first rising edge of a new access carries stale data */
            s->phy[s->code] = in;
        }
    }
}

static uint64_t dsi_read(void *opaque, hwaddr off, unsigned size)
{
    SprdDsiState *s = opaque;

    if (!host_clocked()) {
        oops(s, "register %#x read without clock", (int)off);
        return 0;
    }
    switch (off) {
    case 0:
        return 0x3132312a;
    case R_PKT:
        return s->fault & 2 ? 0x0a : 0x15;
    case R_STATUS:
        return phy_locked(s) ? 0x1ffd & ~2 : 0;
    default:
        return off < sizeof(s->regs) ? s->regs[off / 4] : 0;
    }
}

static void dsi_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SprdDsiState *s = opaque;
    uint32_t old;

    if (!host_clocked()) {
        oops(s, "register %#x written without clock", (int)off);
        return;
    }
    if (off >= sizeof(s->regs)) {
        return;
    }
    old = s->regs[off / 4];
    s->regs[off / 4] = val;
    switch (off) {
    case R_TST0:
        phy_test(s, old, val);
        break;
    case R_PLD:
        if (s->npld + 4 <= sizeof(s->pld)) {
            stl_le_p(s->pld + s->npld, val);
            s->npld += 4;
        }
        break;
    case R_HDR: {
        uint8_t type = val & 0x3f, sh[2] = { val >> 8, val >> 16 };

        if (!(s->regs[R_PWR_UP / 4] & 1) || !phy_locked(s) ||
            !(s->regs[R_MODE / 4] & 1)) {
            oops(s, "command %02x cannot leave: power %x, link %d, mode %x",
                 type == 0x39 ? s->pld[0] : sh[0], s->regs[R_PWR_UP / 4],
                 phy_locked(s), s->regs[R_MODE / 4]);
        } else if (type == 0x39) {
            unsigned len = val >> 8 & 0xffff;

            if (QEMU_ALIGN_UP(len, 4) != s->npld) {
                oops(s, "long packet of %u bytes with %u queued", len,
                     s->npld);
            }
            panel_command(s, type, s->pld, len);
        } else {
            panel_command(s, type, sh, type == 0x05 ? 1 : 2);
        }
        s->npld = 0;
        break;
    }
    }
}

static const MemoryRegionOps dsi_ops = {
    .read = dsi_read,
    .write = dsi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* panel reset pin, low = reset */
static void dsi_set_reset(void *opaque, int n, int level)
{
    SprdDsiState *s = opaque;
    int64_t t = now_us();

    if ((level == 0) == s->rst) {
        return;
    }
    s->rst = !level;
    if (s->rst) {
        s->t_rst = t;
    } else {
        if (t - s->t_rst < 10000) {
            oops(s, "reset pulse of only %d us", (int)(t - s->t_rst));
        }
        s->reset_done = true;
        s->awake = s->shown = false;
        s->inits = 0;
        s->t_ready = t + 120000;
    }
}

static void dsi_reset(DeviceState *dev)
{
    SprdDsiState *s = SPRD_DSI(dev);

    memset(s->regs, 0, sizeof(s->regs));
    /* what the boot loader leaves: 2 lanes at 416 Mbit/s, video running */
    s->regs[R_PWR_UP / 4] = 1;
    s->regs[0x08 / 4] = 0x0104;
    s->regs[0x10 / 4] = 5;
    s->regs[0x38 / 4] = 0x3f02;
    s->regs[0x3c / 4] = 480;
    s->regs[0x40 / 4] = 1;
    s->regs[0x48 / 4] = 60;
    s->regs[0x4c / 4] = 134;
    s->regs[0x50 / 4] = 1034;
    s->regs[0x54 / 4] = 4;
    s->regs[0x58 / 4] = 12;
    s->regs[0x5c / 4] = 16;
    s->regs[0x60 / 4] = 800;
    s->regs[R_LPCLK / 4] = 1;
    s->regs[R_RSTZ / 4] = 7;
    s->regs[R_IF_CFG / 4] = 0x1c01;
    s->phy[0x10] = 0x90;
    s->phy[0x11] = 0x06;
    s->phy[0x12] = 0xc4;
    s->phy[0x19] = 0x30;
    s->phy[0x44] = 0x0c;
    s->phy[0x18] = 15;
    s->phy_lost = false;
    s->rst = 0;
    s->reset_done = false;
    s->awake = s->shown = true;
    s->npld = 0;
}

static void dsi_get_state(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    SprdDsiState *s = SPRD_DSI(obj);
    g_autofree char *str = g_strdup_printf(
        "lit=%d errors=%u offs=%u ons=%u host=%d phy=%d inits=%u",
        sprd_dsi_lit(s), s->errors, s->offs, s->ons, host_clocked(),
        phy_powered(), s->inits);

    visit_type_str(v, name, &str, errp);
}

static void dsi_init(Object *obj)
{
    SprdDsiState *s = SPRD_DSI(obj);

    memory_region_init_io(&s->iomem, obj, &dsi_ops, s, TYPE_SPRD_DSI, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_in_named(DEVICE(obj), dsi_set_reset, "panel-reset", 1);
    object_property_add(obj, "state", "str", dsi_get_state, NULL, NULL, NULL);
    object_property_add_uint32_ptr(obj, "fault", &s->fault,
                                   OBJ_PROP_FLAG_READWRITE);
}

static void dsi_class_init(ObjectClass *oc, void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(oc), dsi_reset);
}

static const TypeInfo dsi_info = {
    .name = TYPE_SPRD_DSI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdDsiState),
    .instance_init = dsi_init,
    .class_init = dsi_class_init,
};

static void dsi_register(void)
{
    type_register_static(&dsi_info);
}
type_init(dsi_register)
