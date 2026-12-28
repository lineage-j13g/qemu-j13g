/*
 * Cameras of the J1: the two sensors on i2c0, and the camera interface of the
 * SoC (DCAM path 2, unscaled) with its CSI-2 receiver.
 *
 * Pictures are colour bars with a square that moves; the front camera has the
 * bars in reverse.  They only arrive if power, clocks, PHY and lanes are set
 * up as the sensor's mode needs; "why" says what is missing.
 *
 * The back camera's sensor controls its exposure and moves its lens.  "light"
 * is that of the scene, to which the phone's own lamp adds; "subject" is the
 * lens position at which it is sharp, beyond 1023 never.  The first picture
 * of a large mode leaves a note in "photo": how it was exposed and focused.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "exec/address-spaces.h"
#include "exec/memory.h"
#include "hw/i2c/i2c.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/arm/sc8830.h"
#include "qom/object.h"

static uint32_t rd(hwaddr a)
{
    return address_space_ldl_le(&address_space_memory, a,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

/* ---- sensors ---- */

OBJECT_DECLARE_SIMPLE_TYPE(J13gCamSensorState, J13G_CAM_SENSOR)

struct J13gCamSensorState {
    I2CSlave parent_obj;
    bool front;
    bool pin[3];            /* run, not reset, core supply */
    uint32_t page, w, h, writes, unknown;
    bool on;
    int n;
    uint8_t buf[4];
    uint16_t last;
    uint16_t param, value;      /* of the lens; of a register being read */
    bool locked, near_range, sharp, done, noted;
    int64_t busy_until;         /* the lens moves */
    bool searching;
    uint32_t window[4];
    uint32_t gain, light, subject, lens, searches;
    char *photo;
};

static int64_t now_ms(void)
{
    return qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
}

static bool sensor_lamp(void)
{
    Object *chg = object_property_get_link(qdev_get_machine(), "charger", NULL);

    return chg && (j13g_i2c_regs_peek(chg, 0x0f) & 3) == 1 &&
           j13g_i2c_regs_peek(chg, 0x12) & 0x1f;
}

/* 0 is black, 100 what the sensor aims at */
static int sensor_level(J13gCamSensorState *s)
{
    return MIN(255u, (s->light + (sensor_lamp() ? 40 : 0)) * s->gain / 16);
}

/* once for every picture */
static void sensor_expose(J13gCamSensorState *s)
{
    uint32_t light = MAX(1u, s->light + (sensor_lamp() ? 40 : 0));
    int want = MIN(200u, MAX(1u, 1600 / light));

    if (!s->locked) {
        int step = (want - (int)s->gain) / 2;

        s->gain += step ? step : want - (int)s->gain;
    }
}

static void sensor_lens_update(J13gCamSensorState *s)
{
    if (!s->searching || now_ms() < s->busy_until) {
        return;
    }
    s->searching = false;
    s->done = true;
    s->searches++;
    s->sharp = s->subject < 1024 && sensor_level(s) > 30 &&
               (s->param == 0x0400 || s->near_range || s->subject < 800);
    s->lens = s->sharp ? s->subject : 0;
}

static void sensor_lens(J13gCamSensorState *s, uint16_t cmd)
{
    sensor_lens_update(s);
    if (cmd == 0x0200) {
        s->lens = 0;
        s->busy_until = now_ms() + 80;
    } else if (cmd == 0xaf10) {
        if (now_ms() < s->busy_until) {
            error_report("j13g camera: focus started while the lens moves");
        }
        s->searching = true;
        s->done = s->sharp = false;
        s->busy_until = now_ms() + 600;
    }
}

static void sensor_reset(J13gCamSensorState *s)
{
    s->page = s->w = s->h = 0;
    s->on = false;
    s->locked = s->near_range = s->sharp = s->done = s->searching = false;
    s->busy_until = 0;
    s->gain = 16;
    s->lens = 0;
    memset(s->window, 0, sizeof(s->window));
}

static const char *sensor_dead(J13gCamSensorState *s)
{
    uint32_t ldo = rd(SC8830_ADI_BASE + 0x8814);

    if (ldo & (0x50 | (s->front ? 0 : 0x80))) {
        return "sensor supplies off";
    }
    if (!s->front && !s->pin[2]) {
        return "core supply off";
    }
    if (!s->pin[0] || !s->pin[1]) {
        return "sensor in standby or reset";
    }
    if (!(rd(SC8830_MMAHB_BASE + 8) & 4) ||
        rd(SC8830_MMCKG_BASE + 0x24) != 0x101) {
        return "no 24 MHz";
    }
    return NULL;
}

static void sensor_pin(void *opaque, int n, int level)
{
    J13gCamSensorState *s = opaque;

    s->pin[n] = level;
    if (!level) {
        sensor_reset(s);
    }
}

static void sensor_set(J13gCamSensorState *s)
{
    s->writes++;
    if (s->front) {
        uint8_t reg = s->buf[0], v = s->buf[1];

        if (reg == 0x03) {
            s->page = v;
        } else if (s->page == 0 && reg == 0x01) {
            s->on = !(v & 1);
        } else if (s->page == 0 && reg == 0x10) {
            s->w = v == 0x11 ? 640 : 1600;
            s->h = v == 0x11 ? 480 : 1200;
        } else if (reg == 0xff) {
            s->unknown++;           /* a delay, not a register */
        }
    } else {
        uint16_t reg = s->buf[0] << 8 | s->buf[1];
        uint16_t v = s->buf[2] | s->buf[3] << 8;

        if (reg == 0xffff) {
            s->page = v;
        } else if (reg == 0xdddd) {
            s->unknown++;
        } else if (s->page == 0x4000 && reg == 0x0100) {
            s->on = v & 1;
            s->noted = false;
        } else if (s->page == 0x4000 && reg == 0x034c) {
            s->w = v;
        } else if (s->page == 0x4000 && reg == 0x034e) {
            s->h = v;
        } else if (s->page == 0x4000 && reg == 0x3824) {
            s->param = bswap16(v);
        } else if (s->page == 0x4000 && reg == 0x3826) {
            sensor_lens(s, bswap16(v));
        } else if (s->page == 0x2000 && reg == 0x02e0) {
            s->locked = bswap16(v) == 0x4541;
        } else if (s->page == 0x2000 && reg == 0x2c0a) {
            s->near_range = bswap16(v) == 0x0008;
        } else if (s->page == 0x2000 && reg == 0x05d4) {
            s->done = s->sharp = false;
        } else if (s->page == 0x2000 && reg >= 0x07c4 && reg <= 0x07ca) {
            s->window[(reg - 0x07c4) / 2] = v;  /* sent low byte first */
        }
    }
}

static int sensor_event(I2CSlave *i2c, enum i2c_event event)
{
    J13gCamSensorState *s = J13G_CAM_SENSOR(i2c);

    if (event == I2C_START_RECV && !s->front && s->n == 2) {
        uint16_t reg = s->buf[0] << 8 | s->buf[1];

        sensor_lens_update(s);
        s->value = 0;
        if (s->page == 0x4000 && reg == 0x484c) {
            s->value = now_ms() < s->busy_until ? 0x8000 : 0;
        } else if (s->page == 0x2000 && reg == 0x05d4) {
            s->value = s->done << 8 | s->sharp << 9;
        } else if (s->page == 0x2000 && reg == 0x02ec) {
            s->value = s->gain << 8;
        } else if (s->page == 0x2000 && reg == 0x1272) {
            s->value = 0x3217;
        } else if (s->page == 0x2000 && (reg == 0x062a || reg == 0x062c)) {
            s->value = 0xd200;
        } else {
            error_report("j13g camera: reading %#x on page %#x", reg, s->page);
        }
    }
    if (event == I2C_START_SEND || event == I2C_START_RECV) {
        s->n = 0;
        return sensor_dead(s) ? -1 : 0;
    }
    return 0;
}

static int sensor_send(I2CSlave *i2c, uint8_t data)
{
    J13gCamSensorState *s = J13G_CAM_SENSOR(i2c);

    s->buf[s->n++ & 3] = data;
    if (s->n == (s->front ? 2 : 4)) {
        sensor_set(s);
    }
    return 0;
}

static uint8_t sensor_recv(I2CSlave *i2c)
{
    J13gCamSensorState *s = J13G_CAM_SENSOR(i2c);

    if (!s->front) {
        return s->n++ ? s->value : s->value >> 8;
    }
    return s->buf[0] == 4 ? 0xb4 : 0;
}

static char *sensor_get_photo(Object *obj, Error **errp)
{
    return g_strdup(J13G_CAM_SENSOR(obj)->photo);
}

static void sensor_init(Object *obj)
{
    J13gCamSensorState *s = J13G_CAM_SENSOR(obj);

    qdev_init_gpio_in(DEVICE(obj), sensor_pin, 3);
    s->light = 60;
    s->subject = 300;
    s->gain = 16;
    s->photo = g_strdup("");
    object_property_add_uint32_ptr(obj, "light", &s->light,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "subject", &s->subject,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "gain", &s->gain, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "lens", &s->lens, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "searches", &s->searches,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_str(obj, "photo", sensor_get_photo, NULL);
    object_property_add_uint32_ptr(obj, "writes", &s->writes,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "unknown", &s->unknown,
                                   OBJ_PROP_FLAG_READ);
}

static Property sensor_props[] = {
    DEFINE_PROP_BOOL("front", J13gCamSensorState, front, false),
    DEFINE_PROP_END_OF_LIST(),
};

static void sensor_class_init(ObjectClass *oc, void *data)
{
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = sensor_event;
    k->send = sensor_send;
    k->recv = sensor_recv;
    device_class_set_props(DEVICE_CLASS(oc), sensor_props);
}

/* ---- camera interface ---- */

OBJECT_DECLARE_SIMPLE_TYPE(SprdDcamState, SPRD_DCAM)

struct SprdDcamState {
    SysBusDevice parent_obj;
    MemoryRegion mr, csi_mr;
    qemu_irq irq;
    QEMUTimer *timer;
    J13gCamSensorState *back, *front;
    uint32_t regs[0x1000 / 4], csi[0x40 / 4];
    uint8_t phy[2][256], code;      /* test registers of the two PHYs */
    uint32_t addr[2];               /* in use, as copied from the registers */
    uint32_t sts, skip, count, errors, fault, pictures;
    bool busy;
    const char *why;
};

#define R(off) (s->regs[(off) / 4])

static bool dcam_ok(SprdDcamState *s, hwaddr off, bool csi)
{
    const char *why = NULL;
    uint32_t eb, ckg;

    if (rd(SC8830_PMU_BASE + 0x1c) & (1 << 25)) {
        why = "power domain off";
    } else if (!(rd(SC8830_AONAPB_BASE) & (1 << 25))) {
        why = "MM_EB off";
    } else {
        eb = rd(SC8830_MMAHB_BASE);
        ckg = rd(SC8830_MMAHB_BASE + 8);
        if (!(eb & (1 << 6)) || (ckg & 0x180) != 0x180) {
            why = "bus clocks off";
        } else if (csi ? !(eb & 0x10) || (ckg & 3) != 3 :
                   !(eb & 1) || !(ckg & 8)) {
            why = "clocks off";
        } else if (rd(SC8830_MMAHB_BASE + 4) & (csi ? 0x20 : 0x383)) {
            why = "in reset";
        }
    }
    if (why) {
        s->errors++;
        error_report("j13g %s: access to 0x%x with %s",
                     csi ? "csi" : "dcam", (unsigned)off, why);
    }
    return !why;
}

static void dcam_irq(SprdDcamState *s)
{
    qemu_set_irq(s->irq, (s->sts & R(0x40)) != 0);
}

/* the sensor whose picture arrives, or NULL and the reason */
static J13gCamSensorState *dcam_source(SprdDcamState *s)
{
    uint32_t sel = rd(SC8830_MMAHB_BASE + 0xc) & 0x1f;
    bool front = sel == 0x0f;
    J13gCamSensorState *c = front ? s->front : s->back;
    int lanes = front ? 1 : 2;
    uint8_t range, settle;

    s->why = sensor_dead(c);
    if (s->why) {
        return NULL;
    }
    if (front ? c->w == 1600 : c->w != 1280) {
        range = front ? 0x25 : 0x18;
        settle = front ? 17 : 37;
    } else {
        range = front ? 0x22 : 0x15;
        settle = front ? 9 : 17;
    }
    if (rd(SC8830_MMCKG_BASE + 0x2c) != 2 || getenv("J13G_CAM_DEAD")) {
        /* 3 is 312 MHz from the modem's PLL: seen dead on a phone */
        s->why = "interface has no clock";
    } else if (!c->on) {
        s->why = "sensor does not send";
    } else if (sel != 0x0f && sel != 0x0c) {
        s->why = "no PHY selected";
    } else if (rd(SC8830_AONAPB_BASE + 0x24) & (front ? 0x800 : 0x400)) {
        s->why = "PHY powered down";
    } else if (!(s->csi[2] & 1) || !(s->csi[3] & 1) || !(s->csi[4] & 1)) {
        s->why = "receiver in reset";
    } else if ((s->csi[1] & 3) + 1 != lanes) {
        s->why = "wrong number of lanes";
    } else if (s->phy[front][0x44] != range << 1 ||
               s->phy[front][0x75] != (0x80 | settle) ||
               s->phy[front][0x34] != 0x14) {
        s->why = "PHY set for another rate";
    } else if ((R(0x128) & 0x1fe) != 0x140 || !(R(0) & 0x200)) {
        s->why = "capture set for something else";
    }
    return s->why ? NULL : c;
}

static void dcam_note(J13gCamSensorState *c)
{
    sensor_lens_update(c);
    g_free(c->photo);
    c->photo = g_strdup_printf("level=%d gain=%u lamp=%d locked=%d lens=%u "
                               "sharp=%d window=%u,%u,%u,%u",
                               sensor_level(c), c->gain, sensor_lamp(),
                               c->locked, c->lens,
                               ABS((int)c->lens - (int)c->subject) < 20,
                               c->window[0], c->window[1], c->window[2],
                               c->window[3]);
}

static void dcam_picture(SprdDcamState *s, bool front)
{
    static const uint8_t bars[8][3] = {
        { 235, 128, 128 }, { 210, 16, 146 }, { 170, 166, 16 }, { 145, 54, 34 },
        { 106, 202, 222 }, { 81, 90, 240 }, { 41, 240, 110 }, { 16, 128, 128 },
    };
    uint32_t w = R(0x2c) & 0xffff, h = R(0x2c) >> 16;
    g_autofree uint8_t *line = g_malloc(w), *uv = g_malloc(w);
    int level = front ? 100 : sensor_level(s->back);
    uint32_t side = w / 16, x0 = (s->count * side) % (w - side);

    for (uint32_t y = 0; y < h; y++) {
        for (uint32_t x = 0; x < w; x++) {
            const uint8_t *b = bars[front ? 7 - x * 8 / w : x * 8 / w];
            bool sq = y >= h / 2 && y < h / 2 + side && x >= x0 &&
                      x < x0 + side;

            line[x] = MIN(255, (sq ? 255 : b[0]) * level / 100);
            uv[x] = sq ? 128 : b[1 + (x & 1)];
        }
        address_space_write(&address_space_memory, s->addr[0] + y * w,
                            MEMTXATTRS_UNSPECIFIED, line, w);
        address_space_write(&address_space_memory, s->addr[1] + y * w,
                            MEMTXATTRS_UNSPECIFIED, uv, w);
    }
}

static void dcam_later(SprdDcamState *s, int ms)
{
    timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + ms);
}

static bool dcam_running(SprdDcamState *s)
{
    return (R(4) & 4) && (R(0) & 4);
}

static void dcam_tick(void *opaque)
{
    SprdDcamState *s = opaque;
    J13gCamSensorState *c;
    uint32_t size;
    bool big;

    if (!dcam_running(s)) {
        s->busy = false;
        return;
    }
    c = dcam_source(s);
    big = c && c->w > 1600;
    if (!c) {
        s->busy = false;
        dcam_later(s, 66);
        return;
    }
    if (s->busy) {                  /* the end of a picture */
        s->busy = false;
        if (s->fault) {
            s->fault--;
            s->sts |= 1 << 9;
        } else {
            dcam_picture(s, c->front);
            if (!c->front) {
                if (big && !c->noted) {
                    c->noted = true;
                    dcam_note(c);
                }
                sensor_expose(c);
            }
            s->pictures++;
            s->sts |= 1 << 8;
        }
        dcam_later(s, 16);
    } else {
        s->count++;
        size = (c->w - 1) | (c->h - 1) << 16;
        if (s->skip) {
            s->skip--;
        } else if (R(0x134) != size || R(0x28) != (c->w | c->h << 16)) {
            s->why = "wrong size";
            s->sts |= 1 << 11;
        } else if (!(R(0x24) & (1 << 20)) || R(0x2c) != R(0x34) ||
                   R(0x6c) != 0xc1400 || (R(0x24) & 0xff)) {
            s->why = "scaler or byte order";
        } else {
            if (R(4) & (1 << 13)) {
                s->addr[0] = R(0x5c);
                s->addr[1] = R(0x60);
                R(4) &= ~(1 << 13);
            }
            if (s->addr[0] < SC8830_DDR_BASE || s->addr[1] < SC8830_DDR_BASE) {
                s->errors++;
                error_report("j13g dcam: no buffer");
            } else {
                s->busy = true;
                s->sts |= 1 << 20;
            }
        }
        dcam_later(s, big ? 150 : 50);
    }
    dcam_irq(s);
}

static uint64_t dcam_read(void *opaque, hwaddr off, unsigned size)
{
    SprdDcamState *s = opaque;

    if (!dcam_ok(s, off, false)) {
        return 0;
    }
    switch (off) {
    case 0x3c:
        return s->sts & R(0x40);
    case 0x48:
        return s->sts;
    case 0x70:
        return R(off) | (s->busy && !(R(off) & 0x60) ? 0x40001 : 0);
    default:
        return R(off);
    }
}

static void dcam_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SprdDcamState *s = opaque;
    bool was = dcam_running(s);

    if (!dcam_ok(s, off, false)) {
        return;
    }
    if (off == 0x44) {
        s->sts &= ~val;
    } else {
        R(off) = val;
    }
    if (off == 0x04 && (val & (1 << 12))) {
        s->addr[0] = R(0x5c);
        s->addr[1] = R(0x60);
        R(4) &= ~((1 << 12) | (1 << 16));
    }
    if (off == 0x12c) {
        s->skip = val & 15;
    }
    if (dcam_running(s) && !was) {
        s->busy = false;
        dcam_later(s, 30);
    } else if (!dcam_running(s) && was) {
        s->busy = false;
        timer_del(s->timer);
    }
    dcam_irq(s);
}

static uint64_t csi_read(void *opaque, hwaddr off, unsigned size)
{
    SprdDcamState *s = opaque;

    if (!dcam_ok(s, off, true)) {
        return 0;
    }
    return off == 0 ? 0x3130332a : off < 0x40 ? s->csi[off / 4] : 0;
}

static void csi_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SprdDcamState *s = opaque;
    uint32_t old, sel = rd(SC8830_MMAHB_BASE + 0xc) & 0x1f;

    if (!dcam_ok(s, off, true) || off >= 0x40) {
        return;
    }
    old = s->csi[off / 4];
    s->csi[off / 4] = val;
    if (off == 0x30) {
        bool en = s->csi[0x34 / 4] & (1 << 16);

        if ((old & 2) && !(val & 2) && en) {
            s->code = s->csi[0x34 / 4];     /* falling edge: which register */
        } else if (!(old & 2) && (val & 2) && !en) {
            s->phy[sel == 0x0f][s->code] = s->csi[0x34 / 4];
        }
        if (val & 1) {
            memset(s->phy[sel == 0x0f], 0, 256);
        }
    }
}

static const MemoryRegionOps dcam_ops = {
    .read = dcam_read,
    .write = dcam_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps csi_ops = {
    .read = csi_read,
    .write = csi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static char *dcam_get_why(Object *obj, Error **errp)
{
    return g_strdup(SPRD_DCAM(obj)->why ?: "");
}

static void dcam_init(Object *obj)
{
    SprdDcamState *s = SPRD_DCAM(obj);

    memory_region_init_io(&s->mr, obj, &dcam_ops, s, "sprd-dcam", 0x1000);
    memory_region_init_io(&s->csi_mr, obj, &csi_ops, s, "sprd-csi", 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mr);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->csi_mr);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, dcam_tick, s);
    object_property_add_link(obj, "back", TYPE_J13G_CAM_SENSOR,
                             (Object **)&s->back, object_property_allow_set_link,
                             OBJ_PROP_LINK_STRONG);
    object_property_add_link(obj, "front", TYPE_J13G_CAM_SENSOR,
                             (Object **)&s->front,
                             object_property_allow_set_link,
                             OBJ_PROP_LINK_STRONG);
    object_property_add_str(obj, "why", dcam_get_why, NULL);
    object_property_add_uint32_ptr(obj, "errors", &s->errors,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "fault", &s->fault,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "pictures", &s->pictures,
                                   OBJ_PROP_FLAG_READ);
}

static const TypeInfo camera_info[] = {
    {
        .name = TYPE_J13G_CAM_SENSOR,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(J13gCamSensorState),
        .instance_init = sensor_init,
        .class_init = sensor_class_init,
    }, {
        .name = TYPE_SPRD_DCAM,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(SprdDcamState),
        .instance_init = dcam_init,
    },
};
DEFINE_TYPES(camera_info)
