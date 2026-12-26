/*
 * Spreadtrum SCX30G audio: DMA controller (as much as audio needs), VBC
 * sample buffers and the AUD converters, with the SC2723's analog part at the
 * end.
 *
 * Playback goes to the file named by the SPRD_AUDIO_OUT environment variable
 * as 16 bit stereo, but only as long as someone could hear it: every clock,
 * supply and amplifier on the way must be on.  "state" tells what is audible
 * and what is missing.  Capture delivers a sine of 1/50 of the sample rate if
 * a microphone path is open, and silence otherwise.
 *
 * After arch/arm/mach-sc/dma_r4p0.c and sound/soc/sprd of the 3.10 kernel.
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
#include <math.h>

OBJECT_DECLARE_SIMPLE_TYPE(SprdAudioState, SPRD_AUDIO)

#define FRAMES 160

typedef struct Chan {
    uint32_t r[16];
    uint32_t left;      /* bytes of the block still to do */
    bool loaded;
} Chan;

struct SprdAudioState {
    SysBusDevice parent_obj;
    MemoryRegion io[3];
    qemu_irq irq;
    QEMUTimer *tick[2];
    uint32_t glb[0x100 / 4], cid[64], aud[0x100 / 4], vbc[0x1000 / 4];
    Chan ch[33];
    FILE *out;
    uint64_t played, heard, captured, blocks;
    uint32_t errors, phase;
    int peak;
    int16_t air[FRAMES];        /* what the speaker does to the microphone */
    int64_t t_air;
    uint32_t line;              /* level at the line input, set by a test */
    uint32_t line_phase;
    char missing[160];
};

static uint32_t rd(hwaddr a)
{
    uint32_t v = 0;

    cpu_physical_memory_read(a, &v, 4);
    return le32_to_cpu(v);
}

static uint32_t ana(int off)
{
    return rd(SC8830_ADISLAVE_BASE + off) & 0xffff;
}

static void bad(SprdAudioState *s, const char *what)
{
    if (s->errors++ < 20) {
        error_report("audio: %s", what);
    }
}

static bool clocked(SprdAudioState *s, int which)
{
    if (which == 2 ? rd(0x20d00000) & (1 << 5) :
        rd(0x402e0000) & (which ? 1 << 19 : 1 << 18)) {
        return true;
    }
    bad(s, which == 2 ? "DMA register used without clock" :
           which ? "VBC register used without clock" :
           "AUD register used without clock");
    return false;
}

static void need(SprdAudioState *s, bool ok, const char *what)
{
    if (!ok && strlen(s->missing) + strlen(what) + 2 < sizeof(s->missing)) {
        strcat(s->missing, what);
        strcat(s->missing, ",");
    }
}

static void analog_common(SprdAudioState *s)
{
    s->missing[0] = 0;
    need(s, rd(0x402e0018) & 1, "26M");
    need(s, !(rd(0x402e0020) & 0xffff0), "owner");
    need(s, rd(0x402e0020) & (1 << 20), "audif");
    need(s, !(rd(0x402e3040) & 0x40), "wprot");
    need(s, ana(0x800) & 0x10, "module");
    need(s, (ana(0x804) & 3) == 3, "clk");
    need(s, (ana(0x600) & 0xb00) == 0xb00, "VB/VBO/OVP");
    need(s, (ana(0x604) & 0xfc00) == 0xfc00, "BG/VCM");
}

/* bits: 1 speaker, 2 earpiece, 4 headphones */
static int audible(SprdAudioState *s)
{
    int v = 0;
    uint32_t cdc2 = ana(0x624), cdc3 = ana(0x628), cdc7 = ana(0x638);

    analog_common(s);
    need(s, (s->aud[0] & 5) == 5, "DAC_EN");
    need(s, !(s->aud[3] & 0x8000), "digital mute");
    need(s, ana(0x68c) & 0x200, "link");
    need(s, (ana(0x61c) & 0x900) == 0x900, "DAC/DRV clk");
    need(s, cdc2 & 0x8000, "DACL");
    need(s, ana(0x644) & 0xe000, "DAC gain");
    if (s->missing[0]) {
        return 0;
    }
    /* the earpiece only uses the left converter */
    if ((cdc2 & 0x20) && (cdc7 & 0x2000) && (ana(0x64c) & 0xf000)) {
        v |= 2;
    }
    if (!(cdc2 & 0x4000) || !(ana(0x68c) & 0x800)) {
        need(s, v, "right channel");
        return v;
    }
    if ((cdc2 & 0x10) && (ana(0x634) & 0x3000) && (ana(0x648) & 0xf000) &&
        (ana(0x600) & 0xa000) == 0xa000) {
        v |= 1;
    }
    if ((cdc2 & 0x1c0) == 0x1c0 && (cdc7 & 0xc84) == 0xc84 &&
        (cdc3 & 0xf004) == 0xf004 && (ana(0x600) & 0x400) &&
        (ana(0x64c) & 0xff0)) {
        v |= 4;
    }
    need(s, v, "output");
    return v;
}

static bool hears(SprdAudioState *s)
{
    uint32_t c = ana(0x630), cdc1 = ana(0x620);

    analog_common(s);
    need(s, (s->aud[0] & 10) == 10, "ADC_EN");
    need(s, (ana(0x68c) & 0x1400) == 0x1400, "link");
    need(s, (ana(0x61c) & 0xc000) == 0x8000, "ADC clk");
    need(s, (cdc1 & 0x3300) == 0x3300, "PGA");
    need(s, !(cdc1 & 0xca8), "ADC pd/bypass");
    need(s, ((c & 0x8400) == 0x8400 && (ana(0x604) & 0x200)) ||
            ((c & 0x2100) == 0x2100 && (ana(0x600) & 0x80)) ||
            (c & 0x880) == 0x880, "mic");
    return !s->missing[0];
}

static void update_irq(SprdAudioState *s)
{
    uint32_t v = 0;

    for (int i = 1; i <= 32; i++) {
        if (s->ch[i].r[3] >> 16 & s->ch[i].r[3] & 0x1f) {
            v |= 1u << (i - 1);
        }
    }
    s->glb[0x14 / 4] = v;
    qemu_set_irq(s->irq, v != 0);
}

/* move one fragment; false if the channel did nothing */
static bool fragment(SprdAudioState *s, int uid, int16_t *buf, bool out)
{
    int n = s->cid[uid - 1] & 0x3f;
    Chan *c;
    uint32_t len, step;

    if (n < 25 || n > 32) {
        bad(s, "request without a full channel");
        return false;
    }
    c = &s->ch[n];
    if (!(c->r[2] & 1) || (c->r[0] & 1)) {
        return false;
    }
    if (!c->loaded) {
        bad(s, "channel without a list");
        return false;
    }
    len = c->r[6] & 0x1ffff;
    step = out ? c->r[9] & 0xffff : c->r[9] >> 16;
    if (len != FRAMES * 2 || (c->r[6] >> 28) != 5 || step != 4 ||
        !(c->r[6] & (1 << 20)) || !!(c->r[6] & (1 << 21)) != out) {
        bad(s, "fragment set up wrongly");
        return false;
    }
    for (int i = 0; i < FRAMES; i++) {
        uint32_t *a = &c->r[out ? 4 : 5];

        if (out) {
            uint16_t v;

            cpu_physical_memory_read(*a, &v, 2);
            buf[i] = le16_to_cpu(v);
        } else {
            uint16_t v = cpu_to_le16(buf[i]);

            cpu_physical_memory_write(*a, &v, 2);
        }
        *a += step;
    }
    c->left -= MIN(len, c->left);
    return true;
}

static void load(SprdAudioState *s, Chan *c)
{
    uint32_t ptr = c->r[12], node[12];

    cpu_physical_memory_read(ptr, node, sizeof(node));
    for (int i = 0; i < 12; i++) {
        c->r[4 + i] = le32_to_cpu(node[i]);
    }
    c->left = c->r[7] & 0x1ffff;
    c->loaded = true;
    if (!c->left || c->left % (FRAMES * 2) || c->r[8] != c->r[7]) {
        bad(s, "block length wrong");
    }
}

static void pair(SprdAudioState *s, int dir)
{
    int uid = dir ? 31 : 29;
    int16_t b[2][FRAMES] = { 0 };
    bool ok[2];

    if (dir) {
        bool on = hears(s);
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        for (int i = 0; i < FRAMES; i++) {
            b[0][i] = b[1][i] = !on ? 0 :
                now - s->t_air < 20 * SCALE_MS ? s->air[i] / 2 :
                8000 * sin(s->phase * M_PI / 25);
            s->phase = (s->phase + 1) % 50;
            /* 600 Hz left, 1200 Hz right at 48 kHz */
            if (on && (ana(0x630) & 0x880) == 0x880) {
                b[0][i] = s->line * sin(s->line_phase * M_PI / 40);
                b[1][i] = s->line * sin(s->line_phase * M_PI / 20);
                s->line_phase = (s->line_phase + 1) % 80;
            }
        }
    }
    for (int k = 0; k < 2; k++) {
        Chan *c = &s->ch[MIN(s->cid[uid - 1 + k], 32)];

        if ((c->r[2] & 0x11) == 0x11 && !c->loaded) {
            load(s, c);
        }
        ok[k] = fragment(s, uid + k, b[k], !dir);
        if (ok[k] && !c->left) {
            c->r[3] |= 2 << 16;
            s->blocks++;
            load(s, c);
        }
    }
    if (ok[0] != ok[1]) {
        bad(s, "only one channel runs");
    }
    if (dir) {
        s->captured += FRAMES;
    } else if (ok[0]) {
        int v = audible(s);

        s->played += FRAMES;
        if (v) {
            s->heard += FRAMES;
            if (v & 1) {
                memcpy(s->air, b[0], sizeof(s->air));
                s->t_air = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            }
        }
        for (int i = 0; i < FRAMES; i++) {
            int16_t f[2] = { v ? b[0][i] : 0, v ? b[1][i] : 0 };

            s->peak = MAX(s->peak, abs(f[0]));
            if (s->out) {
                fwrite(f, 4, 1, s->out);
            }
        }
        if (s->out) {
            fflush(s->out);
        }
    }
    update_irq(s);
}

static unsigned rate(SprdAudioState *s, int dir)
{
    static const unsigned r[16] = { 96000, 48000, 44100, 32000, 24000, 22050,
        16000, 12000, 11025, 9600, 8000 };

    return dir ? (s->aud[6] & 15) * 4000 : r[s->aud[3] & 15];
}

static bool running(SprdAudioState *s, int dir)
{
    uint32_t dma = dir ? 0x1800 : 0x6000, en = dir ? 0xc : 3;

    return (s->vbc[6] & 0x8000) && (s->vbc[6] & dma) == dma &&
           (s->vbc[0xc8 / 4] & en) == en;
}

static void kick(SprdAudioState *s)
{
    for (int d = 0; d < 2; d++) {
        if (!running(s, d)) {
            timer_del(s->tick[d]);
        } else if (!timer_pending(s->tick[d])) {
            if ((s->vbc[4] & 0xffff) != ((FRAMES - 1) << 8 | (FRAMES - 1))) {
                bad(s, "buffer size");
            }
            timer_mod(s->tick[d], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        }
    }
}

static void tick(SprdAudioState *s, int d)
{
    unsigned r = rate(s, d);

    if (!running(s, d) || !r) {
        return;
    }
    pair(s, d);
    timer_mod(s->tick[d], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              FRAMES * NANOSECONDS_PER_SECOND / r);
}

static void tick0(void *o) { tick(o, 0); }
static void tick1(void *o) { tick(o, 1); }

static uint64_t dma_read(void *o, hwaddr off, unsigned size)
{
    SprdAudioState *s = o;

    if (!clocked(s, 2)) {
        return 0;
    }
    if (off >= 0x2000 && off < 0x2100) {
        return s->cid[(off - 0x2000) / 4];
    }
    if (off >= 0x1000 && off < 0x1800) {
        uint32_t v = s->ch[(off - 0x1000) / 0x40 + 1].r[(off & 0x3f) / 4];

        /* paused at once */
        return (off & 0x3f) == 0 && (v & 1) ? v | 1 << 16 : v;
    }
    return off < 0x100 ? s->glb[off / 4] : 0;
}

static void dma_write(void *o, hwaddr off, uint64_t val, unsigned size)
{
    SprdAudioState *s = o;

    if (!clocked(s, 2)) {
        return;
    }
    if (off >= 0x2000 && off < 0x2100) {
        s->cid[(off - 0x2000) / 4] = val;
    } else if (off >= 0x1000 && off < 0x1800) {
        Chan *c = &s->ch[(off - 0x1000) / 0x40 + 1];
        int r = (off & 0x3f) / 4;

        if (r == 3) {
            c->r[3] = (c->r[3] & 0x1f0000 & ~(val >> 8 & 0x1f0000)) |
                      (val & 0x1f);
            update_irq(s);
            return;
        }
        if ((c->r[2] & 1) && r >= 4) {
            bad(s, "running channel changed");
        }
        if (r == 12) {
            c->loaded = false;
        }
        c->r[r] = val;
    } else if (off < 0x100) {
        s->glb[off / 4] = val;
    }
}

static uint64_t aud_read(void *o, hwaddr off, unsigned size)
{
    SprdAudioState *s = o;

    return clocked(s, 0) && off < 0x100 ? s->aud[off / 4] : 0;
}

static void aud_write(void *o, hwaddr off, uint64_t val, unsigned size)
{
    SprdAudioState *s = o;

    if (clocked(s, 0) && off < 0x100) {
        s->aud[off / 4] = val;
    }
}

static uint64_t vbc_read(void *o, hwaddr off, unsigned size)
{
    SprdAudioState *s = o;

    return clocked(s, 1) ? s->vbc[off / 4] : 0;
}

static void vbc_write(void *o, hwaddr off, uint64_t val, unsigned size)
{
    SprdAudioState *s = o;

    if (clocked(s, 1)) {
        s->vbc[off / 4] = val;
        kick(s);
    }
}

#define OPS(n) static const MemoryRegionOps n##_ops = { \
    .read = n##_read, .write = n##_write, .endianness = DEVICE_LITTLE_ENDIAN, \
    .valid = { .min_access_size = 4, .max_access_size = 4 } }
OPS(dma);
OPS(aud);
OPS(vbc);

static void sprd_audio_state(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    SprdAudioState *s = SPRD_AUDIO(obj);
    int a = running(s, 0) ? audible(s) : -1;
    g_autofree char *str = g_strdup_printf(
        "out=%d played=%" PRIu64 " heard=%" PRIu64 " captured=%" PRIu64
        " blocks=%" PRIu64 " peak=%d errors=%u missing=%s", a, s->played,
        s->heard, s->captured, s->blocks, s->peak, s->errors, s->missing);

    s->peak = 0;
    visit_type_str(v, name, &str, errp);
}

static void sprd_audio_init(Object *obj)
{
    SprdAudioState *s = SPRD_AUDIO(obj);
    const char *f = getenv("SPRD_AUDIO_OUT");

    memory_region_init_io(&s->io[0], obj, &aud_ops, s, "sprd-aud", 0x1000);
    memory_region_init_io(&s->io[1], obj, &vbc_ops, s, "sprd-vbc", 0x1000);
    memory_region_init_io(&s->io[2], obj, &dma_ops, s, "sprd-dma", 0x4000);
    for (int i = 0; i < 3; i++) {
        sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->io[i]);
    }
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->tick[0] = timer_new_ns(QEMU_CLOCK_VIRTUAL, tick0, s);
    s->tick[1] = timer_new_ns(QEMU_CLOCK_VIRTUAL, tick1, s);
    if (f) {
        s->out = fopen(f, "wb");
    }
    object_property_add_uint32_ptr(obj, "line", &s->line,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add(obj, "state", "str", sprd_audio_state, NULL, NULL,
                        NULL);
}

static const TypeInfo sprd_audio_info = {
    .name = TYPE_SPRD_AUDIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdAudioState),
    .instance_init = sprd_audio_init,
};

static void sprd_audio_register(void)
{
    type_register_static(&sprd_audio_info);
}
type_init(sprd_audio_register)
