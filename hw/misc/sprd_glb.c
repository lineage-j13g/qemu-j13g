/*
 * Spreadtrum SC8830 "global" register blocks and the hardware spinlock.
 *
 * sprd-regs: a plain read/write register file used for the many clock,
 * power, pinmux and glue blocks (AON_APB, AP_AHB, AP_APB, PMU, AON/AP clock
 * generators, MM/GPU glue, efuse, DSI, ...).  Linux only needs them to
 * remember what was written, plus a handful of read-only status bits
 * ("PLL locked", "power domain on", chip IDs) which are provided per block
 * through the "kind" property.  Unknown accesses are logged with
 * -d unimp so missing status bits are easy to spot.
 *
 * sprd-hwspinlock: version 0x100 hardware spinlock as used by
 * drivers/hwspinlock/sci_hwspinlock.c and mach/arch_lock.h: reading a
 * token register returns 0 and takes the lock if it was free, non-zero if
 * it was taken; any write releases it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "hw/arm/sc8830.h"

OBJECT_DECLARE_SIMPLE_TYPE(SprdRegsState, SPRD_REGS)

typedef struct SprdRegQuirk {
    const char *kind;
    uint32_t offset;
    uint32_t set_on_read;   /* bits forced to 1 on read */
    uint32_t reset;         /* power-on value */
    uint32_t self_clear;    /* bits that read back as 0 after a write */
} SprdRegQuirk;

/*
 * Status bits and reset values the j13g kernel polls or checks.
 * Offsets/bits come from arch/arm/mach-sc/include/mach/chip_x30g/__regs_*.h
 */
static const SprdRegQuirk sprd_reg_quirks[] = {
    /*
     * AON_APB CHIP_ID (@0xfc): the kernel matches SCX35G_ALPHA_TAPOUT
     * (0x8730b000, mask 0xfffff000) for the scx30g "t-shark" family; 0 would
     * make it assume the SCX35 alpha tape-out and apply its workarounds.
     */
    { "aonapb", 0x00fc, 0, 0x8730b001 },
    /*
     * PLL configuration as S-Boot leaves it on a real SM-J100H (values from
     * the stock kernel's pm_print dump).  With zeros the clock driver reports
     * a 0 Hz CPU clock, cpufreq's ->get() fails and no governor ever runs.
     */
    { "aonapb", 0x3000, 0, 0x031000fa },     /* MPLL_CFG  (1200 MHz) */
    { "aonapb", 0x3004, 0, 0x03100029 },     /* DPLL_CFG */
    { "aonapb", 0x3070, 0, 0x2762746e },     /* MPLL_CFG1 */
    { "aonapb", 0x3074, 0, 0xc4ec445e },     /* DPLL_CFG1 */
    /* the boot loader leaves the GPU's bus clock on */
    { "aonapb", 0x0000, 0, 0x7e71df08 },
    /* CPU clock from MPLL, undivided; MPLL requested by the AP */
    { "ahb",    0x3000, 0, 0x00050206 },
    { "pmu",    0x0094, 0, 0x00000001 },
    /* memory controller: automatic power-down */
    { "ddrc",   0x0030, 0, 0x00000002 },
    /* the display is running: DSI, DISPC0 and the PHY clocks */
    { "ahb",    0x0000, 0, 0x0000211b },     /* read on a phone */
    { "ahb",    0x3008, 0, 0x00000003 },
    { "aonapb", 0x0004, 0, 0x00000800 },     /* DISP_EMC */
    /*
     * Synopsys DWC OTG core (drivers/usb/gadget/dwc_otg):
     * GSNPSID @0x40 = "OT" 2.93a; GRSTCTL @0x10: bit31 AHB idle, soft
     * reset / FIFO flush bits complete immediately; GHWCFG1..4 describe a
     * device-only core with 16 endpoints and dynamic FIFOs.
     */
    { "usb",    0x0040, 0, 0x4f54293a },
    { "usb",    0x0010, 0x80000000, 0, 0x000007f3 },
    { "usb",    0x0044, 0, 0x00000000 },
    { "usb",    0x0048, 0, 0x228dfd50 },
    { "usb",    0x004c, 0, 0x0e0e04e8 },     /* read on a phone */
    { "usb",    0x005c, 0, 0x0e300e0e },     /* read on a phone */
    /* CPU temperature: 37 C, as a phone showed */
    { "thm",    0x0060, 0, 819 },
    { "usb",    0x0050, 0, 0xdbf08030 },
    /*
     * FIFO size registers reset to the core's configured maximum depths,
     * which dwc_otg_set_param_*_fifo_size() check its parameters against:
     * GRXFSIZ 1024 words, GNPTXFSIZ 1024 @1024, DPTXFSIZ1..15 768 words.
     */
    { "usb",    0x0024, 0, 0x00000400 },
    { "usb",    0x0028, 0, 0x04000400 },
    { "usb",    0x0104, 0, 0x03000800 },
    { "usb",    0x0108, 0, 0x03000b00 },
    { "usb",    0x010c, 0, 0x03000e00 },
    { "usb",    0x0110, 0, 0x03001100 },
    { "usb",    0x0114, 0, 0x03001400 },
    { "usb",    0x0118, 0, 0x03001700 },
    { "usb",    0x011c, 0, 0x03001a00 },
    { "usb",    0x0120, 0, 0x03001d00 },
    { "usb",    0x0124, 0, 0x03002000 },
    { "usb",    0x0128, 0, 0x03002300 },
    { "usb",    0x012c, 0, 0x03002600 },
    { "usb",    0x0130, 0, 0x03002900 },
    { "usb",    0x0134, 0, 0x03002c00 },
    { "usb",    0x0138, 0, 0x03002f00 },
    { "usb",    0x013c, 0, 0x03003200 },
    { NULL }
};

struct SprdRegsState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t size;
    char *kind;
    uint32_t *regs;
    qemu_irq cpu_release[4];
    qemu_irq cpu_off[4];
    uint32_t (*standby_cb)(void *opaque);   /* "ahb": CA7_STANDBY_STATUS */
    void *standby_opaque;        /* "pmu": PD_CA7_Cn FORCE_SHUTDOWN raised */
    bool setclr;                /* +0x1000 set / +0x2000 clear aliases */    /* "ahb": CA7 core n leaves reset */
};

#define SPRD_REG_SET        0x1000
#define SPRD_REG_CLR        0x2000

/* AP_AHB CA7_RST_SET (@0x08): bit n holds Cortex-A7 core n in reset */
#define AHB_CA7_RST_SET     0x0008
/* AP_AHB CA7_STANDBY_STATUS (@0x3034): bit n = core n in WFI / powered off */
#define AHB_CA7_STANDBY     0x3034

static const SprdRegQuirk *sprd_regs_quirk(SprdRegsState *s, hwaddr off)
{
    if (!s->kind) {
        return NULL;
    }
    for (const SprdRegQuirk *q = sprd_reg_quirks; q->kind; q++) {
        if (q->offset == off && !strcmp(q->kind, s->kind)) {
            return q;
        }
    }
    return NULL;
}

/*
 * PMU_APB PWR_STATUS0_DBG (@0xbc on SC7727S): one 4-bit state per power
 * domain, 7 = shut down.  Derive it from each domain's FORCE_SHUTDOWN bit
 * (bit 25 of its PD_*_CFG) so clk-sc's MM-domain wait and platsmp's
 * powerdown_cpus() see the transition they poll for.
 */
#define PMU_PWR_STATUS0_DBG     0x00bc
#define PMU_PD_FORCE_SHUTDOWN   (1u << 25)

static uint32_t sprd_pmu_status0(SprdRegsState *s)
{
    static const struct { uint16_t cfg; uint8_t shift; } pd[] = {
        { 0x00,  0 },   /* CA7_TOP */
        { 0x04,  4 },   /* CA7_C0 */
        { 0x08,  8 },   /* CA7_C1 */
        { 0x0c, 12 },   /* CA7_C2 */
        { 0x10, 16 },   /* CA7_C3 */
        { 0x20, 24 },   /* GPU_TOP */
        { 0x1c, 28 },   /* MM_TOP */
    };
    uint32_t v = 0;

    for (unsigned i = 0; i < ARRAY_SIZE(pd); i++) {
        if (s->regs[pd[i].cfg >> 2] & PMU_PD_FORCE_SHUTDOWN) {
            v |= 7u << pd[i].shift;
        }
    }
    return v;
}

/*
 * CPU clock, PLL and voltage are only right in a certain order.  A phone that
 * gets it wrong hangs, sometimes; here every slip is counted.
 */
static struct {
    uint32_t ckg, mpll, vol;
    int64_t pll_ready;      /* ns */
    uint32_t changes, errors, max_khz, min_khz, gpu_errors;
} dvfs = { .ckg = 0x50206, .mpll = 0x2762746e, .vol = 0x80 };

static unsigned dvfs_pll_khz(uint32_t v)
{
    return (v & 0x3f) * 26000 + (((uint64_t)(v >> 12) * 26000) >> 20);
}

static unsigned dvfs_cpu_khz(void)
{
    unsigned khz;

    switch (dvfs.ckg & 7) {
    case 0: khz = 26000; break;
    case 3: khz = 768000; break;
    case 6: khz = dvfs_pll_khz(dvfs.mpll); break;
    default: return 0;
    }
    return khz / (((dvfs.ckg >> 4) & 7) + 1);
}

static void dvfs_error(const char *what)
{
    dvfs.errors++;
    error_report("j13g dvfs: %s (ckg %x mpll %x vddarm %x)", what, dvfs.ckg,
                 dvfs.mpll, dvfs.vol);
}

void sprd_dvfs_note(int what, uint32_t val)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    unsigned khz, uv;

    switch (what) {
    case 0:
        if ((val & 7) == 6 && (dvfs.ckg & 7) != 6 && now < dvfs.pll_ready) {
            dvfs_error("MPLL selected before it had locked");
        }
        dvfs.changes += val != dvfs.ckg;
        dvfs.ckg = val;
        break;
    case 1:
        if (val != dvfs.mpll) {
            int step = abs((int)dvfs_pll_khz(val) -
                           (int)dvfs_pll_khz(dvfs.mpll));

            if ((dvfs.ckg & 7) == 6) {
                dvfs_error("MPLL changed while the CPU runs from it");
            }
            if ((val ^ dvfs.mpll) & 0xfc0) {
                dvfs_error("other bits of MPLL_CFG1 changed");
            }
            dvfs.pll_ready = now + step / 2;      /* 50 us/100 MHz */
        }
        dvfs.mpll = val;
        break;
    case 2:
        if (abs((int)(val & 0x3ff) - (int)(dvfs.vol & 0x3ff)) > 8) {
            dvfs_error("voltage jumped by more than 25 mV");
        }
        dvfs.vol = val;
        break;
    }
    khz = dvfs_cpu_khz();
    uv = 600000 + (dvfs.vol & 0x3ff) * 3125;
    if (!khz || khz > 1200000 ||
        uv < (khz > 1000000 ? 1000000 : 900000) || uv > 1000000) {
        dvfs_error("clock and voltage do not fit");
    }
    dvfs.max_khz = MAX(dvfs.max_khz, khz);
    dvfs.min_khz = dvfs.min_khz ? MIN(dvfs.min_khz, khz) : khz;
}

static char *sprd_dvfs_get(Object *obj, Error **errp)
{
    return g_strdup_printf("khz=%u uv=%u changes=%u errors=%u min=%u max=%u "
                           "gpu_errors=%u",
                           dvfs_cpu_khz(), 600000 + (dvfs.vol & 0x3ff) * 3125,
                           dvfs.changes, dvfs.errors, dvfs.min_khz,
                           dvfs.max_khz, dvfs.gpu_errors);
}

static SprdRegsState *glb_pmu, *glb_aon;

bool sprd_gpu_powered(void)
{
    return glb_pmu && glb_aon &&
           !(glb_pmu->regs[0x20 >> 2] & PMU_PD_FORCE_SHUTDOWN) &&
           (glb_aon->regs[0] & (1u << 27));
}

/*
 * The GPU's clock selector.  208 and 312 MHz come from the modem's CPLL and
 * 460.8 MHz from its WPLL, which nobody starts here: no clock at all.
 */
static SprdRegsState *glb_gpu;

bool sprd_gpu_clocked(void)
{
    uint32_t sel = glb_gpu ? glb_gpu->regs[4 >> 2] & 7 : 0;

    return sel == 0 || sel == 2 || sel == 3 || sel == 5;
}

static uint32_t gpu_power_cuts;

/* how often the GPU has lost its power, and with it its registers */
uint32_t sprd_gpu_power_cuts(void)
{
    return gpu_power_cuts;
}

static uint32_t mm_power_cuts;

/* the same for the multimedia block */
uint32_t sprd_mm_power_cuts(void)
{
    return mm_power_cuts;
}

static void sprd_gpuapb_check(SprdRegsState *s)
{
    if (s->kind && !strcmp(s->kind, "gpuapb")) {
        glb_gpu = s;
    }
    if (s->kind && !strcmp(s->kind, "gpuapb") && !sprd_gpu_powered()) {
        dvfs.gpu_errors++;
        error_report("j13g gpu: clock selector used without power");
    }
}

static uint64_t sprd_regs_read(void *opaque, hwaddr off, unsigned size)
{
    SprdRegsState *s = opaque;
    const SprdRegQuirk *q;
    uint32_t v;

    if (off + 4 > s->size) {
        return 0;
    }
    sprd_gpuapb_check(s);
    v = s->regs[off >> 2];
    if (s->kind && !strcmp(s->kind, "pmu") && off == PMU_PWR_STATUS0_DBG) {
        v = sprd_pmu_status0(s);
    }
    if (s->kind && !strcmp(s->kind, "ahb") && off == AHB_CA7_STANDBY) {
        v = s->standby_cb ? s->standby_cb(s->standby_opaque) : 0;
    }
    q = sprd_regs_quirk(s, off & ~3);
    if (q) {
        v |= q->set_on_read;
    }
    qemu_log_mask(LOG_UNIMP, "%s[%s]: read  0x%04" HWADDR_PRIx " = 0x%08x\n",
                  TYPE_SPRD_REGS, s->kind ? s->kind : "?", off, v);
    return v;
}

FILE *sprd_reglog_file(void);

static void sprd_regs_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    SprdRegsState *s = opaque;
    FILE *lf = sprd_reglog_file();

    if (lf) {
        fprintf(lf, "%" PRId64 " %s %05x %08x\n",
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), s->kind ? s->kind : "?",
                (unsigned)off, (unsigned)val);
    }

    const SprdRegQuirk *q;

    if (off + 4 > s->size) {
        return;
    }
    sprd_gpuapb_check(s);
    if (s->kind && !strcmp(s->kind, "ahb") && off >= 0x4000) {
        error_report("j13g: ahb registers at 0x3000 have no mirrors (%#x)",
                     (int)off);
        return;
    }
    if (s->setclr && off >= SPRD_REG_SET && off < SPRD_REG_CLR + SPRD_REG_SET) {
        /*
         * Global register blocks mirror every register at +0x1000 (write 1
         * to set) and +0x2000 (write 1 to clear); clk-sc and sci_glb_set()
         * use these for gates, resets and power-domain controls.
         */
        bool set = off < SPRD_REG_CLR;

        off &= SPRD_REG_SET - 1;
        /*
         * The vendor kernel uses the mirrors of the multimedia block for its
         * enable register only, and a phone's codec stayed off without that.
         */
        if (s->kind && !strcmp(s->kind, "mmahb") && off != 0) {
            return;
        }
        val = set ? s->regs[off >> 2] | val : s->regs[off >> 2] & ~val;
    }
    q = sprd_regs_quirk(s, off & ~3);
    if (q) {
        val &= ~q->self_clear;
    }
    qemu_log_mask(LOG_UNIMP, "%s[%s]: write 0x%04" HWADDR_PRIx " = 0x%08x\n",
                  TYPE_SPRD_REGS, s->kind ? s->kind : "?", off,
                  (uint32_t)val);
    if (s->kind && !strcmp(s->kind, "ahb") && off == 4 && (val & 2) &&
        !(s->regs[1] & 2)) {
        Object *dispc = object_property_get_link(qdev_get_machine(), "dispc",
                                                 NULL);

        if (dispc) {
            sprd_dispc_soft_reset(DEVICE(dispc));
        }
    }
    if (s->kind && !strcmp(s->kind, "ahb") && off == 0x3000) {
        sprd_dvfs_note(0, val);
    }
    if (s->kind && !strcmp(s->kind, "ahb") && off == 0x3004) {
        j13g_mcu_pause(val);
    }
    if (s->kind && !strcmp(s->kind, "aonapb") && off == 0x3070) {
        sprd_dvfs_note(1, val);
    }
    if (s->kind && !strcmp(s->kind, "pmu") && off >= 0x08 && off <= 0x10) {
        /* PD_CA7_C1..C3_CFG: platsmp powerdown_cpus() forcing a core off */
        unsigned n = off / 4 - 1;
        uint32_t raised = (uint32_t)val & ~s->regs[off >> 2];

        s->regs[off >> 2] = val;
        if (raised & PMU_PD_FORCE_SHUTDOWN) {
            qemu_irq_pulse(s->cpu_off[n]);
        }
        return;
    }
    if (s->kind && !strcmp(s->kind, "ahb") && off == AHB_CA7_RST_SET) {
        /*
         * arch/arm/mach-sc/platsmp.c: the kernel stores the entry point at
         * AHB+0x18+4n, asserts then de-asserts core n's reset here.  Tell
         * the machine on the falling edge so it can start that core.
         */
        uint32_t released = s->regs[off >> 2] & ~(uint32_t)val;

        s->regs[off >> 2] = val;
        for (int n = 1; n < 4; n++) {
            if (released & (1u << n)) {
                qemu_irq_pulse(s->cpu_release[n]);
            }
        }
        return;
    }
    if (s == glb_pmu && off == 0x20 && (val & PMU_PD_FORCE_SHUTDOWN) &&
        !(s->regs[off >> 2] & PMU_PD_FORCE_SHUTDOWN)) {
        gpu_power_cuts++;
    }
    if (s == glb_pmu && off == 0x1c && (val & PMU_PD_FORCE_SHUTDOWN) &&
        !(s->regs[off >> 2] & PMU_PD_FORCE_SHUTDOWN)) {
        mm_power_cuts++;
    }
    s->regs[off >> 2] = val;
}

static const MemoryRegionOps sprd_regs_ops = {
    .read = sprd_regs_read,
    .write = sprd_regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void sprd_regs_reset(DeviceState *dev)
{
    SprdRegsState *s = SPRD_REGS(dev);

    memset(s->regs, 0, s->size);
    for (const SprdRegQuirk *q = sprd_reg_quirks; q->kind; q++) {
        if (s->kind && !strcmp(q->kind, s->kind) && q->offset < s->size) {
            s->regs[q->offset >> 2] = q->reset;
        }
    }
    if (s->kind && !strcmp(s->kind, "ahb")) {
        dvfs.ckg = 0x50206;
    }
    if (s->kind && !strcmp(s->kind, "aonapb")) {
        dvfs.mpll = 0x2762746e;
        dvfs.pll_ready = 0;
    }
}

static void sprd_regs_realize(DeviceState *dev, Error **errp)
{
    SprdRegsState *s = SPRD_REGS(dev);

    if (!s->size || (s->size & 3)) {
        error_setg(errp, "sprd-regs: bad size 0x%x", s->size);
        return;
    }
    s->regs = g_new0(uint32_t, s->size / 4);
    if (s->kind && !strcmp(s->kind, "pmu")) {
        glb_pmu = s;
    }
    if (s->kind && !strcmp(s->kind, "aonapb")) {
        glb_aon = s;
    }
    memory_region_init_io(&s->iomem, OBJECT(dev), &sprd_regs_ops, s,
                          s->kind ? s->kind : TYPE_SPRD_REGS, s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    qdev_init_gpio_out_named(dev, s->cpu_release, "cpu-release", 4);
    qdev_init_gpio_out_named(dev, s->cpu_off, "cpu-off", 4);
}

void sprd_regs_set_standby_cb(DeviceState *dev,
                              uint32_t (*cb)(void *opaque), void *opaque)
{
    SprdRegsState *s = SPRD_REGS(dev);

    s->standby_cb = cb;
    s->standby_opaque = opaque;
}

static Property sprd_regs_props[] = {
    DEFINE_PROP_BOOL("set-clr-alias", SprdRegsState, setclr, false),
    DEFINE_PROP_UINT32("size", SprdRegsState, size, 0x1000),
    DEFINE_PROP_STRING("kind", SprdRegsState, kind),
    DEFINE_PROP_END_OF_LIST(),
};

/* for tests: offset << 16 | value, as if the hardware had changed it */
static void sprd_regs_poke(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    SprdRegsState *s = SPRD_REGS(obj);
    uint32_t val;

    if (visit_type_uint32(v, name, &val, errp) && (val >> 16) < s->size) {
        s->regs[val >> 18] = val & 0xffff;
    }
}

static void sprd_regs_class_init(ObjectClass *oc, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = sprd_regs_realize;
    object_class_property_add(oc, "poke", "uint32", NULL, sprd_regs_poke,
                              NULL, NULL);
    object_class_property_add_str(oc, "dvfs", sprd_dvfs_get, NULL);
    device_class_set_legacy_reset(dc, sprd_regs_reset);
    device_class_set_props(dc, sprd_regs_props);
}

static const TypeInfo sprd_regs_info = {
    .name = TYPE_SPRD_REGS,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdRegsState),
    .class_init = sprd_regs_class_init,
};

/* ------------------------------------------------------------------ */

OBJECT_DECLARE_SIMPLE_TYPE(SprdHwlockState, SPRD_HWLOCK)

#define HWLOCK_NUM      32
#define HWLOCK_TOKEN    0x800
#define HWLOCK_VERID    0xffc

struct SprdHwlockState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t taken;         /* bitmap */
};

static uint64_t sprd_hwlock_read(void *opaque, hwaddr off, unsigned size)
{
    SprdHwlockState *s = opaque;

    if (off == HWLOCK_VERID) {
        return 0x100;
    }
    if (off == 0x4) {                       /* TTLSTS: any lock busy */
        return s->taken != 0;
    }
    if (off == 0x8) {                       /* DTLSTS: detail */
        return s->taken;
    }
    if (off >= HWLOCK_TOKEN && off < HWLOCK_TOKEN + 4 * HWLOCK_NUM) {
        unsigned n = (off - HWLOCK_TOKEN) / 4;

        if (s->taken & (1u << n)) {
            return 1;                       /* busy */
        }
        s->taken |= 1u << n;                /* read-to-lock */
        return 0;
    }
    return 0;
}

static void sprd_hwlock_write(void *opaque, hwaddr off, uint64_t val,
                              unsigned size)
{
    SprdHwlockState *s = opaque;

    if (off == 0x0) {                       /* CLEAR: bitmap of locks */
        s->taken &= ~(uint32_t)val;
    } else if (off >= HWLOCK_TOKEN && off < HWLOCK_TOKEN + 4 * HWLOCK_NUM) {
        s->taken &= ~(1u << ((off - HWLOCK_TOKEN) / 4));
    }
}

static const MemoryRegionOps sprd_hwlock_ops = {
    .read = sprd_hwlock_read,
    .write = sprd_hwlock_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void sprd_hwlock_reset(DeviceState *dev)
{
    SPRD_HWLOCK(dev)->taken = 0;
}

static void sprd_hwlock_init(Object *obj)
{
    SprdHwlockState *s = SPRD_HWLOCK(obj);

    memory_region_init_io(&s->iomem, obj, &sprd_hwlock_ops, s,
                          TYPE_SPRD_HWLOCK, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static void sprd_hwlock_class_init(ObjectClass *oc, void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(oc), sprd_hwlock_reset);
}

static const TypeInfo sprd_hwlock_info = {
    .name = TYPE_SPRD_HWLOCK,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdHwlockState),
    .instance_init = sprd_hwlock_init,
    .class_init = sprd_hwlock_class_init,
};

static void sprd_glb_register(void)
{
    type_register_static(&sprd_regs_info);
    type_register_static(&sprd_hwlock_info);
}
type_init(sprd_glb_register)
