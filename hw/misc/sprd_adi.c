/*
 * Spreadtrum ADI (Analog Digital Interface) master + SC2723S PMIC model.
 *
 * Matches arch/arm/mach-sc/adi.c in the j13g kernel:
 *   - Writes go straight to the 4K "ADI slave" window at 0x40038000; each
 *     PMIC register is 16 bits wide and sits on a 4-byte stride.
 *   - Reads are indirect: write the register's physical address to
 *     RD_CMD (+0x24), then poll RD_DATA (+0x28) until bit31 (busy) clears;
 *     RD_DATA[15:0] is the value and RD_DATA[30:16] echoes the address
 *     masked by a width derived from GSSI_CFG0 (+0x1c).
 *   - FIFO_STS (+0x2c) bit10 = write FIFO empty, bit11 = full.
 *
 * The SC2723S itself is a 16-bit register file with a few read-only
 * values: chip ID, an ADC that always completes, and an RTC that follows
 * the host clock.  On top of that it models what a kernel can hang or fail
 * on:
 *   - the interrupt block (0x380): masked/raw status and enables, output to
 *     GIC SPI 38;
 *   - the debounced EIC (0x100), input lines "eic" 0..15.  A write to TRIG
 *     arms a channel.  Once the input has matched IEV for the debounce time
 *     (at least 2 ms) DATA is updated, RIS is latched and the channel stops
 *     until it is triggered again;
 *   - ADC channels with the SM-J100H's wiring: 0 BAT_DET, 1 BAT_THM,
 *     2 THM_XO, 3 AP_THM;
 *   - the watchdog (0x40), which resets the machine when it expires;
 *   - power-off: DCDC_ARM and friends cut in LDO_DCDC_PD with the write
 *     protection key set.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/visitor.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "sysemu/sysemu.h"
#include "sysemu/runstate.h"
#include "hw/arm/sc8830.h"

OBJECT_DECLARE_SIMPLE_TYPE(SprdAdiState, SPRD_ADI)

#define ADI_GSSI_CFG0   0x1c
#define ADI_RD_CMD      0x24
#define ADI_RD_DATA     0x28
#define ADI_FIFO_STS    0x2c
#define FIFO_EMPTY      (1 << 10)

/*
 * GSSI_CFG0: [5:0] frame length, [15:11] data length.  The kernel computes
 * readback mask = (1 << (frame - data - 1 + 2)) - 1; 27/16 gives 0xfff,
 * wide enough for the 4K slave window and keeping RD_DATA bit31 clear.
 */
#define GSSI_CFG0_VAL   (27 | (16 << 11))
#define RDBACK_MASK     0xfff

#define ANA_NREGS       (0x1000 / 4)

/* SC2723S register offsets inside the slave window */
#define ANA_RTC_SEC     0x080
#define ANA_RTC_MIN     0x084
#define ANA_RTC_HOUR    0x088
#define ANA_RTC_DAY     0x08c
#define ANA_RTC_UPD     0x090   /* SEC, MIN, HOUR, DAY */
#define ANA_RTC_ALM     0x0a0
#define ANA_RTC_INT_EN  0x0b0
#define ANA_RTC_INT_RAW 0x0b4
#define ANA_RTC_INT_CLR 0x0b8
#define ANA_RTC_INT_MSK 0x0bc
#define ANA_RTC_ALM_VAL 0x0c0
#define ANA_RTC_SPG_UPD 0x0d4
#define RTC_INT_ALARM   (1 << 4)
#define ANA_ADC_DAT     0x34c
#define ANA_ADC_IRQ_STS 0x358
#define ANA_ADC_IRQ_RAW 0x35c
#define ANA_ADC_CH_CFG  0x304
#define ANA_WDG_LOAD_L  0x040
#define ANA_WDG_LOAD_H  0x044
#define ANA_WDG_CTRL    0x048
#define ANA_WDG_LOCK    0x060
#define WDG_KEY         0xe551
#define WDG_CNT_EN      (1 << 1)
#define WDG_NEW_VER     (1 << 2)
#define WDG_RST_EN      (1 << 3)
#define ANA_EIC_DATA    0x100
#define ANA_EIC_DMSK    0x104
#define ANA_EIC_IEV     0x114
#define ANA_EIC_IE      0x118
#define ANA_EIC_RIS     0x11c
#define ANA_EIC_MIS     0x120
#define ANA_EIC_IC      0x124
#define ANA_EIC_TRIG    0x128
#define ANA_EIC_CTRL0   0x140
#define ANA_EIC_NR      16
#define ANA_INT_MSK     0x380
#define ANA_INT_RAW     0x384
#define ANA_INT_EN      0x388
#define ANA_INT_SRC_EIC (1 << 5)
#define ANA_INT_SRC_RTC (1 << 2)
/* ANA_REGS_GLB (0x800), from __regs_ana_sc2723_glb.h */
#define ANA_LDO_DCDC_PD 0x810
#define ANA_DCDC_ARM_VOL 0xa04
#define ANA_CHIP_ID_LOW 0x93c
#define ANA_CHIP_ID_HI  0x940
#define ANA_WR_PROT     0x950
#define ANA_WR_PROT_KEY 0x6e7f
#define ANA_WR_PROT_ST  (1 << 15)

struct SprdAdiState {
    SysBusDevice parent_obj;
    MemoryRegion master;
    MemoryRegion slave;
    qemu_irq irq;

    uint32_t master_regs[0x1000 / 4];
    uint32_t rd_addr;
    uint16_t ana[ANA_NREGS];
    int64_t rtc_base;       /* host time (s) when the guest RTC was zero */

    uint16_t eic_in;        /* pin levels */
    uint16_t eic_armed;     /* triggered, waiting for a match */
    QEMUTimer *eic_timer[ANA_EIC_NR];
    struct { struct SprdAdiState *s; int n; } eic_ref[ANA_EIC_NR];
    QEMUTimer *wdg_timer;
    QEMUTimer *rtc_timer;   /* looks at the alarm every second */

    /* battery; tests change these with qom-set */
    uint16_t adc_thm;       /* thermistor reading, ADC channel 1 */
    uint16_t adc_headmic;   /* headset microphone, ADC channel 20 */
    uint16_t fgu_volt;      /* fuel gauge voltage reading */
    uint16_t fgu_curt;      /* fuel gauge current reading, 8192 is zero */
    bool chg_stop;          /* the charger is held off: the phone discharges */
    bool vddarm_stuck;      /* the CPU's voltage cannot be raised */
    uint16_t fgu_user;      /* survives a reset */
    int32_t cc_base;        /* charge counter when it was last rebased */
    int64_t cc_time;
};

#define ANA_EFS_DATA    0x204
#define ANA_EFS_BLOCK   0x20c
#define ANA_EFS_STATUS  0x214
#define ANA_FGU_START   0x500
#define ANA_FGU_VOLT    0x520
#define ANA_FGU_CURT    0x52c
#define ANA_FGU_SETH    0x550
#define ANA_FGU_SETL    0x554
#define ANA_FGU_CCH     0x568
#define ANA_FGU_CCL     0x56c
#define ANA_FGU_USER_SET 0x5a0
#define ANA_FGU_USER_CLR 0x5a4
#define ANA_FGU_USER_ST 0x5a8
#define FGU_IDLE_CURT   (8192 - 963)    /* 300 mA out of the battery */

/* one-time memory of a phone, as the vendor kernel logged it */
static uint8_t sprd_efuse(unsigned block)
{
    switch (block & 0x1f) {
    case 12: return (uint8_t)~0x33;
    case 13: return (uint8_t)~0x01;
    case 14: return (uint8_t)~0x3a;
    default: return 0xff;
    }
}

static uint16_t sprd_fgu_curt(SprdAdiState *s)
{
    return s->chg_stop ? FGU_IDLE_CURT : s->fgu_curt;
}

/* two samples a second, summed */
static int32_t sprd_fgu_count(SprdAdiState *s)
{
    int64_t ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) - s->cc_time;

    return s->cc_base + (int64_t)(sprd_fgu_curt(s) - 8192) * ms / 500;
}

static void sprd_fgu_rebase(SprdAdiState *s, int32_t count)
{
    s->cc_base = count;
    s->cc_time = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
}

static void sprd_chg_stop(void *opaque, int n, int level)
{
    SprdAdiState *s = opaque;

    sprd_fgu_rebase(s, sprd_fgu_count(s));
    s->chg_stop = level;
}

static void sprd_fgu_curt_set(Object *obj, Visitor *v, const char *name,
                              void *opaque, Error **errp)
{
    SprdAdiState *s = opaque;
    uint16_t val;

    if (visit_type_uint16(v, name, &val, errp)) {
        sprd_fgu_rebase(s, sprd_fgu_count(s));
        s->fgu_curt = val;
    }
}

static uint16_t *sprd_ana(SprdAdiState *s, uint32_t off)
{
    return &s->ana[off >> 2];
}

static uint16_t sprd_ana_int_raw(SprdAdiState *s)
{
    return ((*sprd_ana(s, ANA_EIC_RIS) & *sprd_ana(s, ANA_EIC_IE))
            ? ANA_INT_SRC_EIC : 0) |
           ((*sprd_ana(s, ANA_RTC_INT_RAW) & *sprd_ana(s, ANA_RTC_INT_EN))
            ? ANA_INT_SRC_RTC : 0);
}

static void sprd_ana_update_irq(SprdAdiState *s)
{
    qemu_set_irq(s->irq, (sprd_ana_int_raw(s) &
                          *sprd_ana(s, ANA_INT_EN)) != 0);
}

/* (re)start or stop channel n's debounce according to its input */
static void sprd_eic_check(SprdAdiState *s, int n)
{
    bool in = s->eic_in & (1u << n);
    bool iev = *sprd_ana(s, ANA_EIC_IEV) & (1u << n);

    if ((s->eic_armed & (1u << n)) && in == iev) {
        unsigned ms = *sprd_ana(s, ANA_EIC_CTRL0 + 4 * n) & 0xfff;

        timer_mod(s->eic_timer[n],
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + MAX(ms, 2));
    } else {
        timer_del(s->eic_timer[n]);
    }
}

static void sprd_eic_fire(void *opaque)
{
    SprdAdiState *s = *(SprdAdiState **)opaque;
    int n = container_of(opaque, typeof(s->eic_ref[0]), s)->n;
    uint16_t bit = 1u << n, *data = sprd_ana(s, ANA_EIC_DATA);

    s->eic_armed &= ~bit;
    *data = (*data & ~bit) | (s->eic_in & bit);
    *sprd_ana(s, ANA_EIC_RIS) |= bit;
    sprd_ana_update_irq(s);
}

static void sprd_eic_set(void *opaque, int n, int level)
{
    SprdAdiState *s = opaque;

    if (level) {
        s->eic_in |= 1u << n;
    } else {
        s->eic_in &= ~(1u << n);
    }
    sprd_eic_check(s, n);
}

static int64_t sprd_rtc_now(SprdAdiState *s)
{
    return qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND - s->rtc_base;
}

static void sprd_rtc_tick(void *opaque)
{
    SprdAdiState *s = opaque;
    int64_t now = sprd_rtc_now(s);

    if (now % 60 == s->ana[ANA_RTC_ALM >> 2] &&
        (now / 60) % 60 == s->ana[(ANA_RTC_ALM + 4) >> 2] &&
        (now / 3600) % 24 == s->ana[(ANA_RTC_ALM + 8) >> 2] &&
        now / 86400 == s->ana[(ANA_RTC_ALM + 12) >> 2]) {
        *sprd_ana(s, ANA_RTC_INT_RAW) |= RTC_INT_ALARM;
        sprd_ana_update_irq(s);
    }
    timer_mod(s->rtc_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 500);
}

static void sprd_wdg_expired(void *opaque)
{
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static void sprd_wdg_update(SprdAdiState *s)
{
    uint16_t ctrl = *sprd_ana(s, ANA_WDG_CTRL);
    uint32_t load = *sprd_ana(s, ANA_WDG_LOAD_H) << 16 |
                    *sprd_ana(s, ANA_WDG_LOAD_L);

    /* the "new version" bit is needed for the reset output to work */
    if ((ctrl & WDG_CNT_EN) && (ctrl & WDG_RST_EN) && (ctrl & WDG_NEW_VER) &&
        (s->ana[0x800 >> 2] & 4) && (s->ana[0x808 >> 2] & 4)) {  /* clocks */
        timer_mod(s->wdg_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  muldiv64(load, NANOSECONDS_PER_SECOND, 32768));
    } else {
        timer_del(s->wdg_timer);
    }
}

/* the microphone contact, if the codec powers it and connects the ADC to it */
static uint16_t sprd_headmic(SprdAdiState *s)
{
    uint16_t pmu0 = s->ana[0x600 >> 2], pmu1 = s->ana[0x604 >> 2];
    uint16_t hdt0 = s->ana[0x668 >> 2];

    if ((s->ana[0x800 >> 2] & 0x30) != 0x30 ||  /* AUD, HDT */
        (pmu0 & 0x2c0) != 0x280 ||              /* VB, bias, not asleep */
        (pmu1 & 0xe001) != 0xe001 ||            /* BG, IBIAS, VCM, HDT */
        (hdt0 & 0xf880) != 0x8800 ||            /* HEADMIC to the ADC */
        !(s->ana[ANA_ADC_CH_CFG >> 2] & 0x20)) {
        return 0;
    }
    return s->adc_headmic;
}

static uint16_t sprd_ana_read(SprdAdiState *s, uint32_t off)
{
    int64_t secs;

    off &= 0xffc;
    switch (off) {
    case ANA_CHIP_ID_HI:
        return 0x2723;
    case ANA_CHIP_ID_LOW:
        return 0xa000;
    case ANA_ADC_IRQ_RAW:
    case ANA_ADC_IRQ_STS:
        return 1;               /* every conversion completes at once */
    case ANA_ADC_DAT:
        switch (s->ana[ANA_ADC_CH_CFG >> 2] & 0x1f) {
        case 0:  return 0x0180; /* BAT_DET: battery present */
        case 1:  return s->adc_thm; /* BAT_THM */
        case 2:  return 0x0580; /* THM_XO */
        case 3:  return 0x0610; /* AP_THM */
        case 20: return sprd_headmic(s);
        default: return 0x0700; /* mid-scale (~3.8 V on VBATSENSE) */
        }
    case ANA_EFS_DATA:
        return sprd_efuse(s->ana[ANA_EFS_BLOCK >> 2]);
    case ANA_EFS_STATUS:
        return 0;
    case ANA_FGU_VOLT:
        /* 0xffff: broken, never the same value twice */
        return s->fgu_volt == 0xffff ? s->ana[ANA_FGU_VOLT >> 2]++
                                     : s->fgu_volt;
    case ANA_FGU_CURT:
        return sprd_fgu_curt(s);
    case ANA_FGU_CCH:
        return (uint32_t)sprd_fgu_count(s) >> 16;
    case ANA_FGU_CCL:
        return sprd_fgu_count(s);
    case ANA_FGU_USER_ST:
        return s->fgu_user;
    case ANA_INT_RAW:
        return sprd_ana_int_raw(s);
    case ANA_INT_MSK:
        return sprd_ana_int_raw(s) & s->ana[ANA_INT_EN >> 2];
    case ANA_EIC_MIS:
        return s->ana[ANA_EIC_RIS >> 2] & s->ana[ANA_EIC_IE >> 2];
    case ANA_RTC_INT_MSK:
        return s->ana[ANA_RTC_INT_RAW >> 2] & s->ana[ANA_RTC_INT_EN >> 2];
    case ANA_WR_PROT:
        return s->ana[off >> 2] == ANA_WR_PROT_KEY ? ANA_WR_PROT_ST : 0;
    case ANA_RTC_SEC: case ANA_RTC_MIN: case ANA_RTC_HOUR: case ANA_RTC_DAY:
        secs = qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND
               - s->rtc_base;
        switch (off) {
        case ANA_RTC_SEC:  return secs % 60;
        case ANA_RTC_MIN:  return (secs / 60) % 60;
        case ANA_RTC_HOUR: return (secs / 3600) % 24;
        default:           return secs / 86400;
        }
    default:
        return s->ana[off >> 2];
    }
}

static uint64_t sprd_adi_master_read(void *opaque, hwaddr off, unsigned size)
{
    SprdAdiState *s = opaque;

    switch (off) {
    case ADI_GSSI_CFG0:
        return GSSI_CFG0_VAL;
    case ADI_RD_DATA: {
        uint32_t paddr = s->rd_addr;
        uint32_t soff = paddr - SC8830_ADISLAVE_BASE;

        return ((paddr & RDBACK_MASK) << 16) | sprd_ana_read(s, soff);
    }
    case ADI_FIFO_STS:
        return FIFO_EMPTY;
    default:
        return s->master_regs[off >> 2];
    }
}

static void sprd_adi_master_write(void *opaque, hwaddr off, uint64_t val,
                                  unsigned size)
{
    SprdAdiState *s = opaque;

    if (off == ADI_RD_CMD) {
        s->rd_addr = val;
    }
    s->master_regs[off >> 2] = val;
}

static uint64_t sprd_adi_slave_read(void *opaque, hwaddr off, unsigned size)
{
    /* direct reads are not used by Linux, but make them coherent anyway */
    return sprd_ana_read(opaque, off);
}

/* Debug: SPRD_REGLOG=<file> logs every guest register write (ADI/PMIC here,
 * global register blocks in sprd_glb.c) as "<ns> <block> <offset> <value>". */
FILE *sprd_reglog_file(void);
FILE *sprd_reglog_file(void)
{
    static FILE *f;
    static bool init;

    if (!init) {
        const char *p = getenv("SPRD_REGLOG");
        init = true;
        f = p ? fopen(p, "w") : NULL;
    }
    return f;
}

static void sprd_adi_slave_write(void *opaque, hwaddr off, uint64_t val,
                                 unsigned size)
{
    SprdAdiState *s = opaque;
    FILE *lf = sprd_reglog_file();

    if (lf) {
        fprintf(lf, "%" PRId64 " adi %03x %04x\n",
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), (unsigned)(off & 0xffc),
                (unsigned)(val & 0xffff));
    }

    off &= 0xffc;
    switch (off) {
    case ANA_RTC_UPD: case ANA_RTC_UPD + 4:
    case ANA_RTC_UPD + 8: case ANA_RTC_UPD + 12: {
        /* the RTC driver programs the counter; rebase our host clock */
        static const int unit[] = { 1, 60, 3600, 86400 };
        int n = (off - ANA_RTC_UPD) / 4;

        s->rtc_base += ((int64_t)sprd_ana_read(s, ANA_RTC_SEC + 4 * n) -
                        (int64_t)(val & 0xffff)) * unit[n];
        *sprd_ana(s, ANA_RTC_INT_RAW) |= 1 << (8 + n);
        return;
    }
    case ANA_RTC_ALM: case ANA_RTC_ALM + 4:
    case ANA_RTC_ALM + 8: case ANA_RTC_ALM + 12:
        s->ana[off >> 2] = val;
        s->ana[(off - ANA_RTC_ALM + ANA_RTC_ALM_VAL) >> 2] = val;
        *sprd_ana(s, ANA_RTC_INT_RAW) |= 1 << (12 + (off - ANA_RTC_ALM) / 4);
        return;
    case ANA_RTC_SPG_UPD:
        s->ana[0x0d0 >> 2] = val;
        *sprd_ana(s, ANA_RTC_INT_RAW) |= 1 << 7;
        return;
    case ANA_RTC_INT_CLR:
        *sprd_ana(s, ANA_RTC_INT_RAW) &= ~val;
        sprd_ana_update_irq(s);
        return;
    case ANA_RTC_INT_RAW: case ANA_RTC_INT_MSK:
        return;
    case ANA_EIC_DATA: case ANA_EIC_RIS: case ANA_EIC_MIS:
    case ANA_INT_RAW: case ANA_INT_MSK:
    case ANA_CHIP_ID_LOW: case ANA_CHIP_ID_HI:
        return;                                     /* read only */
    case ANA_FGU_START:
        if (val & 1) {
            sprd_fgu_rebase(s, (uint32_t)s->ana[ANA_FGU_SETH >> 2] << 16 |
                               s->ana[ANA_FGU_SETL >> 2]);
        }
        return;
    case ANA_FGU_USER_SET:
        s->fgu_user |= val;
        return;
    case ANA_FGU_USER_CLR:
        s->fgu_user &= ~val;
        return;
    case ANA_EIC_IC:
        s->ana[ANA_EIC_RIS >> 2] &= ~val;
        sprd_ana_update_irq(s);
        return;
    case ANA_EIC_TRIG:
        s->eic_armed |= val;
        for (int n = 0; n < ANA_EIC_NR; n++) {
            if (val & (1u << n)) {
                sprd_eic_check(s, n);
            }
        }
        return;
    case ANA_WDG_LOAD_L: case ANA_WDG_LOAD_H: case ANA_WDG_CTRL:
        if (s->ana[ANA_WDG_LOCK >> 2] != WDG_KEY) {
            return;                                 /* locked */
        }
        s->ana[off >> 2] = val;
        sprd_wdg_update(s);
        return;
    case ANA_LDO_DCDC_PD:
        if (s->ana[ANA_WR_PROT >> 2] != ANA_WR_PROT_KEY) {
            return;                                 /* write protected */
        }
        s->ana[off >> 2] = val;
        if ((val & 0x7fff) == 0x7fff) {
            qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
        }
        return;
    }
    s->ana[off >> 2] = val;
    if (off == ANA_DCDC_ARM_VOL) {
        if (s->vddarm_stuck) {
            s->ana[off >> 2] = 0x60;
        }
        sprd_dvfs_note(2, s->ana[off >> 2]);
    }
    if (off == ANA_EIC_IEV) {
        for (int n = 0; n < ANA_EIC_NR; n++) {
            sprd_eic_check(s, n);
        }
    }
    if (off == ANA_EIC_IE || off == ANA_INT_EN || off == ANA_RTC_INT_EN) {
        sprd_ana_update_irq(s);
    }
}

static const MemoryRegionOps sprd_adi_master_ops = {
    .read = sprd_adi_master_read,
    .write = sprd_adi_master_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps sprd_adi_slave_ops = {
    .read = sprd_adi_slave_read,
    .write = sprd_adi_slave_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 2, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void sprd_adi_reset(DeviceState *dev)
{
    SprdAdiState *s = SPRD_ADI(dev);

    memset(s->master_regs, 0, sizeof(s->master_regs));
    memset(s->ana, 0, sizeof(s->ana));
    s->rd_addr = 0;
    s->eic_armed = 0;
    s->ana[ANA_EIC_DATA >> 2] = s->eic_in;
    s->ana[ANA_DCDC_ARM_VOL >> 2] = 0x80;   /* 1.0 V, as on a phone */
    sprd_dvfs_note(2, 0x80);
    for (int n = 0; n < ANA_EIC_NR; n++) {
        timer_del(s->eic_timer[n]);
    }
    timer_del(s->wdg_timer);
    timer_mod(s->rtc_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 500);
    qemu_irq_lower(s->irq);
    s->rtc_base = qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND;
}

static bool sprd_vddarm_get_stuck(Object *obj, Error **errp)
{
    return SPRD_ADI(obj)->vddarm_stuck;
}

static void sprd_vddarm_set_stuck(Object *obj, bool v, Error **errp)
{
    SPRD_ADI(obj)->vddarm_stuck = v;
}

static void sprd_adi_init(Object *obj)
{
    SprdAdiState *s = SPRD_ADI(obj);

    memory_region_init_io(&s->master, obj, &sprd_adi_master_ops, s,
                          "sprd-adi-master", 0x1000);
    memory_region_init_io(&s->slave, obj, &sprd_adi_slave_ops, s,
                          "sprd-adi-slave", 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->master);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->slave);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), sprd_eic_set, "eic", ANA_EIC_NR);
    qdev_init_gpio_in_named(DEVICE(obj), sprd_chg_stop, "chg-stop", 1);
    /* readings from the vendor kernel's log on a phone: 24.9 C, 3611 mV */
    s->adc_thm = 1639;
    s->fgu_volt = 0x9d6;
    s->fgu_curt = 0x240b;
    s->fgu_user = 0xffff;
    object_property_add_uint16_ptr(obj, "adc-thm", &s->adc_thm,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint16_ptr(obj, "adc-headmic", &s->adc_headmic,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint16_ptr(obj, "fgu-volt", &s->fgu_volt,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_bool(obj, "vddarm-stuck", sprd_vddarm_get_stuck,
                             sprd_vddarm_set_stuck);
    object_property_add(obj, "fgu-curt", "uint16", NULL, sprd_fgu_curt_set,
                        NULL, s);
    /* no charger (EIC 0); power (2) and volume down (10) read 0 at rest */
    s->eic_in = 0xffff & ~(1u << 0 | 1u << 2 | 1u << 10);
    for (int n = 0; n < ANA_EIC_NR; n++) {
        s->eic_ref[n].s = s;
        s->eic_ref[n].n = n;
        s->eic_timer[n] = timer_new_ms(QEMU_CLOCK_VIRTUAL, sprd_eic_fire,
                                       &s->eic_ref[n]);
    }
    s->rtc_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, sprd_rtc_tick, s);
    s->wdg_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sprd_wdg_expired, s);
}

static void sprd_adi_class_init(ObjectClass *oc, void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(oc), sprd_adi_reset);
}

static const TypeInfo sprd_adi_info = {
    .name = TYPE_SPRD_ADI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdAdiState),
    .instance_init = sprd_adi_init,
    .class_init = sprd_adi_class_init,
};

static void sprd_adi_register(void)
{
    type_register_static(&sprd_adi_info);
}
type_init(sprd_adi_register)
