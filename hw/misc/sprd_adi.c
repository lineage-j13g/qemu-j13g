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
 * the host clock.  Its interrupt output (GIC SPI 38) is exposed but never
 * asserted for now.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "sysemu/sysemu.h"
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
#define ANA_ADC_DAT     0x34c
#define ANA_ADC_IRQ_STS 0x358
#define ANA_ADC_IRQ_RAW 0x35c
#define ANA_CHIP_ID_LOW 0x8f8
#define ANA_CHIP_ID_HI  0x8fc

struct SprdAdiState {
    SysBusDevice parent_obj;
    MemoryRegion master;
    MemoryRegion slave;
    qemu_irq irq;

    uint32_t master_regs[0x1000 / 4];
    uint32_t rd_addr;
    uint16_t ana[ANA_NREGS];
    int64_t rtc_base;       /* host time (s) when the guest RTC was zero */
};

static uint16_t sprd_ana_read(SprdAdiState *s, uint32_t off)
{
    int64_t secs;

    off &= 0xffc;
    switch (off) {
    case ANA_CHIP_ID_HI:
        return 0x2723;
    case ANA_CHIP_ID_LOW:
        return 0xa001;
    case ANA_ADC_IRQ_RAW:
    case ANA_ADC_IRQ_STS:
        return 1;               /* every conversion completes at once */
    case ANA_ADC_DAT:
        return 0x0700;          /* mid-scale sample (~3.8 V battery) */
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
    if (off == ANA_RTC_SEC) {
        /* the RTC driver programs the counter; rebase our host clock */
        s->rtc_base = qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND
                      - (val & 0xffff);
    }
    s->ana[off >> 2] = val;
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
    s->rtc_base = qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND;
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
