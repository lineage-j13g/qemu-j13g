/*
 * Samsung Galaxy J1 3G (SM-J100H, "j13g"): Spreadtrum SC7727S (sc8830 /
 * scx30g "t-shark") machine.
 *
 * Purpose: boot the j13g Linux 3.18 port (and its 3.10 stock kernel) with
 * serial console, framebuffer and eMMC/SD without hardware.  The memory map
 * and IRQ numbers come from include/hw/arm/sc8830.h, which documents where
 * each value was taken from in the kernel tree.
 *
 * Not emulated (left as logged dummy register blocks): modem/SIPC, Mali-400,
 * camera, VSP, audio, USB device, Wi-Fi/BT.  The guest still probes them;
 * they simply never see their hardware respond.
 *
 * Example:
 *   qemu-system-arm -M j13g -m 512M \
 *     -kernel zImage -dtb sprd-scx35_j13g_rev02.dtb -initrd ramdisk.cpio.gz \
 *     -drive if=sd,index=0,format=raw,file=emmc.img \
 *     -serial stdio -append "console=ttyS1,115200n8"
 * Interrupt mirror test: add -global sprd-intc.strict=on
 * Keys: monitor "sendkey home|volumeup|volumedown|power"; F12 = flip cover
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "hw/boards.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "qemu/main-loop.h"
#include "qemu/log.h"
#include "hw/qdev-properties.h"
#include "hw/arm/boot.h"
#include "hw/cpu/a15mpcore.h"
#include "hw/misc/unimp.h"
#include "hw/core/split-irq.h"
#include "hw/sd/sdhci.h"
#include "hw/sd/sd.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/bitbang_i2c.h"
#include "sysemu/device_tree.h"
#include "exec/address-spaces.h"
#include "sysemu/sysemu.h"
#include "sysemu/blockdev.h"
#include "sysemu/block-backend.h"
#include "target/arm/cpu.h"
#include "target/arm/arm-powerctl.h"
#include "exec/address-spaces.h"
#include "hw/arm/sc8830.h"

typedef struct J13gRegBlock {
    const char *kind;
    hwaddr base;
    uint32_t size;
} J13gRegBlock;

/*
 * Clock/power/glue blocks the kernel reads and writes during boot.  They
 * are plain register files (see hw/misc/sprd_glb.c) so values written can
 * be read back, which the vendor drivers rely on.
 */
static const J13gRegBlock j13g_reg_blocks[] = {
    { "dma0",    SC8830_DMA0_BASE,    0x4000 },
    { "usb",     SC8830_USB_BASE,     0x40000 },
    { "gsp",     SC8830_GSP_BASE,     0x1000 },
    { "ahb",     SC8830_AHB_BASE,     0x10000 },
    { "gspmmu",  SC8830_GSPMMU_BASE,  0x10000 },
    { "ddrc",    0x30000000,          0x1000 },
    { "pub",     SC8830_PUB_BASE,     0x10000 },
    { "audio",   SC8830_AUDIO_BASE,   0x2000 },
    { "i2c-aon", SC8830_I2C_AON_BASE, 0x1000 },
    { "eic",     SC8830_EIC_BASE,     0x1000 },
    { "efuse",   SC8830_EFUSE_BASE,   0x1000 },
    { "pwm",     SC8830_PWM_BASE,     0x1000 },
    { "wdg",     SC8830_WDG_BASE,     0x1000 },
    { "pin",     SC8830_PIN_BASE,     0x1000 },
    { "pmu",     SC8830_PMU_BASE,     0x10000 },
    { "aonckg",  SC8830_AONCKG_BASE,  0x1000 },
    { "aonapb",  SC8830_AONAPB_BASE,  0x10000 },
    { "thm",     SC8830_THM_BASE,     0x1000 },
    { "ca7wdg",  SC8830_CA7WDG_BASE,  0x1000 },
    { "gpuapb",  SC8830_GPUAPB_BASE,  0x1000 },
    { "mmahb",   SC8830_MMAHB_BASE,   0x4000 },
    { "mmckg",   SC8830_MMCKG_BASE,   0x1000 },
    { "apbckg",  SC8830_APBCKG_BASE,  0x1000 },
    { "apbreg",  SC8830_APBREG_BASE,  0x10000 },
};

static struct arm_boot_info j13g_binfo;

/*
 * Boot layout: the same as S-Boot's.  The kernel goes to the start of DDR,
 * which matters to kernels that work out their own load address (4.19's
 * AUTO_ZRELADDR rounds the PC down to 128 MiB), and the initrd goes to
 * 0x85500000.  QEMU's loader puts an initrd at half of the RAM size it is
 * told about, so tell it about twice that offset; j13g_modify_dtb() then
 * writes the real size into the device tree.
 */
#define J13G_INITRD_OFFSET  0x05500000

static uint32_t j13g_ram_size;

/* framebuffer area reserved by the stock device tree */
#define J13G_BOOT_FB        0x9effc000

static void j13g_modify_dtb(const struct arm_boot_info *info, void *fdt)
{
    g_autofree char *node = g_strdup_printf("/memory@%" PRIx64,
                                            (uint64_t)info->loader_start);

    qemu_fdt_setprop_sized_cells(fdt, node, "reg",
                                 1, SC8830_DDR_BASE, 1, j13g_ram_size);
}

/*
 * SC7727S cores report MPIDR 0x80000f0n (cluster 15), matching the
 * cpu@f00 / cpu@f01 nodes in the j13g DTS.
 */
#define J13G_MPIDR(n)   (0xf00 | (n))
#define J13G_CPU_JUMP   (SC8830_AHB_BASE + 0x18)   /* CPU_JUMP_VADDR, +4*n */

/*
 * Deep sleep.  Once the last core waits with everything set up for it, the
 * CPU cluster loses its power, and with it the GIC and all core registers.  An
 * interrupt that INTC lets through brings core 0 back at the reset vector.
 */
static DeviceState *j13g_gic, *j13g_intc;
static QEMUTimer *j13g_ds_timer;
static uint32_t j13g_pause;
static bool j13g_cluster_off;

static uint32_t j13g_reg(hwaddr a)
{
    return address_space_ldl_le(&address_space_memory, a,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static void j13g_ds_poll(void *opaque)
{
    CPUState *cs;

    if (j13g_cluster_off) {
        /* to test what happens when a phone does not wake up */
        if (sprd_intc_pending(j13g_intc) && !getenv("J13G_NO_WAKE")) {
            j13g_cluster_off = false;
            sprd_intc_resync(j13g_intc);
            arm_set_cpu_on(J13G_MPIDR(0), 0, 0, 1, false);
            return;
        }
    } else {
        if (!(j13g_pause & 4)) {
            return;
        }
        CPU_FOREACH(cs) {
            ARMCPU *cpu = ARM_CPU(cs);

            if (cs == first_cpu ? !cs->halted :
                                  cpu->power_state != PSCI_OFF) {
                goto again;
            }
        }
        if ((j13g_reg(0x402b0000) & 0x03000000) == 0x01000000 &&
            (j13g_reg(0x402b0004) & 0x03000000) == 0x01000000 &&
            /* seen on a phone: with the DMA controller on, nothing goes off */
            !(j13g_reg(SC8830_AHB_BASE) & (1 << 5)) &&
            !(j13g_reg(0x402b00e8) & 1) && (j13g_reg(0x402b0064) & 1) &&
            !sprd_intc_pending(j13g_intc)) {
            if (j13g_reg(0x402b006c) & 0x01000000) {
                error_report("j13g: RAM would lose its controller");
            }
            if (j13g_reg(0x20d03000) & 7) {
                error_report("j13g: CPU will wake up on a stopped PLL");
            }
            arm_set_cpu_off(J13G_MPIDR(0));
            device_cold_reset(j13g_gic);
            j13g_cluster_off = true;
        }
    }
again:
    timer_mod(j13g_ds_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS);
}

void j13g_mcu_pause(uint32_t val)
{
    j13g_pause = val;
    if (val & 4) {
        timer_mod(j13g_ds_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS);
    }
}

static QEMUBH *j13g_release_bh;
static unsigned j13g_release_pending;

/*
 * Runs outside the AHB register write, so reading CPU_JUMP back through
 * the bus doesn't trip QEMU's MMIO re-entrancy guard.
 */
static void j13g_release_bh_cb(void *opaque)
{
    unsigned pending = qatomic_xchg(&j13g_release_pending, 0);

    for (int n = 1; n < 4; n++) {
        uint32_t entry;
        int ret;

        if (!(pending & (1u << n))) {
            continue;
        }
        entry = address_space_ldl_le(&address_space_memory,
                                     J13G_CPU_JUMP + 4 * n,
                                     MEMTXATTRS_UNSPECIFIED, NULL);
        /* the boot ROM would jump straight to the kernel's holding pen */
        ret = arm_set_cpu_on(J13G_MPIDR(n), entry, 0, 1, false);
        qemu_log_mask(LOG_UNIMP, "j13g: release cpu%d @0x%08x -> %d\n",
                      n, entry, ret);
    }
}

/* AP_AHB CA7_STANDBY_STATUS: core in WFI, or its power domain is off */
static uint32_t j13g_ca7_standby(void *opaque)
{
    CPUState *cs;
    uint32_t v = 0;

    CPU_FOREACH(cs) {
        if (cs->cpu_index < 4 &&
            (cs->halted || ARM_CPU(cs)->power_state == PSCI_OFF)) {
            v |= 1u << cs->cpu_index;
        }
    }
    return v;
}

/* PMU forced core n's power domain off (CPU hotplug "kill") */
static void j13g_cpu_off(void *opaque, int n, int level)
{
    if (level) {
        int ret = arm_set_cpu_off(J13G_MPIDR(n));

        qemu_log_mask(LOG_UNIMP, "j13g: power off cpu%d -> %d\n", n, ret);
    }
}

static void j13g_cpu_release(void *opaque, int n, int level)
{
    if (level) {
        qatomic_or(&j13g_release_pending, 1u << n);
        qemu_bh_schedule(j13g_release_bh);
    }
}

static DeviceState *j13g_sysbus(const char *type, hwaddr base,
                                DeviceState *gic, int irq)
{
    DeviceState *dev = qdev_new(type);

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base);
    if (irq >= 0) {
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(gic, irq));
    }
    return dev;
}

static void j13g_timer(hwaddr base, DeviceState *gic, const int irqs[3])
{
    DeviceState *dev = j13g_sysbus(TYPE_SPRD_TIMER, base, gic, -1);

    for (int i = 0; i < 3; i++) {
        if (irqs[i] >= 0) {
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), i,
                               qdev_get_gpio_in(gic, irqs[i]));
        }
    }
}

static void j13g_sdhci(hwaddr base, DeviceState *gic, int irq, int unit,
                       const char *card_type)
{
    DeviceState *dev = qdev_new(TYPE_SYSBUS_SDHCI);
    DriveInfo *di;

    qdev_prop_set_uint8(dev, "sd-spec-version", 3);
    /*
     * UHS-I: makes HOST_CONTROL2 writable, so the vendor driver's 1.8V
     * signalling switch (needed by the 1.8V-only eMMC VCCQ) reads back OK.
     */
    qdev_prop_set_uint8(dev, "uhs", 1);
    /*
     * Like the real Spreadtrum host, report 3.3V, 3.0V and 1.8V: the j13g
     * DTS "host-caps-mask" then leaves 1.8V for eMMC and 3.0V for microSD
     * (QEMU's default lacks 3.0V, so the SD slot had no voltage at all).
     * It also claims SDR50, SDR104 and DDR50, which no board here can use.
     */
    qdev_prop_set_uint64(dev, "capareg", 0x7077834b4ULL);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, qdev_get_gpio_in(gic, irq));

    if (unit < 0) {                     /* the Wi-Fi chip */
        qdev_realize_and_unref(qdev_new("sdio-bcm43430"),
                               qdev_get_child_bus(dev, "sd-bus"),
                               &error_fatal);
        return;
    }
    di = drive_get(IF_SD, 0, unit);
    if (di) {
        DeviceState *card = qdev_new(card_type);

        qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                &error_fatal);
        qdev_realize_and_unref(card, qdev_get_child_bus(dev, "sd-bus"),
                               &error_fatal);
    }
}

/* GPIO lines the j13g DTS wires to I2C chips (gpio@f5220000 = d-gpio) */
#define J13G_GPIO_TSP_INT       82      /* bt432_ts "gpios" */
#define J13G_GPIO_MUIC_INT      149
#define J13G_GPIO_MUIC_SDA      150     /* i2c_gpio@2 */
#define J13G_GPIO_MUIC_SCL      151
#define J13G_GPIO_CHG_INT       153     /* SM5701 nINT */
#define J13G_GPIO_LCD_RST       103
#define J13G_GPIO_CHG_STOP      215     /* SM5701 nCHGEN */
#define J13G_GPIO_SD_DET        71      /* T_FLASH_DET */
#define J13G_GPIO_HW_REV2       166     /* HW_REV1 is 169, HW_REV0 170 */
#define J13G_GPIO_FLIP          167     /* DETECT_FLIPCOVER, hall IC U504 */
#define J13G_GPIO_EAR_DET       237     /* low with a plug in the socket */
#define J13G_GPIO_EAR_KEY       239     /* low while a headset button is down */
#define J13G_GPIO_PANEL_ESD     236     /* gen-panel-esd-gpio, active high */

static I2CSlave *j13g_i2c_regs(I2CBus *bus, uint8_t addr, const char *init,
                               bool word)
{
    DeviceState *dev = qdev_new(TYPE_J13G_I2C_REGS);

    if (init) {
        qdev_prop_set_string(dev, "init", init);
    }
    if (addr == 0x14) {
        qdev_prop_set_uint8(dev, "int-reg", 0x03);      /* INT_FLAG1 */
    }
    if (addr == 0x49) {
        qdev_prop_set_uint8(dev, "off-reg", 0x07);      /* STATUS2 */
        qdev_prop_set_uint8(dev, "off-mask", 0x08);     /* CHGON */
    }
    qdev_prop_set_bit(dev, "word", word);
    qdev_realize_and_unref(dev, BUS(bus), &error_fatal);
    i2c_slave_set_address(I2C_SLAVE(dev), addr);
    return I2C_SLAVE(dev);
}

/* a fixed name, so that tests can change registers with qom-set */
static void j13g_link(const char *name, void *obj)
{
    object_property_add_const_link(qdev_get_machine(), name, OBJECT(obj));
}

/*
 * I2C buses and the chips on them, per sprd-scx35_j13g_rev02.dts; the two
 * camera sensors on i2c0 are added in j13g_cameras().
 */
static I2CBus *j13g_i2c(DeviceState *gic, DeviceState *gpio, DeviceState *adi)
{
    I2CBus *bus[4];
    DeviceState *dev, *chg, *muic;

    for (int i = 0; i < 4; i++) {
        dev = j13g_sysbus(TYPE_SPRD_I2C, SC8830_I2C0_BASE + i * 0x100000,
                          gic, SC8830_IRQ_I2C0 + i);
        bus[i] = I2C_BUS(qdev_get_child_bus(dev, "i2c"));
    }

    /* i2c1: Zinitix BT432 touch @0x20, INT on GPIO 82 */
    dev = DEVICE(i2c_slave_create_simple(bus[1], TYPE_ZINITIX_BT432, 0x20));
    qdev_connect_gpio_out_named(dev, "int", 0,
                                qdev_get_gpio_in(gpio, J13G_GPIO_TSP_INT));

    /*
     * i2c2: K2HH accelerometer @0x1d: WHO_AM_I 0x41, CTRL4 auto-increment,
     * resting flat (+1 g on Z at +/-2 g full scale, 0x4000).
     * CM36672P proximity @0x60: SMBus word registers, nothing near.
     */
    j13g_link("accel", j13g_i2c_regs(bus[2], 0x1d, "0f=41,23=04,27=0f,2d=40",
                                     false));
    j13g_link("prox", j13g_i2c_regs(bus[2], 0x60, NULL, true));

    /*
     * i2c3: SM5701 charger/flash MFD @0x49, with the registers a phone had
     * after its boot loader, on a USB cable.  nCHGEN high turns CHGON off
     * and makes the battery discharge.
     */
    chg = DEVICE(j13g_i2c_regs(bus[3], 0x49,
                 "03=63,04=fc,05=ff,06=24,07=08,08=00,09=e4,0a=51,0b=00,"
                 "0c=23,0d=13,0e=0f,0f=1f,10=94,11=15,12=09,13=08,14=05,"
                 "15=08", false));
    j13g_link("charger", chg);
    dev = qdev_new(TYPE_SPLIT_IRQ);
    qdev_prop_set_uint32(dev, "num-lines", 2);
    qdev_realize_and_unref(dev, NULL, &error_fatal);
    qdev_connect_gpio_out(gpio, J13G_GPIO_CHG_STOP, qdev_get_gpio_in(dev, 0));
    qdev_connect_gpio_out(dev, 0, qdev_get_gpio_in_named(chg, "off", 0));
    qdev_connect_gpio_out(dev, 1, qdev_get_gpio_in_named(adi, "chg-stop", 0));
    qdev_connect_gpio_out_named(chg, "int", 0,
                                qdev_get_gpio_in(gpio, J13G_GPIO_CHG_INT));

    /*
     * SM5504 MUIC @0x14 on the bit-banged i2c_gpio@2 (SDA GPIO 150, SCL
     * 151), interrupt on 149: chip ID 0x01, ADC 0x1f (open), device type 1
     * 0x04: a computer, to match the charger.
     */
    dev = qdev_new(TYPE_GPIO_I2C);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    qdev_connect_gpio_out(gpio, J13G_GPIO_MUIC_SDA,
                          qdev_get_gpio_in(dev, BITBANG_I2C_SDA));
    qdev_connect_gpio_out(gpio, J13G_GPIO_MUIC_SCL,
                          qdev_get_gpio_in(dev, BITBANG_I2C_SCL));
    qdev_connect_gpio_out(dev, 0, qdev_get_gpio_in(gpio, J13G_GPIO_MUIC_SDA));
    muic = DEVICE(j13g_i2c_regs(I2C_BUS(qdev_get_child_bus(dev, "i2c")), 0x14,
                                "01=01,07=1f,0a=04", false));
    qdev_connect_gpio_out_named(muic, "int", 0,
                                qdev_get_gpio_in(gpio, J13G_GPIO_MUIC_INT));
    j13g_link("muic", muic);
    return bus[0];
}

/* SR541 @0x28 and SR200PC20 @0x20 with their standby, reset and supply pins */
static void j13g_cameras(DeviceState *gic, DeviceState *gpio, I2CBus *bus)
{
    static const struct {
        const char *name;
        uint8_t addr;
        int pins[3];
    } cams[] = {
        { "back", 0x28, { 188, 186, 165 } }, { "front", 0x20, { 187, 238, -1 } },
    };
    DeviceState *dcam = qdev_new(TYPE_SPRD_DCAM), *dev;

    for (int i = 0; i < 2; i++) {
        dev = qdev_new(TYPE_J13G_CAM_SENSOR);
        qdev_prop_set_bit(dev, "front", i);
        qdev_realize_and_unref(dev, BUS(bus), &error_fatal);
        i2c_slave_set_address(I2C_SLAVE(dev), cams[i].addr);
        for (int n = 0; n < 3; n++) {
            if (cams[i].pins[n] >= 0) {
                qdev_connect_gpio_out(gpio, cams[i].pins[n],
                                      qdev_get_gpio_in(dev, n));
            }
        }
        object_property_set_link(OBJECT(dcam), cams[i].name, OBJECT(dev),
                                 &error_fatal);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dcam), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dcam), 0, SC8830_DCAM_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(dcam), 1, 0x60c00000);
    sysbus_connect_irq(SYS_BUS_DEVICE(dcam), 0, qdev_get_gpio_in(gic, 45));
    j13g_link("dcam", dcam);
}

static void j13g_init(MachineState *machine)
{
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *iram0 = g_new(MemoryRegion, 1);
    MemoryRegion *iram1 = g_new(MemoryRegion, 1);
    DeviceState *dsi, *gic, *intc, *adi, *kpd, *dev, *gpio;
    unsigned ncpu = machine->smp.cpus;

    if (machine->ram_size > 1 * GiB) {
        error_report("j13g: at most 1 GiB of RAM is supported");
        exit(1);
    }

    /* 1. Cortex-A7 cores (CBAR -> private peripheral base) */
    for (unsigned n = 0; n < ncpu; n++) {
        Object *cpu = object_new(machine->cpu_type);

        object_property_set_bool(cpu, "has_el3", false, &error_fatal);
        object_property_set_bool(cpu, "has_el2", false, &error_fatal);
        object_property_set_int(cpu, "reset-cbar", SC8830_CORE_BASE,
                                &error_fatal);
        object_property_set_int(cpu, "mp-affinity", J13G_MPIDR(n),
                                &error_fatal);
        if (n) {
            object_property_set_bool(cpu, "start-powered-off", true,
                                     &error_fatal);
        }
        qdev_realize(DEVICE(cpu), NULL, &error_fatal);
        object_unref(cpu);
    }

    /* 2. DDR at 0x80000000 and on-chip RAM */
    memory_region_add_subregion(sysmem, SC8830_DDR_BASE, machine->ram);
    memory_region_init_ram(iram0, NULL, "j13g.iram0", SC8830_IRAM0_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, SC8830_IRAM0_BASE, iram0);
    memory_region_init_ram(iram1, NULL, "j13g.iram1", SC8830_IRAM1_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, SC8830_IRAM1_BASE, iram1);

    /* 3. GICv2 in the A7 MPCore private region */
    gic = qdev_new(TYPE_A15MPCORE_PRIV);
    qdev_prop_set_uint32(gic, "num-cpu", ncpu);
    qdev_prop_set_uint32(gic, "num-irq", SC8830_GIC_NUM_IRQ);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(gic), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(gic), 0, SC8830_CORE_BASE);
    for (unsigned n = 0; n < ncpu; n++) {
        DeviceState *cpudev = DEVICE(qemu_get_cpu(n));
        SysBusDevice *sbd = SYS_BUS_DEVICE(gic);

        sysbus_connect_irq(sbd, n, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(sbd, n + ncpu,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        sysbus_connect_irq(sbd, n + 2 * ncpu,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VIRQ));
        sysbus_connect_irq(sbd, n + 3 * ncpu,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VFIQ));
    }

    /*
     * 3b. INTC0-3 and the AON mux sit between every SPI and the GIC.  From
     * here on "gic" means this device: same line numbers, same use.
     */
    intc = qdev_new(TYPE_SPRD_INTC);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(intc), &error_fatal);
    for (int i = 0; i < 4; i++) {
        sysbus_mmio_map(SYS_BUS_DEVICE(intc), i,
                        SC8830_INTC0_BASE + i * 0x100000);
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(intc), 4, SC8830_INT_BASE);
    for (int i = 0; i < SC8830_GIC_NUM_IRQ - 32; i++) {
        qdev_connect_gpio_out(intc, i, qdev_get_gpio_in(gic, i));
    }
    j13g_gic = gic;
    j13g_intc = gic = intc;
    j13g_ds_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, j13g_ds_poll, NULL);

    /*
     * 4. Catch-all for every other peripheral window, so that a driver
     * touching something we do not model reads zero instead of taking an
     * external abort.  Specific devices below take priority.
     */
    create_unimplemented_device("ahb-periph", 0x20000000, 0x10000000);
    create_unimplemented_device("ddr-ctl",    0x30000000, 0x10000000);
    create_unimplemented_device("aon-periph", 0x40000000, 0x10000000);
    create_unimplemented_device("gpu-mm",     0x60000000, 0x10000000);
    create_unimplemented_device("apb-periph", 0x70000000, 0x10000000);

    /* 5. Register-file blocks (clocks, power, pinmux, glue) */
    for (size_t i = 0; i < ARRAY_SIZE(j13g_reg_blocks); i++) {
        const J13gRegBlock *b = &j13g_reg_blocks[i];

        dev = qdev_new(TYPE_SPRD_REGS);
        qdev_prop_set_string(dev, "kind", b->kind);
        qdev_prop_set_uint32(dev, "size", b->size);
        qdev_prop_set_bit(dev, "set-clr-alias", b->size >= 0x4000 &&
                          (!strcmp(b->kind, "ahb") || !strcmp(b->kind, "pmu") ||
                           !strcmp(b->kind, "aonapb") ||
                           !strcmp(b->kind, "apbreg") ||
                           !strcmp(b->kind, "mmahb")));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, b->base);
        if (b->base == SC8830_PMU_BASE) {
            for (unsigned n = 1; n < ncpu; n++) {
                qdev_connect_gpio_out_named(dev, "cpu-off", n,
                                            qemu_allocate_irq(j13g_cpu_off,
                                                              NULL, n));
            }
        }
        if (b->base == SC8830_AHB_BASE || b->base == SC8830_THM_BASE) {
            j13g_link(b->kind, dev);
        }
        if (b->base == SC8830_AHB_BASE) {
            j13g_release_bh = qemu_bh_new(j13g_release_bh_cb, NULL);
            sprd_regs_set_standby_cb(dev, j13g_ca7_standby, NULL);
            /* only cores that exist can be released */
            for (unsigned n = 1; n < ncpu; n++) {
                qdev_connect_gpio_out_named(dev, "cpu-release", n,
                                            qemu_allocate_irq(j13g_cpu_release,
                                                              NULL, n));
            }
        }
    }

    /* 6. UARTs: -serial #0 is UART1 (Linux ttyS1, the j13g console) */
    for (int i = 0; i < 4; i++) {
        static const hwaddr base[] = {
            SC8830_UART0_BASE, SC8830_UART1_BASE,
            SC8830_UART2_BASE, SC8830_UART3_BASE };
        static const int irq[] = {
            SC8830_IRQ_UART0, SC8830_IRQ_UART1,
            SC8830_IRQ_UART2, SC8830_IRQ_UART3 };
        static const int hd[] = { 1, 0, 2, 3 };

        dev = qdev_new(TYPE_SPRD_UART);
        qdev_prop_set_chr(dev, "chardev", serial_hd(hd[i]));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base[i]);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(gic, irq[i]));
    }

    /* 7. Timers.  See arch/arm/mach-sc/timer_sc8830.c for the roles. */
    j13g_timer(SC8830_GPTIMER0_BASE, gic,
               (const int[3]){ SC8830_IRQ_AONTMR0, -1, -1 });
    j13g_timer(SC8830_APTIMER0_BASE, gic,
               (const int[3]){ SC8830_IRQ_APTMR0, SC8830_IRQ_APTMR1, -1 });
    j13g_timer(SC8830_APTIMER1_BASE, gic,
               (const int[3]){ SC8830_IRQ_APTMR2, -1, -1 });
    j13g_timer(SC8830_APTIMER2_BASE, gic,
               (const int[3]){ SC8830_IRQ_APTMR4, -1, -1 });
    j13g_sysbus(TYPE_SPRD_SYSCNT, SC8830_SYSCNT_BASE, gic, -1);

    /* 8. Hardware spinlocks, ADI + SC2723S PMIC */
    j13g_sysbus(TYPE_SPRD_HWLOCK, SC8830_HWLOCK0_BASE, gic, -1);
    j13g_sysbus(TYPE_SPRD_HWLOCK, SC8830_HWLOCK1_BASE, gic, -1);
    adi = j13g_sysbus(TYPE_SPRD_ADI, SC8830_ADI_BASE, gic, SC8830_IRQ_ADI);
    sysbus_mmio_map(SYS_BUS_DEVICE(adi), 1, SC8830_ADISLAVE_BASE);

    /* 8b. GPIO controller, I2C buses and the chips on them */
    gpio = qdev_new(TYPE_SPRD_GPIO);
    qdev_prop_set_uint32(gpio, "boot-high", J13G_GPIO_LCD_RST);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(gpio), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 0, SC8830_GPIO_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(gpio), 0,
                       qdev_get_gpio_in(gic, SC8830_IRQ_GPIO));
    /* unconnected pins float high; a healthy panel holds its ESD pin low */
    qemu_set_irq(qdev_get_gpio_in(gpio, J13G_GPIO_PANEL_ESD), 0);
    /* board revision straps: R339 fitted, R333 and R334 fitted: 0b011 = 3 */
    qemu_set_irq(qdev_get_gpio_in(gpio, J13G_GPIO_HW_REV2), 0);
    /* microSD socket: the detect switch closes to ground with a card in */
    if (drive_get(IF_SD, 0, 1)) {
        qemu_set_irq(qdev_get_gpio_in(gpio, J13G_GPIO_SD_DET), 0);
    }

    /* keys and the flip-cover sensor, wired per the service schematic */
    kpd = j13g_sysbus(TYPE_SPRD_KEYPAD, SC8830_KPD_BASE, gic, SC8830_IRQ_KPD);
    dev = qdev_new(TYPE_J13G_KEYS);
    qdev_connect_gpio_out(dev, J13G_KEY_VOLUP, qdev_get_gpio_in(kpd, 0));
    qdev_connect_gpio_out(dev, J13G_KEY_HOME, qdev_get_gpio_in(kpd, 1));
    qdev_connect_gpio_out(dev, J13G_KEY_POWER,
                          qdev_get_gpio_in_named(adi, "eic", 2));
    qdev_connect_gpio_out(dev, J13G_KEY_VOLDOWN,
                          qdev_get_gpio_in_named(adi, "eic", 10));
    qdev_connect_gpio_out(dev, J13G_KEY_FLIP,
                          qdev_get_gpio_in(gpio, J13G_GPIO_FLIP));
    qdev_connect_gpio_out(dev, J13G_KEY_PLUG,
                          qdev_get_gpio_in(gpio, J13G_GPIO_EAR_DET));
    qdev_connect_gpio_out(dev, J13G_KEY_HOOK,
                          qdev_get_gpio_in(gpio, J13G_GPIO_EAR_KEY));
    qdev_realize_and_unref(dev, NULL, &error_fatal);

    j13g_cameras(gic, gpio, j13g_i2c(gic, gpio, adi));

    /* 8c. Mali-400 MP1: jobs run, but only the clearing of a frame shows */
    j13g_link("gpu", j13g_sysbus(TYPE_MALI400, SC8830_MALI_BASE, gic,
                                 SC8830_IRQ_GPU));

    j13g_link("mm-iommu", j13g_sysbus(TYPE_SPRD_MM_IOMMU, SC8830_MMIOMMU_BASE,
                                      gic, -1));
    j13g_link("vsp", j13g_sysbus(TYPE_SPRD_VSP, SC8830_VSP_BASE, gic,
                                 SC8830_IRQ_VSP));

    /* 8c'. Sound, with the DMA controller that serves it */
    dev = j13g_sysbus(TYPE_SPRD_AUDIO, SC8830_AUDIO_BASE, gic, 50);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, 0x40020000);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 2, SC8830_DMA0_BASE);
    j13g_link("audio", dev);

    /* 8d. The modem: a silent CP answering SIPC through the IPI doorbell */
    j13g_sysbus(TYPE_SPRD_CP_SIPC, SC8830_IPI_BASE, gic, SC8830_IRQ_SIPC_CPW);

    /* 9. Display */
    dsi = j13g_sysbus(TYPE_SPRD_DSI, SC8830_DSI_BASE, gic, -1);
    j13g_link("dsi", dsi);
    qdev_connect_gpio_out(gpio, J13G_GPIO_LCD_RST,
                          qdev_get_gpio_in_named(dsi, "panel-reset", 0));
    dev = qdev_new(TYPE_SPRD_DISPC);
    j13g_link("dispc", dev);
    qdev_prop_set_uint32(dev, "boot-fb", J13G_BOOT_FB);
    object_property_set_link(OBJECT(dev), "dsi", OBJECT(dsi), &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SC8830_LCDC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       qdev_get_gpio_in(gic, SC8830_IRQ_DISPC));

    /* 10. Storage: -drive if=sd,index=0 eMMC, index=1 microSD */
    j13g_sdhci(SC8830_EMMC_BASE, gic, SC8830_IRQ_EMMC, 0, TYPE_EMMC);
    j13g_sdhci(SC8830_SDIO0_BASE, gic, SC8830_IRQ_SDIO0, 1, TYPE_SD_CARD);
    j13g_sdhci(SC8830_SDIO1_BASE, gic, SC8830_IRQ_SDIO1, -1, NULL);

    /* 11. Boot zImage + DTB (+ initrd) */
    j13g_ram_size = machine->ram_size;
    j13g_binfo.loader_start = SC8830_DDR_BASE;
    j13g_binfo.ram_size = 2 * J13G_INITRD_OFFSET;
    j13g_binfo.modify_dtb = j13g_modify_dtb;
    j13g_binfo.board_id = -1;           /* device tree only */
    arm_load_kernel(ARM_CPU(first_cpu), machine, &j13g_binfo);
}

static void j13g_machine_init(MachineClass *mc)
{
    static const char * const valid_cpu_types[] = {
        ARM_CPU_TYPE_NAME("cortex-a7"),
        NULL
    };

    mc->desc = "Samsung Galaxy J1 3G (SM-J100H, Spreadtrum SC7727S)";
    mc->init = j13g_init;
    mc->max_cpus = 2;
    mc->default_cpus = 1;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a7");
    mc->valid_cpu_types = valid_cpu_types;
    mc->default_ram_size = SC8830_DDR_SIZE_J13G;
    mc->default_ram_id = "j13g.ram";
    mc->block_default_type = IF_SD;
    mc->ignore_memory_transaction_failures = true;
}

DEFINE_MACHINE("j13g", j13g_machine_init)
