/*
 * Spreadtrum SC7727S / SC8830 ("shark", scx35/scx30g) physical memory map
 * as used by the Samsung Galaxy J1 3G (SM-J100H, "j13g").
 *
 * Every address here was extracted from the j13g Linux kernel:
 *   arch/arm/mach-sc/include/mach/__hardware-sc8830.h  (SPRD_*_PHYS)
 *   arch/arm/mach-sc/io-sc8830.c                         (static iotable)
 *   arch/arm/boot/dts/sprd-scx35.dtsi                    (IRQ numbers)
 * Note: the j13g DTS uses the kernel's *virtual* addresses (0xF5xxxxxx)
 * for most "reg" properties; the kernel maps them 1:1 onto the physical
 * addresses below with iotable_init(), so QEMU only deals in physical ones.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_SC8830_H
#define HW_ARM_SC8830_H

/* DDR */
#include "exec/hwaddr.h"

#define SC8830_DDR_BASE         0x80000000
#define SC8830_DDR_SIZE_J13G    (512 * 1024 * 1024)

/* On-chip RAM (IRAM0 holds the S-Boot INFORM / reboot-reason words) */
#define SC8830_IRAM0_BASE       0x00000000
#define SC8830_IRAM0_SIZE       0x2000
#define SC8830_IRAM1_BASE       0x50000000
#define SC8830_IRAM1_SIZE       0xd000

/* Cortex-A7 MPCore private region: GIC distributor +0x1000, CPU if +0x2000 */
#define SC8830_CORE_BASE        0x12000000
#define SC8830_GIC_NUM_IRQ      160      /* 32 PPI/SGI + 128 SPI */

/* AHB peripherals */
#define SC8830_DMA0_BASE        0x20100000
#define SC8830_USB_BASE         0x20200000
#define SC8830_SDIO0_BASE       0x20300000   /* microSD */
#define SC8830_SDIO1_BASE       0x20400000   /* BCM43430 Wi-Fi */
#define SC8830_SDIO2_BASE       0x20500000
#define SC8830_EMMC_BASE        0x20600000
#define SC8830_LCDC_BASE        0x20800000   /* DISPC */
#define SC8830_GSP_BASE         0x20a00000
#define SC8830_HWLOCK0_BASE     0x20c00000
#define SC8830_AHB_BASE         0x20d00000
#define SC8830_DSI_BASE         0x21800000
#define SC8830_GSPMMU_BASE      0x21400000
#define SC8830_PUB_BASE         0x30020000   /* DDR controller */

/* AON APB */
#define SC8830_AUDIO_BASE       0x40000000
#define SC8830_ADI_BASE         0x40030000   /* ADI master */
#define SC8830_ADISLAVE_BASE    0x40038000   /* SC2723S register window */
#define SC8830_GPTIMER0_BASE    0x40050000   /* AON timer */
#define SC8830_HWLOCK1_BASE     0x40060000
#define SC8830_I2C_AON_BASE     0x40080000
#define SC8830_INT_BASE         0x40200000   /* AON interrupt mux */
#define SC8830_EIC_BASE         0x40210000
#define SC8830_APTIMER0_BASE    0x40220000
#define SC8830_SYSCNT_BASE      0x40230000
#define SC8830_EFUSE_BASE       0x40240000
#define SC8830_KPD_BASE         0x40250000
#define SC8830_PWM_BASE         0x40260000
#define SC8830_GPIO_BASE        0x40280000
#define SC8830_WDG_BASE         0x40290000
#define SC8830_PIN_BASE         0x402a0000
#define SC8830_PMU_BASE         0x402b0000
#define SC8830_IPI_BASE         0x402c0000
#define SC8830_AONCKG_BASE      0x402d0000
#define SC8830_AONAPB_BASE      0x402e0000
#define SC8830_THM_BASE         0x402f0000
#define SC8830_CA7WDG_BASE      0x40320000
#define SC8830_APTIMER1_BASE    0x40330000
#define SC8830_APTIMER2_BASE    0x40340000

/* GPU / multimedia */
#define SC8830_MALI_BASE        0x60000000
#define SC8830_GPUAPB_BASE      0x60100000
#define SC8830_DCAM_BASE        0x60800000
#define SC8830_VSP_BASE         0x60900000
#define SC8830_MMAHB_BASE       0x60d00000
#define SC8830_MMIOMMU_BASE     0x60f00000
#define SC8830_MMCKG_BASE       0x60e00000

/* AP APB */
#define SC8830_UART0_BASE       0x70000000
#define SC8830_UART1_BASE       0x70100000
#define SC8830_UART2_BASE       0x70200000
#define SC8830_UART3_BASE       0x70300000
#define SC8830_I2C0_BASE        0x70500000   /* I2C0..4, 1M apart */
#define SC8830_SPI0_BASE        0x70a00000
#define SC8830_APBCKG_BASE      0x71200000
#define SC8830_APBREG_BASE      0x71300000
#define SC8830_INTC0_BASE       0x71400000   /* INTC0..3, 64K apart */

/* GIC SPI numbers (add 32 for the GIC interrupt ID) */
#define SC8830_IRQ_UART0        2
#define SC8830_IRQ_UART1        3
#define SC8830_IRQ_UART2        4
#define SC8830_IRQ_UART3        5
#define SC8830_IRQ_I2C0         11   /* I2C1..3 = 12..14 */
#define SC8830_IRQ_GPIO         35
#define SC8830_IRQ_KPD          36   /* matrix keypad */
#define SC8830_IRQ_GPU          39   /* Mali GP/PP/MMU, one line */
#define SC8830_IRQ_SIPC_CPW     68   /* CP (W modem) -> AP smsg doorbell */
#define SC8830_IRQ_AONTMR0      28   /* CPU0 local timer  (GPTIMER0 t0) */
#define SC8830_IRQ_APTMR0       29   /* CPU1 local timer  (APTIMER0 t0) */
#define SC8830_IRQ_ADI          38   /* analog die (SC2723S) interrupts */
#define SC8830_IRQ_DISPC        46
#define SC8830_IRQ_DSI0         48
#define SC8830_IRQ_DSI1         49
#define SC8830_IRQ_USB          55
#define SC8830_IRQ_SDIO0        57
#define SC8830_IRQ_SDIO1        58
#define SC8830_IRQ_VSP          43
#define SC8830_IRQ_EMMC         60
#define SC8830_IRQ_APTMR1       118  /* broadcast timer  (APTIMER0 t1) */
#define SC8830_IRQ_APTMR2       119  /* APTIMER1 t0 */
#define SC8830_IRQ_APTMR4       121  /* APTIMER2 t0 */

/*
 * What a CPU speed change must respect, checked on every register write
 * (hw/misc/sprd_glb.c).  "what": 0 CA7_CKG_CFG, 1 MPLL_CFG1, 2 vddarm.
 */
void sprd_dvfs_note(int what, uint32_t val);

/* the GPU's power domain and bus clock are on; without them a phone hangs */
bool sprd_gpu_powered(void);
bool sprd_gpu_clocked(void);
uint8_t j13g_i2c_regs_peek(Object *obj, uint8_t reg);
uint32_t sprd_gpu_power_cuts(void);
uint32_t sprd_mm_power_cuts(void);
/* memory as codec and camera see it: hw/misc/sprd_mm_iommu.c */
void sprd_mm_rw(hwaddr a, void *buf, size_t len, bool write);

/* QOM type names */
#define TYPE_SPRD_UART      "sprd-uart"
#define TYPE_SPRD_TIMER     "sprd-timer"
#define TYPE_SPRD_SYSCNT    "sprd-syscnt"
#define TYPE_SPRD_REGS      "sprd-regs"
#define TYPE_SPRD_HWLOCK    "sprd-hwspinlock"
#define TYPE_SPRD_ADI       "sprd-adi"
#define TYPE_SPRD_DISPC     "sprd-dispc"
#define TYPE_SPRD_DSI       "sprd-dsi"
#define TYPE_SPRD_AUDIO     "sprd-audio"
bool sprd_dsi_lit(void *dsi);
void sprd_dispc_soft_reset(DeviceState *dispc);
bool sprd_intc_pending(DeviceState *dev);
void sprd_intc_resync(DeviceState *dev);
void j13g_mcu_pause(uint32_t val);
#define TYPE_SPRD_GPIO      "sprd-gpio"
#define TYPE_SPRD_I2C       "sprd-i2c"
#define TYPE_J13G_I2C_REGS  "j13g-i2c-regs"
#define TYPE_ZINITIX_BT432  "zinitix-bt432"
#define TYPE_SPRD_VSP           "sprd-vsp"
#define TYPE_SPRD_MM_IOMMU      "sprd-mm-iommu"
#define TYPE_SPRD_DCAM          "sprd-dcam"
#define TYPE_J13G_CAM_SENSOR    "j13g-camera-sensor"
#define TYPE_MALI400        "mali400-mp1"
#define TYPE_SPRD_CP_SIPC   "sprd-cp-sipc"
#define TYPE_SPRD_INTC      "sprd-intc"
#define TYPE_SPRD_KEYPAD    "sprd-keypad"
#define TYPE_J13G_KEYS      "j13g-keys"

/* output lines of j13g-keys */
enum {
    J13G_KEY_HOME, J13G_KEY_VOLUP, J13G_KEY_VOLDOWN, J13G_KEY_POWER,
    J13G_KEY_FLIP, J13G_KEY_PLUG, J13G_KEY_HOOK,
    J13G_KEY_COUNT
};

#include "hw/qdev-core.h"

/* "ahb" sprd-regs: report AP_AHB CA7_STANDBY_STATUS from the machine */
void sprd_regs_set_standby_cb(DeviceState *dev,
                              uint32_t (*cb)(void *opaque), void *opaque);

#endif
