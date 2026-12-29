/*
 * ARM Mali-400 MP1 GPU, register level.
 *
 * Enough of the GP, L2 cache, PMU, both MMUs and PP0 for the r4p1
 * "mali-utgard" kernel driver (drivers/gpu/mali400/r4p1 in the j13g
 * kernel) to probe, reset its cores, run its power management and accept
 * jobs; and for Linux' "lima".  Shaders and triangles are not executed.  A job
 * takes 1 ms, during which the addresses it was given are looked up through
 * the MMU's page tables, and a PP job fills its 32-bit colour buffers with the
 * clear colour.  A missing page raises the MMU's page fault and the job stops
 * there.  A GP job can be told ("heap-need") how much memory its polygon lists
 * take: it stops with "out of memory" until it has got that much.  Losing the
 * power domain loses all registers, and the cores behind the PMU are off until
 * they are switched on.  An access while the GPU's power domain or bus clock is off, which
 * hangs a phone, is reported and counted.  Layout (SC7727S, base 0x60000000):
 *   +0x0000 GP       +0x1000 L2 cache   +0x2000 PMU
 *   +0x3000 GP MMU   +0x4000 PP0 MMU    +0x8000 PP0 (mgmt at +0x1000)
 * All interrupt sources share one line (SC8830 SPI 39).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "exec/address-spaces.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "hw/arm/sc8830.h"

/* GP */
#define GP_CMD              0x20
#define GP_INT_RAWSTAT      0x24
#define GP_INT_CLEAR        0x28
#define GP_INT_MASK         0x2c
#define GP_INT_STAT         0x30
#define GP_STATUS           0x68
#define GP_VERSION          0x6c
#define GP_CMD_START_VS     (1u << 0)
#define GP_CMD_START_PLBU   (1u << 1)
#define GP_CMD_UPDATE_ALLOC (1u << 4)
#define GP_CMD_RESET        (1u << 5)
#define GP_CMD_FORCE_HANG   (1u << 6)
#define GP_CMD_STOP_BUS     (1u << 9)
#define GP_CMD_SOFT_RESET   (1u << 10)
#define GP_IRQ_VS_END       (1u << 0)
#define GP_IRQ_PLBU_END     (1u << 1)
#define GP_IRQ_OUT_OF_MEM   (1u << 2)
#define GP_IRQ_FORCE_HANG   (1u << 6)
#define GP_IRQ_BUS_STOPPED  (1u << 12)
#define GP_IRQ_RESET_DONE   (1u << 19)
#define GP_STATUS_BUS_STOPPED 0x0004

/* L2 cache */
#define L2_VERSION          0x00
#define L2_SIZE             0x04
#define L2_STATUS           0x08

/* PMU */
#define PMU_POWER_UP        0x00
#define PMU_POWER_DOWN      0x04
#define PMU_STATUS          0x08
#define PMU_INT_MASK        0x0c
#define PMU_INT_RAWSTAT     0x10
#define PMU_INT_CLEAR       0x18

/* MMU */
#define MMU_DTE_ADDR        0x00
#define MMU_STATUS          0x04
#define MMU_COMMAND         0x08
#define MMU_FAULT_ADDR      0x0c
#define MMU_INT_RAWSTAT     0x14
#define MMU_INT_CLEAR       0x18
#define MMU_INT_MASK        0x1c
#define MMU_INT_STATUS      0x20
#define MMU_ST_PAGING       (1u << 0)
#define MMU_ST_FAULT        (1u << 1)
#define MMU_ST_STALL        (1u << 2)
#define MMU_ST_IDLE         (1u << 3)
#define MMU_ST_REPLAY_EMPTY (1u << 4)
#define MMU_ST_STALL_NOT_ACTIVE (1u << 31)

/* PP management (offsets inside the PP block) */
#define PP_VERSION          0x1000
#define PP_STATUS           0x1008
#define PP_CTRL_MGMT        0x100c
#define PP_INT_RAWSTAT      0x1020
#define PP_INT_CLEAR        0x1024
#define PP_INT_MASK         0x1028
#define PP_INT_STATUS       0x102c
#define PP_CTRL_STOP_BUS    (1u << 0)
#define PP_CTRL_FORCE_RESET (1u << 5)
#define PP_CTRL_START       (1u << 6)
#define PP_CTRL_SOFT_RESET  (1u << 7)
#define PP_IRQ_END_OF_FRAME (1u << 0)
#define PP_IRQ_BUS_STOP     (1u << 5)
#define PP_IRQ_RESET_DONE   (1u << 12)
#define PP_STATUS_BUS_STOPPED (1u << 4)

/* product IDs as decoded by mali_parse_product_info() */
#define MALI400_GP_VERSION  0x0b070101
#define MALI400_PP_VERSION  0xcd070101
#define MALI400_L2_VERSION  0xcac20101
#define MALI400_L2_SIZE     0x060f0206  /* 32K, 4-way, 64B lines, 64-bit; read on a phone */

#define BLK_GP      0x0000
#define BLK_L2      0x1000
#define BLK_PMU     0x2000
#define BLK_GPMMU   0x3000
#define BLK_PPMMU   0x4000
#define BLK_PP      0x8000
#define BLK_PP_END  0x9100

OBJECT_DECLARE_SIMPLE_TYPE(Mali400State, MALI400)

typedef struct MaliMmu {
    uint32_t dte, status, rawstat, mask, fault;
} MaliMmu;

struct Mali400State {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;

    uint32_t gp[0x100 / 4];
    uint32_t gp_raw, gp_mask, gp_status;
    uint32_t l2[0x200 / 4];
    uint32_t pmu_status, pmu_raw, pmu_mask, pmu_regs[0x20 / 4];
    MaliMmu mmu[2];
    uint32_t pp[0x1100 / 4];
    uint32_t pp_raw, pp_mask, pp_status;

    QEMUTimer *gp_timer, *pp_timer;
    uint32_t gp_cmd;
    uint32_t off_errors, jobs, faults;
    uint32_t power_cuts, core_errors;
    uint32_t heap_need, heap_have, heap_grown;
    bool heap_wait;
    uint32_t paint;         /* this colour instead of what is asked for */
    uint32_t hang, stray;   /* jobs to come that never end / miss their page */
};

static void mali_update_irq(Mali400State *s)
{
    bool level = (s->gp_raw & s->gp_mask) || (s->pp_raw & s->pp_mask) ||
                 (s->pmu_raw & s->pmu_mask) ||
                 (s->mmu[0].rawstat & s->mmu[0].mask) ||
                 (s->mmu[1].rawstat & s->mmu[1].mask);

    qemu_set_irq(s->irq, level);
}

static uint32_t mali_mmu_read(MaliMmu *m, hwaddr off)
{
    switch (off) {
    case MMU_DTE_ADDR:   return m->dte;
    case MMU_STATUS:     return m->status | MMU_ST_IDLE | MMU_ST_REPLAY_EMPTY;
    case MMU_FAULT_ADDR: return m->fault;
    case MMU_INT_RAWSTAT: return m->rawstat;
    case MMU_INT_MASK:   return m->mask;
    case MMU_INT_STATUS: return m->rawstat & m->mask;
    default:             return 0;
    }
}

static void mali_mmu_write(MaliMmu *m, hwaddr off, uint32_t val)
{
    switch (off) {
    case MMU_DTE_ADDR:
        m->dte = val & ~0xfffu;
        break;
    case MMU_COMMAND:
        switch (val) {
        case 0: m->status |= MMU_ST_PAGING; break;          /* ENABLE_PAGING */
        case 1: m->status &= ~MMU_ST_PAGING; break;         /* DISABLE_PAGING */
        case 2: m->status = (m->status | MMU_ST_STALL)      /* ENABLE_STALL */
                            & ~MMU_ST_STALL_NOT_ACTIVE; break;
        case 3: m->status = (m->status & ~MMU_ST_STALL)     /* DISABLE_STALL */
                            | MMU_ST_STALL_NOT_ACTIVE; break;
        case 6: m->dte = 0; m->status = MMU_ST_STALL_NOT_ACTIVE; /* HARD_RESET */
                m->rawstat = 0; m->mask = 0; break;
        default: break;                     /* ZAP_CACHE, PAGE_FAULT_DONE */
        }
        break;
    case MMU_INT_RAWSTAT: m->rawstat |= val; break;
    case MMU_INT_CLEAR:  m->rawstat &= ~val; break;
    case MMU_INT_MASK:   m->mask = val; break;
    default: break;
    }
}

/* two levels of 1024 entries; false raises the page fault */
static bool mali_translate(Mali400State *s, int n, uint32_t va, hwaddr *pa)
{
    MaliMmu *m = &s->mmu[n];
    uint32_t e;

    if (!(m->status & MMU_ST_PAGING)) {
        *pa = va;
        return true;
    }
    e = address_space_ldl_le(&address_space_memory, m->dte + (va >> 22) * 4,
                             MEMTXATTRS_UNSPECIFIED, NULL);
    if (e & 1) {
        e = address_space_ldl_le(&address_space_memory, (e & ~0xfffu) +
                                 ((va >> 12) & 0x3ff) * 4,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
        if (e & 1) {
            *pa = (e & ~0xfffu) | (va & 0xfff);
            return true;
        }
    }
    m->fault = va;
    m->status |= MMU_ST_FAULT;
    m->rawstat |= 1;
    s->faults++;
    mali_update_irq(s);
    return false;
}

static bool mali_job_hangs(Mali400State *s)
{
    s->jobs++;
    if (!sprd_gpu_clocked()) {
        error_report("j13g gpu: job without a clock");
        return true;
    }
    if (s->hang) {
        s->hang--;
        return true;
    }
    return false;
}

static void mali_gp_done(void *opaque)
{
    Mali400State *s = opaque;
    hwaddr pa;

    if (mali_job_hangs(s)) {
        return;
    }
    if ((s->gp_cmd & 2) && s->heap_have < s->heap_need) {
        s->heap_wait = true;
        s->gp_raw |= GP_IRQ_OUT_OF_MEM;
        mali_update_irq(s);
        return;
    }
    /* command lists: VS at 0x00-0x04, PLBU at 0x08-0x0c */
    for (int i = 0; i < 2; i++) {
        if (s->gp_cmd & (1u << i)) {
            for (uint32_t va = s->gp[i * 2]; va < s->gp[i * 2 + 1];
                 va += 0x1000) {
                if (!mali_translate(s, 0, va, &pa)) {
                    return;
                }
            }
            s->gp_raw |= i ? GP_IRQ_PLBU_END : GP_IRQ_VS_END;
        }
    }
    s->gp_status &= ~0xau;
    mali_update_irq(s);
}

static void mali_pp_done(void *opaque)
{
    Mali400State *s = opaque;
    uint32_t w = (s->pp[10] & 0xffff) + 1, h = (s->pp[11] & 0xffff) + 1;
    hwaddr pa;

    if (mali_job_hangs(s)) {
        return;
    }
    if (s->stray) {
        s->stray--;
        mali_translate(s, 1, 0xfff00000, &pa);
        return;
    }
    /* polygon list and render state */
    if (!mali_translate(s, 1, s->pp[0], &pa) ||
        !mali_translate(s, 1, s->pp[1], &pa)) {
        return;
    }
    for (int n = 0; n < 3; n++) {
        const uint32_t *wb = &s->pp[(0x100 * (n + 1)) / 4];
        bool tiled = wb[4] == 2;
        uint32_t color = s->pp[6];
        uint32_t line, lines;
        g_autofree uint32_t *buf = NULL;

        /* colour buffers only, in one of the 32-bit formats */
        if (wb[0] != 2 || wb[2] != 0x03) {
            continue;
        }
        if (s->paint) {
            color = s->paint;
        }
        /* the clear colour is R,G,B,A in memory, the format B,G,R,A */
        if (!(wb[6] & 4)) {
            color = (color & 0xff00ff00) | (color >> 16 & 0xff) |
                    (color & 0xff) << 16;
        }
        line = tiled ? wb[5] * 16 * 16 * 4 : wb[5] * 8;
        lines = tiled ? (h + 15) / 16 : h;
        buf = g_new(uint32_t, 1024);
        for (int i = 0; i < 1024; i++) {
            buf[i] = color;
        }
        for (uint32_t y = 0; y < lines; y++) {
            uint32_t va = wb[1] + y * line, left = tiled ? line : w * 4;

            while (left) {
                uint32_t part = MIN(left, 0x1000 - (va & 0xfff));

                if (!mali_translate(s, 1, va, &pa)) {
                    return;
                }
                address_space_write(&address_space_memory, pa,
                                    MEMTXATTRS_UNSPECIFIED, buf, part);
                va += part;
                left -= part;
            }
        }
    }
    s->pp_status &= ~1u;
    s->pp_raw |= PP_IRQ_END_OF_FRAME;
    mali_update_irq(s);
}

static void mali_reset(DeviceState *dev);

/* PLBU_ALLOC_START and _END hold (more) memory for the polygon lists */
static void mali_gp_heap(Mali400State *s)
{
    hwaddr pa;

    if (!(s->gp_status & 8)) {
        s->heap_have = 0;
    }
    for (uint32_t va = s->gp[4]; va < s->gp[5]; va += 0x1000) {
        if (!mali_translate(s, 0, va, &pa)) {
            return;
        }
    }
    s->heap_have += s->gp[5] - s->gp[4];
    if (s->heap_wait) {
        s->heap_wait = false;
        s->heap_grown++;
        s->jobs--;      /* still the same one */
        timer_mod(s->gp_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 100);
    }
}

static void mali_check_core(Mali400State *s, hwaddr off)
{
    uint32_t core = 0;

    if (off < BLK_L2 || (off >= BLK_GPMMU && off < BLK_PPMMU)) {
        core = 1;
    } else if (off < BLK_PMU) {
        core = 2;
    } else if (off >= BLK_PPMMU) {
        core = 4;
    }
    if (s->pmu_status & core) {
        s->core_errors++;
        error_report("j13g gpu: access to 0x%x while that core is off",
                     (unsigned)off);
    }
}

static void mali_check_power(Mali400State *s, hwaddr off)
{
    if (s->power_cuts != sprd_gpu_power_cuts()) {
        s->power_cuts = sprd_gpu_power_cuts();
        if (timer_pending(s->gp_timer) || timer_pending(s->pp_timer)) {
            error_report("j13g gpu: power cut during a job");
            s->off_errors++;
        }
        mali_reset(DEVICE(s));
        s->pmu_status = 7;
    }
    mali_check_core(s, off);
    if (!sprd_gpu_powered()) {
        s->off_errors++;
        error_report("j13g gpu: access to 0x%x without power", (unsigned)off);
    }
}

static uint64_t mali_read(void *opaque, hwaddr off, unsigned size)
{
    Mali400State *s = opaque;
    hwaddr o;

    mali_check_power(s, off);
    if (off < BLK_L2) {
        switch (off) {
        case GP_INT_RAWSTAT: return s->gp_raw;
        case GP_INT_MASK:    return s->gp_mask;
        case GP_INT_STAT:    return s->gp_raw & s->gp_mask;
        case GP_STATUS:      return s->gp_status;
        case GP_VERSION:     return MALI400_GP_VERSION;
        default:             return off < 0x100 ? s->gp[off / 4] : 0;
        }
    } else if (off < BLK_PMU) {
        o = off - BLK_L2;
        switch (o) {
        case L2_VERSION: return MALI400_L2_VERSION;
        case L2_SIZE:    return MALI400_L2_SIZE;
        case L2_STATUS:  return 0;                       /* never busy */
        default:         return o < 0x200 ? s->l2[o / 4] : 0;
        }
    } else if (off < BLK_GPMMU) {
        o = off - BLK_PMU;
        switch (o) {
        case PMU_STATUS:      return s->pmu_status;
        case PMU_INT_MASK:    return s->pmu_mask;
        case PMU_INT_RAWSTAT: return s->pmu_raw;
        default:              return o < 0x20 ? s->pmu_regs[o / 4] : 0;
        }
    } else if (off < BLK_PPMMU) {
        return mali_mmu_read(&s->mmu[0], off - BLK_GPMMU);
    } else if (off < BLK_PPMMU + 0x100) {
        return mali_mmu_read(&s->mmu[1], off - BLK_PPMMU);
    } else if (off >= BLK_PP && off < BLK_PP_END) {
        o = off - BLK_PP;
        switch (o) {
        case PP_VERSION:     return MALI400_PP_VERSION;
        case PP_STATUS:      return s->pp_status;
        case PP_INT_RAWSTAT: return s->pp_raw;
        case PP_INT_MASK:    return s->pp_mask;
        case PP_INT_STATUS:  return s->pp_raw & s->pp_mask;
        default:             return s->pp[o / 4];
        }
    }
    return 0;
}

static void mali_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    Mali400State *s = opaque;
    hwaddr o;

    mali_check_power(s, off);
    if (off < BLK_L2) {
        switch (off) {
        case GP_CMD:
            if (val & (GP_CMD_RESET | GP_CMD_SOFT_RESET)) {
                timer_del(s->gp_timer);
                s->heap_wait = false;
                s->gp_status = 0;
                s->gp_raw |= GP_IRQ_RESET_DONE;
            }
            if (val & GP_CMD_STOP_BUS) {
                s->gp_status |= GP_STATUS_BUS_STOPPED;
                s->gp_raw |= GP_IRQ_BUS_STOPPED;
            }
            if (val & GP_CMD_FORCE_HANG) {
                s->gp_raw |= GP_IRQ_FORCE_HANG;
            }
            if (val & GP_CMD_UPDATE_ALLOC) {
                mali_gp_heap(s);
            }
            if (val & (GP_CMD_START_VS | GP_CMD_START_PLBU)) {
                s->gp_cmd = val & 3;
                s->gp_status |= (val & 1) << 1 | (val & 2) << 2;
                timer_mod(s->gp_timer,
                          qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 1000);
            }
            break;
        case GP_INT_RAWSTAT: s->gp_raw |= val; break;
        case GP_INT_CLEAR:   s->gp_raw &= ~val; break;
        case GP_INT_MASK:    s->gp_mask = val; break;
        default:
            if (off < 0x100) {
                s->gp[off / 4] = val;
            }
        }
    } else if (off < BLK_PMU) {
        o = off - BLK_L2;
        if (o < 0x200) {
            s->l2[o / 4] = val;     /* commands complete instantly */
        }
    } else if (off < BLK_GPMMU) {
        o = off - BLK_PMU;
        switch (o) {
        case PMU_POWER_UP:
            s->pmu_status &= ~val;
            s->pmu_raw |= 1;
            break;
        case PMU_POWER_DOWN:
            s->pmu_status |= val;
            s->pmu_raw |= 1;
            break;
        case PMU_INT_MASK:  s->pmu_mask = val; break;
        case PMU_INT_CLEAR: s->pmu_raw &= ~val; break;
        default:
            if (o < 0x20) {
                s->pmu_regs[o / 4] = val;
            }
        }
    } else if (off < BLK_PPMMU) {
        mali_mmu_write(&s->mmu[0], off - BLK_GPMMU, val);
    } else if (off < BLK_PPMMU + 0x100) {
        mali_mmu_write(&s->mmu[1], off - BLK_PPMMU, val);
    } else if (off >= BLK_PP && off < BLK_PP_END) {
        o = off - BLK_PP;
        switch (o) {
        case PP_CTRL_MGMT:
            if (val & (PP_CTRL_SOFT_RESET | PP_CTRL_FORCE_RESET)) {
                timer_del(s->pp_timer);
            }
            if (val & PP_CTRL_SOFT_RESET) {
                s->pp_status = 0;
                s->pp_raw = PP_IRQ_RESET_DONE;  /* driver wants exactly this */
            }
            if (val & PP_CTRL_FORCE_RESET) {
                s->pp_status = 0;
                s->pp_raw = 0;
            }
            if (val & PP_CTRL_STOP_BUS) {
                s->pp_status |= PP_STATUS_BUS_STOPPED;
                s->pp_raw |= PP_IRQ_BUS_STOP;
            }
            if (val & PP_CTRL_START) {
                s->pp_status |= 1;
                timer_mod(s->pp_timer,
                          qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 1000);
            }
            break;
        case PP_INT_RAWSTAT: s->pp_raw |= val; break;
        case PP_INT_CLEAR:   s->pp_raw &= ~val; break;
        case PP_INT_MASK:    s->pp_mask = val; break;
        default:
            s->pp[o / 4] = val;
        }
    } else {
        qemu_log_mask(LOG_UNIMP, "mali400: write 0x%" HWADDR_PRIx "\n", off);
    }
    mali_update_irq(s);
}

static const MemoryRegionOps mali_ops = {
    .read = mali_read,
    .write = mali_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void mali_reset(DeviceState *dev)
{
    Mali400State *s = MALI400(dev);

    timer_del(s->gp_timer);
    timer_del(s->pp_timer);
    memset(s->gp, 0, sizeof(s->gp));
    memset(s->l2, 0, sizeof(s->l2));
    memset(s->pp, 0, sizeof(s->pp));
    memset(s->pmu_regs, 0, sizeof(s->pmu_regs));
    s->gp_raw = s->gp_mask = s->gp_status = 0;
    s->pp_raw = s->pp_mask = s->pp_status = 0;
    s->pmu_status = 0;      /* all domains powered up */
    s->pmu_raw = s->pmu_mask = 0;
    for (int i = 0; i < 2; i++) {
        s->mmu[i] = (MaliMmu){ .status = MMU_ST_STALL_NOT_ACTIVE };
    }
}

static void mali_init(Object *obj)
{
    Mali400State *s = MALI400(obj);

    memory_region_init_io(&s->iomem, obj, &mali_ops, s, TYPE_MALI400, 0x10000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->gp_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, mali_gp_done, s);
    s->pp_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, mali_pp_done, s);
    object_property_add_uint32_ptr(obj, "off-errors", &s->off_errors,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "core-errors", &s->core_errors,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "power-cuts", &s->power_cuts,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "heap-need", &s->heap_need,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "heap-grown", &s->heap_grown,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "paint", &s->paint,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "jobs", &s->jobs, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "faults", &s->faults,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "stray", &s->stray,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "hang", &s->hang,
                                   OBJ_PROP_FLAG_READWRITE);
}

static const VMStateDescription vmstate_mali_mmu = {
    .name = "mali400-mmu",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(dte, MaliMmu),
        VMSTATE_UINT32(status, MaliMmu),
        VMSTATE_UINT32(rawstat, MaliMmu),
        VMSTATE_UINT32(mask, MaliMmu),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_mali = {
    .name = TYPE_MALI400,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(gp, Mali400State, 0x100 / 4),
        VMSTATE_UINT32(gp_raw, Mali400State),
        VMSTATE_UINT32(gp_mask, Mali400State),
        VMSTATE_UINT32(gp_status, Mali400State),
        VMSTATE_UINT32_ARRAY(l2, Mali400State, 0x200 / 4),
        VMSTATE_UINT32(pmu_status, Mali400State),
        VMSTATE_UINT32(pmu_raw, Mali400State),
        VMSTATE_UINT32(pmu_mask, Mali400State),
        VMSTATE_UINT32_ARRAY(pmu_regs, Mali400State, 0x20 / 4),
        VMSTATE_STRUCT_ARRAY(mmu, Mali400State, 2, 1, vmstate_mali_mmu, MaliMmu),
        VMSTATE_UINT32_ARRAY(pp, Mali400State, 0x1100 / 4),
        VMSTATE_UINT32(pp_raw, Mali400State),
        VMSTATE_UINT32(pp_mask, Mali400State),
        VMSTATE_UINT32(pp_status, Mali400State),
        VMSTATE_END_OF_LIST()
    }
};

static void mali_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, mali_reset);
    dc->vmsd = &vmstate_mali;
    dc->desc = "ARM Mali-400 MP1 (clears frames, does not draw)";
}

static const TypeInfo mali_info = {
    .name = TYPE_MALI400,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Mali400State),
    .instance_init = mali_init,
    .class_init = mali_class_init,
};

static void mali_register_types(void)
{
    type_register_static(&mali_info);
}

type_init(mali_register_types)
