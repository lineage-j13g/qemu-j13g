/*
 * The SDIO face of a BCM43430, as far as a host driver needs it to find the
 * chip: CCCR, FBR and CIS, and function 1 with its window on the chip's bus,
 * where the chip ID can be read.  It lists no cores, so a driver gives up there.
 *
 * The chip answers only with WL_REG_ON high and the 32 kHz clock running.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "exec/address-spaces.h"
#include "exec/memory.h"
#include "hw/qdev-core.h"
#include "hw/arm/sc8830.h"
#include "hw/sd/sd.h"
#include "qom/object.h"
#include "sdmmc-internal.h"

#define CHIP_ID         0x1541a9a6      /* AXI, revision 1, 43430 */
#define RAM_SIZE        0x80000
#define EROM            0x18109000

typedef struct {
    bool on, selected;
    uint8_t cccr[0x400], f1[0x20000];
    uint32_t window;
    uint8_t ram[RAM_SIZE];
    /* transfer in progress */
    bool write, incr;
    int fn, left;
    uint32_t addr;
} Bcm;
static Bcm bcm;                         /* there is one on the board */

static const uint8_t cis0[] = {
    0x20, 4, 0xd0, 0x02, 0xa6, 0xa9,            /* MANFID */
    0x21, 2, 0x0c, 0x00,                        /* FUNCID: SDIO */
    0x22, 4, 0x00, 0x40, 0x00, 0x32,            /* FUNCE: 64 bytes, 25 MHz */
    0xff,
};
static const uint8_t cisn[] = {
    0x21, 2, 0x0c, 0x00,
    0x22, 42, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x00, 0x02,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0,
    0xff,
};

static bool bcm_alive(void)
{
    AddressSpace *as = &address_space_memory;
    /* GPIO 230: group 14, bit 6; the clock: AON EB1 bit 2, its pin */
    uint32_t gpio = address_space_ldl_le(as, SC8830_GPIO_BASE + 14 * 0x80,
                                         MEMTXATTRS_UNSPECIFIED, NULL);
    uint32_t eb1 = address_space_ldl_le(as, SC8830_AONAPB_BASE + 4,
                                        MEMTXATTRS_UNSPECIFIED, NULL);
    uint32_t pin = address_space_ldl_le(as, 0x402a0400,
                                        MEMTXATTRS_UNSPECIFIED, NULL);
    bool reg_on = gpio & (1 << 6);

    if (reg_on && (!(eb1 & 4) || pin != 0x0101)) {
        error_report("bcm43430: on, but no 32 kHz clock (EB1 %x pin %x)",
                     eb1, pin);
        reg_on = false;
    }
    if (reg_on && !bcm.on) {
        memset(bcm.cccr, 0, sizeof(bcm.cccr));
        memset(bcm.f1, 0, sizeof(bcm.f1));
        bcm.selected = false;
        bcm.cccr[0] = 0x43;             /* CCCR 3.0, SDIO 3.0 */
        bcm.cccr[1] = 3;
        bcm.cccr[8] = 0x02 | 0x01;      /* multi-block, direct commands */
        bcm.cccr[9 + 1] = 0x10;         /* CIS at 0x1000 */
        bcm.cccr[0x13] = 1;             /* high speed */
        bcm.cccr[0x100 + 9 + 1] = 0x11;
        bcm.cccr[0x200 + 9 + 1] = 0x11;
    }
    bcm.on = reg_on;
    return reg_on;
}

static uint32_t bus_addr(uint32_t a)
{
    return (bcm.f1[0x1000a] << 8 | bcm.f1[0x1000b] << 16 |
            (uint32_t)bcm.f1[0x1000c] << 24) + (a & 0x7fff);
}

static uint8_t bcm_rd(int fn, uint32_t a)
{
    if (fn == 0) {
        if (a >= 0x1000 && a < 0x1000 + sizeof(cis0)) {
            return cis0[a - 0x1000];
        }
        if (a >= 0x1100 && a < 0x1100 + sizeof(cisn)) {
            return cisn[a - 0x1100];
        }
        if (a == 3) {
            return bcm.cccr[2];         /* ready as soon as enabled */
        }
        return a < sizeof(bcm.cccr) ? bcm.cccr[a] : 0;
    }
    if (a & 0x10000) {
        return a == 0x1000e ? bcm.f1[a] | 0xc0 : bcm.f1[a];  /* clocks run */
    }
    a = bus_addr(a);
    if (a >= 0x18000000 && a < 0x18000004) {
        return (uint32_t)CHIP_ID >> 8 * (a & 3);
    }
    if (a >= 0x180000fc && a < 0x18000100) {
        return (uint32_t)EROM >> 8 * (a & 3);
    }
    if (a >= EROM && a < EROM + 0x1000) {
        return a & 3 ? 0 : 0xf;         /* the list of cores ends at once */
    }
    return a < RAM_SIZE ? bcm.ram[a] : 0;
}

static void bcm_wr(int fn, uint32_t a, uint8_t v)
{
    if (fn == 0) {
        if (a == 6 && (v & 8)) {        /* reset */
            bcm.cccr[2] = bcm.cccr[4] = bcm.cccr[7] = 0;
        } else if (a < sizeof(bcm.cccr) && a > 1 && a != 8) {
            bcm.cccr[a] = a == 0x13 ? v | 1 : v;
        }
    } else if (a & 0x10000) {
        bcm.f1[a & 0x1ffff] = v;
    } else if (bus_addr(a) < RAM_SIZE) {
        bcm.ram[bus_addr(a)] = v;
    }
}

static int bcm_do_command(SDState *sd, SDRequest *req, uint8_t *rsp)
{
    uint32_t a = req->arg, r;
    int fn = (a >> 28) & 7;

    if (!bcm_alive()) {
        return 0;
    }
    switch (req->cmd) {
    case 5:
        /* offers 1.8 V signalling when asked, and then CMD11 gets no answer */
        r = 0x80000000 | 2 << 28 | 0x00ffff00 | (a & (1 << 24));
        break;
    case 3:
        r = 0x0001 << 16;
        break;
    case 7:
        bcm.selected = (a >> 16) == 1;
        r = 0x1e00;
        break;
    case 11:
        error_report("bcm43430: asked for 1.8 V signalling");
        return 0;
    case 52:
        if (a & (1u << 31)) {
            bcm_wr(fn, (a >> 9) & 0x1ffff, a);
        }
        r = 0x1000 | bcm_rd(fn, (a >> 9) & 0x1ffff);
        break;
    case 53:
        bcm.write = a >> 31;
        bcm.fn = fn;
        bcm.incr = a & (1 << 26);
        bcm.addr = (a >> 9) & 0x1ffff;
        r = 0x1000;
        break;
    default:                            /* CMD0, CMD8, ACMD41, ... */
        return 0;
    }
    rsp[0] = r >> 24;
    rsp[1] = r >> 16;
    rsp[2] = r >> 8;
    rsp[3] = r;
    return 4;
}

static void bcm_write_byte(SDState *sd, uint8_t v)
{
    bcm_wr(bcm.fn, bcm.addr, v);
    bcm.addr += bcm.incr;
}

static uint8_t bcm_read_byte(SDState *sd)
{
    uint8_t v = bcm_rd(bcm.fn, bcm.addr);

    bcm.addr += bcm.incr;
    return v;
}

static bool bcm_yes(SDState *sd)
{
    return true;
}

static bool bcm_no(SDState *sd)
{
    return false;
}

static uint8_t bcm_dat(SDState *sd)
{
    return 0xf;
}

static void bcm_enable(SDState *sd, bool on)
{
}

static void bcm_voltage(SDState *sd, uint16_t mv)
{
}

static void bcm_reset(DeviceState *dev)
{
    bcm.on = false;
}

static void bcm_realize(DeviceState *dev, Error **errp)
{
}

static void bcm_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SDCardClass *sc = SDMMC_COMMON_CLASS(klass);

    dc->realize = bcm_realize;
    dc->vmsd = NULL;
    dc->user_creatable = false;
    device_class_set_legacy_reset(dc, bcm_reset);
    sc->do_command = bcm_do_command;
    sc->write_byte = bcm_write_byte;
    sc->read_byte = bcm_read_byte;
    sc->receive_ready = bcm_yes;
    sc->data_ready = bcm_yes;
    sc->get_inserted = bcm_yes;
    sc->get_readonly = bcm_no;
    sc->get_dat_lines = bcm_dat;
    sc->get_cmd_line = bcm_yes;
    sc->enable = bcm_enable;
    sc->set_voltage = bcm_voltage;
}

static const TypeInfo bcm_info = {
    .name = "sdio-bcm43430",
    .parent = TYPE_SDMMC_COMMON,
    .class_init = bcm_class_init,
};

static void bcm_register(void)
{
    type_register_static(&bcm_info);
}
type_init(bcm_register)
