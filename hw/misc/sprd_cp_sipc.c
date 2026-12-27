/*
 * Spreadtrum SC8830 CP (modem) side of SIPC, as a "silent modem".
 *
 * There is no modem firmware to run, so this plays the CP end of the j13g
 * kernel's shared-memory IPC (drivers/sipc, sound/drivers/saudio.c) well
 * enough for the AP side to come up instead of retrying forever:
 *
 *  - smsg: two 128-entry rings of 8-byte messages in the last page of the
 *    CP area (DT sipc_cpw "reg" #3, 0x89bff000): AP->CP at +0x000, CP->AP
 *    at +0x400, then txbuf rd/wr and rxbuf rd/wr pointers at +0x800.
 *    The AP rings the CP by writing the IPI register (ap2cp, IPI+0x00); the
 *    CP interrupts the AP on SPI 68 and the AP acks via cp2ap (IPI+0x04).
 *  - Every channel the AP opens is opened back (OPEN, magic 0xbeee), then
 *    initialised with CMD flag 1 (SBLOCK_INIT / SBUF_INIT); the AP answers
 *    DONE with the address of the channel's shared memory.
 *  - sblock channels: blocks the AP sends are consumed and returned to its
 *    pool (EVENT RELEASE).  saudio's monitor channels (13, 17) get the
 *    modem boot HANDSHAKE and RESET_RET, and its control channels (10, 14)
 *    have every command acknowledged (cmd << 16), so the ALSA cards
 *    register and open/close/start/stop complete.  PCM is discarded.
 *  - sbuf channels (spipe 4, slog 5, stty 6): AT commands on any stty pipe
 *    get plausible answers, AT+FILL=<bytes> sends a known pattern and
 *    AT+DIE crashes the modem.  Data on spipe pipes comes back as an echo.
 *
 * No radio and no network.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "exec/address-spaces.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "hw/arm/sc8830.h"

#define IPI_AP2CP           0x00
#define IPI_CP2AP_CLR       0x04

#define SMSG_RING_NR        128
#define SMSG_AP2CP          0x000
#define SMSG_CP2AP          0x400
#define SMSG_AP2CP_RDPTR    0x800
#define SMSG_AP2CP_WRPTR    0x804
#define SMSG_CP2AP_RDPTR    0x808
#define SMSG_CP2AP_WRPTR    0x80c

#define SMSG_CH_NR          18
enum {
    SMSG_TYPE_OPEN = 1, SMSG_TYPE_CLOSE, SMSG_TYPE_DATA, SMSG_TYPE_EVENT,
    SMSG_TYPE_CMD, SMSG_TYPE_DONE,
};
#define SMSG_OPEN_MAGIC     0xbeee
#define SMSG_CLOSE_MAGIC    0xeddd
#define SMSG_CMD_INIT       0x0001      /* SBLOCK_INIT == SBUF_INIT */
#define SMSG_DONE_INIT      0x0002
#define SBLOCK_EVENT_SEND   0x0001
#define SBLOCK_EVENT_RELEASE 0x0002

/* saudio */
#define CH_VBC              10
#define CH_MONITOR          13
#define CH_CTRL_VOIP        14
#define CH_MONITOR_VOIP     17
#define SAUDIO_CMD_HANDSHAKE     0x00000040
#define SAUDIO_CMD_RESET         0x00000080
#define SAUDIO_CMD_HANDSHAKE_RET 0x00400000

/* struct sblock_header: ring (AP tx / AP rx), then pool, 12 words each */
enum {
    SB_TX_ADDR, SB_TX_COUNT, SB_TX_SIZE, SB_TX_BLKS, SB_TX_RD, SB_TX_WR,
    SB_RX_ADDR, SB_RX_COUNT, SB_RX_SIZE, SB_RX_BLKS, SB_RX_RD, SB_RX_WR,
};
#define SB_RING             0
#define SB_POOL             12      /* word index: pool header follows ring */

OBJECT_DECLARE_SIMPLE_TYPE(SprdCpSipcState, SPRD_CP_SIPC)

struct SprdCpSipcState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUBH *bh;

    uint32_t ring_base;             /* smsg rings (guest physical) */
    uint32_t regs[0x1000 / 4];
    uint32_t smem[SMSG_CH_NR];      /* channel smem address, 0 = not ready */
    bool open[SMSG_CH_NR];
    char line[32][128];             /* AT command so far, by stty pipe */
    uint32_t fill[32], filled[32];
    int sfun;
};

static uint32_t cp_ld(hwaddr a)
{
    return address_space_ldl_le(&address_space_memory, a,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static void cp_st(hwaddr a, uint32_t v)
{
    address_space_stl_le(&address_space_memory, a, v,
                         MEMTXATTRS_UNSPECIFIED, NULL);
}

static void cp_smsg_send(SprdCpSipcState *s, uint8_t ch, uint8_t type,
                         uint16_t flag, uint32_t value)
{
    uint32_t wr = cp_ld(s->ring_base + SMSG_CP2AP_WRPTR);
    uint32_t rd = cp_ld(s->ring_base + SMSG_CP2AP_RDPTR);
    hwaddr pos;

    if (wr - rd >= SMSG_RING_NR) {
        qemu_log_mask(LOG_GUEST_ERROR, "sprd-cp-sipc: CP->AP ring full\n");
        return;
    }
    pos = s->ring_base + SMSG_CP2AP + (wr % SMSG_RING_NR) * 8;
    cp_st(pos, ch | (type << 8) | ((uint32_t)flag << 16));
    cp_st(pos + 4, value);
    cp_st(s->ring_base + SMSG_CP2AP_WRPTR, wr + 1);
    qemu_set_irq(s->irq, 1);
}

static bool cp_is_sbuf(uint8_t ch)
{
    return ch >= 4 && ch <= 6;      /* spipe_w, slog_w, stty_w */
}

/* CP -> AP over sblock: take a block from the AP's rx pool, fill, queue */
static void cp_sblock_send(SprdCpSipcState *s, uint8_t ch,
                           const uint32_t *words, unsigned n)
{
    hwaddr h = s->smem[ch];
    uint32_t prd = cp_ld(h + (SB_POOL + SB_RX_RD) * 4);
    uint32_t pwr = cp_ld(h + (SB_POOL + SB_RX_WR) * 4);
    uint32_t count = cp_ld(h + (SB_POOL + SB_RX_COUNT) * 4);
    uint32_t pblks = cp_ld(h + (SB_POOL + SB_RX_BLKS) * 4);
    uint32_t rwr, rblks, addr;

    if (!h || prd == pwr || !count) {
        return;                     /* not ready or no free block */
    }
    addr = cp_ld(pblks + (prd % count) * 8);
    cp_st(h + (SB_POOL + SB_RX_RD) * 4, prd + 1);
    for (unsigned i = 0; i < n; i++) {
        cp_st(addr + i * 4, words[i]);
    }
    rwr = cp_ld(h + (SB_RING + SB_RX_WR) * 4);
    rblks = cp_ld(h + (SB_RING + SB_RX_BLKS) * 4);
    cp_st(rblks + (rwr % count) * 8, addr);
    cp_st(rblks + (rwr % count) * 8 + 4, n * 4);
    cp_st(h + (SB_RING + SB_RX_WR) * 4, rwr + 1);
    cp_smsg_send(s, ch, SMSG_TYPE_EVENT, SBLOCK_EVENT_SEND, 0);
}

static void cp_saudio_reply(SprdCpSipcState *s, uint8_t ch, uint32_t cmd,
                            uint32_t sub)
{
    uint32_t msg[4] = { cmd, sub, 0, 0 };

    cp_sblock_send(s, ch, msg, 4);
}

/* AP -> CP over sblock: consume queued blocks, give them back to the pool */
static void cp_sblock_recv(SprdCpSipcState *s, uint8_t ch)
{
    hwaddr h = s->smem[ch];
    uint32_t rd, wr, count, rblks, pblks;
    bool released = false;

    if (!h) {
        return;
    }
    rd = cp_ld(h + (SB_RING + SB_TX_RD) * 4);
    wr = cp_ld(h + (SB_RING + SB_TX_WR) * 4);
    count = cp_ld(h + (SB_RING + SB_TX_COUNT) * 4);
    rblks = cp_ld(h + (SB_RING + SB_TX_BLKS) * 4);
    pblks = cp_ld(h + (SB_POOL + SB_TX_BLKS) * 4);
    if (!count) {
        return;
    }
    while (rd != wr) {
        uint32_t addr = cp_ld(rblks + (rd % count) * 8);
        uint32_t len = cp_ld(rblks + (rd % count) * 8 + 4);
        uint32_t pwr = cp_ld(h + (SB_POOL + SB_TX_WR) * 4);

        if ((ch == CH_VBC || ch == CH_CTRL_VOIP || ch == CH_MONITOR ||
             ch == CH_MONITOR_VOIP) && len >= 8) {
            uint32_t cmd = cp_ld(addr), sub = cp_ld(addr + 4);

            /* acknowledge saudio commands; *_RET replies need no answer */
            if (cmd && cmd <= 0xffff) {
                cp_saudio_reply(s, ch, cmd << 16, sub);
            }
        }
        /* return the block to the AP's tx pool */
        cp_st(pblks + (pwr % count) * 8, addr);
        cp_st(pblks + (pwr % count) * 8 + 4,
              cp_ld(h + (SB_POOL + SB_TX_SIZE) * 4));
        cp_st(h + (SB_POOL + SB_TX_WR) * 4, pwr + 1);
        cp_st(h + (SB_RING + SB_TX_RD) * 4, ++rd);
        released = true;
    }
    if (released) {
        cp_smsg_send(s, ch, SMSG_TYPE_EVENT, SBLOCK_EVENT_RELEASE, 0);
    }
}

/* ---- pipes; the AP's tx is our input ---- */
#define CH_PIPE             4
#define CH_TTY              6
#define SBUF_EVENT_WRPTR    1
#define SBUF_EVENT_RDPTR    2
enum { P_TX_ADDR, P_TX_SIZE, P_TX_RD, P_TX_WR,
       P_RX_ADDR, P_RX_SIZE, P_RX_RD, P_RX_WR };

static hwaddr cp_pipe(SprdCpSipcState *s, uint8_t ch, uint32_t n, int reg)
{
    return s->smem[ch] + 4 + n * 32 + reg * 4;
}

static uint32_t cp_pipe_out(SprdCpSipcState *s, uint8_t ch, uint32_t n,
                            const uint8_t *buf, uint32_t len)
{
    uint32_t addr = cp_ld(cp_pipe(s, ch, n, P_RX_ADDR));
    uint32_t size = cp_ld(cp_pipe(s, ch, n, P_RX_SIZE));
    uint32_t rd = cp_ld(cp_pipe(s, ch, n, P_RX_RD));
    uint32_t wr = cp_ld(cp_pipe(s, ch, n, P_RX_WR));
    bool empty = rd == wr;
    uint32_t i;

    for (i = 0; i < len && wr - rd < size; i++, wr++) {
        address_space_stb(&address_space_memory, addr + wr % size, buf[i],
                          MEMTXATTRS_UNSPECIFIED, NULL);
    }
    if (i) {
        cp_st(cp_pipe(s, ch, n, P_RX_WR), wr);
        /* like the firmware, only tell when there was nothing before */
        if (empty) {
            cp_smsg_send(s, ch, SMSG_TYPE_EVENT, SBUF_EVENT_WRPTR, n);
        }
    }
    return i;
}

static void cp_fill(SprdCpSipcState *s, uint32_t n)
{
    while (s->filled[n] < s->fill[n]) {
        uint8_t b = (s->filled[n] * 7) ^ (s->filled[n] >> 8);

        if (!cp_pipe_out(s, CH_TTY, n, &b, 1)) {
            return;                 /* full: go on when the AP has read */
        }
        s->filled[n]++;
    }
    s->fill[n] = 0;
}

static void cp_at(SprdCpSipcState *s, uint32_t n)
{
    static const struct { const char *cmd, *answer; } at[] = {
        { "AT", "" }, { "ATE0", "" }, { "AT+CMEE=1", "" },
        { "AT+CGMR", "\r\nEmulated modem, no radio\r\n" },
        { "AT+CPIN?", NULL },       /* below */
        { "AT+COPS=?", "\r\n+COPS: (1,\"One\",\"1\",\"00101\",2),"
                       "(3,\"Two\",\"2\",\"00102\",2)\r\n" },
        { "AT+CSQ", "\r\n+CSQ: 21,99\r\n" },
        { "AT+CREG?", "\r\n+CREG: 0,1\r\n" },
        { "AT+COPS?", "\r\n+COPS: 0,2,\"00101\",2\r\n" },
        { "AT+SFUN=2", "" }, { "AT+SFUN=4", "" }, { "AT+SFUN=5", "" },
        { "AT+SFUN=3", "" },
    };
    char *l = s->line[n];
    const char *end = "\r\nERROR\r\n";

    if (!strcmp(l, "AT+DIE")) {
        cp_smsg_send(s, 0, 12, 0, 0);
        l[0] = 0;
        return;
    }
    if (!strncmp(l, "AT+FILL=", 8)) {
        s->fill[n] = atoi(l + 8);
        s->filled[n] = 0;
        cp_fill(s, n);
        l[0] = 0;
        return;
    }
    for (int i = 0; i < ARRAY_SIZE(at); i++) {
        if (!strcmp(l, at[i].cmd)) {
            /* J13G_SIM="PH-NET PIN": a phone locked to another network */
            g_autofree char *sim = g_strdup_printf("\r\n+CPIN: %s\r\n",
                                                   getenv("J13G_SIM") ?: "READY");
            const char *answer = at[i].answer ?: sim;

            cp_pipe_out(s, CH_TTY, n, (const uint8_t *)answer, strlen(answer));
            end = "\r\nOK\r\n";
        }
    }
    cp_pipe_out(s, CH_TTY, n, (const uint8_t *)end, strlen(end));
    l[0] = 0;
}

static void cp_sbuf_event(SprdCpSipcState *s, uint8_t ch, uint16_t flag,
                          uint32_t n)
{
    uint32_t addr, size, rd, wr;
    bool full;

    if (!s->smem[ch] || n >= cp_ld(s->smem[ch])) {
        return;
    }
    if (flag == SBUF_EVENT_RDPTR) {
        if (ch == CH_TTY && s->fill[n]) {
            cp_fill(s, n);
        }
        if (ch != CH_PIPE) {
            return;
        }                               /* go on with the echo */
    }
    addr = cp_ld(cp_pipe(s, ch, n, P_TX_ADDR));
    size = cp_ld(cp_pipe(s, ch, n, P_TX_SIZE));
    rd = cp_ld(cp_pipe(s, ch, n, P_TX_RD));
    wr = cp_ld(cp_pipe(s, ch, n, P_TX_WR));
    full = wr - rd == size;
    for (; rd != wr; rd++) {
        uint8_t b = address_space_ldub(&address_space_memory,
                                       addr + rd % size,
                                       MEMTXATTRS_UNSPECIFIED, NULL);
        size_t l;

        if (ch == CH_PIPE) {
            if (!cp_pipe_out(s, ch, n, &b, 1)) {
                break;
            }
            continue;
        }
        if (ch != CH_TTY || n >= 32) {
            continue;
        }
        l = strlen(s->line[n]);
        if (b == '\r') {
            cp_at(s, n);
        } else if (b != '\n' && l < sizeof(s->line[n]) - 1) {
            s->line[n][l] = b;
            s->line[n][l + 1] = 0;
        }
    }
    cp_st(cp_pipe(s, ch, n, P_TX_RD), rd);
    if (full) {
        cp_smsg_send(s, ch, SMSG_TYPE_EVENT, SBUF_EVENT_RDPTR, n);
    }
}

static void cp_handle(SprdCpSipcState *s, uint8_t ch, uint8_t type,
                      uint16_t flag, uint32_t value)
{

    if (ch >= SMSG_CH_NR) {
        return;
    }
    switch (type) {
    case SMSG_TYPE_OPEN:
        if (flag == SMSG_OPEN_MAGIC) {
            s->open[ch] = true;
            s->smem[ch] = 0;
            cp_smsg_send(s, ch, SMSG_TYPE_OPEN, SMSG_OPEN_MAGIC, 0);
            cp_smsg_send(s, ch, SMSG_TYPE_CMD, SMSG_CMD_INIT, 0);
        }
        break;
    case SMSG_TYPE_CLOSE:
        s->open[ch] = false;
        s->smem[ch] = 0;
        cp_smsg_send(s, ch, SMSG_TYPE_CLOSE, SMSG_CLOSE_MAGIC, 0);
        break;
    case SMSG_TYPE_DONE:
        if (flag == SMSG_DONE_INIT) {
            s->smem[ch] = value;
            if (ch == CH_MONITOR || ch == CH_MONITOR_VOIP) {
                /* "modem boot": saudio_snd_wait_modem_restart() waits here */
                cp_saudio_reply(s, ch, SAUDIO_CMD_HANDSHAKE, 0);
            }
        }
        break;
    case SMSG_TYPE_EVENT:
        if (!cp_is_sbuf(ch) && flag == SBLOCK_EVENT_SEND) {
            cp_sblock_recv(s, ch);
        } else if (cp_is_sbuf(ch)) {
            cp_sbuf_event(s, ch, flag, value);
        }
        break;
    case SMSG_TYPE_CMD:
        cp_smsg_send(s, ch, SMSG_TYPE_DONE, flag + 1, 0);
        break;
    default:
        break;
    }
}

/* drain the AP->CP smsg ring */
static void cp_bh(void *opaque)
{
    SprdCpSipcState *s = opaque;
    uint32_t rd = cp_ld(s->ring_base + SMSG_AP2CP_RDPTR);
    uint32_t wr = cp_ld(s->ring_base + SMSG_AP2CP_WRPTR);

    while (rd != wr) {
        hwaddr pos = s->ring_base + SMSG_AP2CP + (rd % SMSG_RING_NR) * 8;
        uint32_t w0 = cp_ld(pos), value = cp_ld(pos + 4);

        rd++;
        cp_st(s->ring_base + SMSG_AP2CP_RDPTR, rd);
        cp_handle(s, w0 & 0xff, (w0 >> 8) & 0xff, w0 >> 16, value);
        wr = cp_ld(s->ring_base + SMSG_AP2CP_WRPTR);
    }
}

static uint64_t cp_read(void *opaque, hwaddr off, unsigned size)
{
    SprdCpSipcState *s = opaque;

    return s->regs[off / 4];
}

static void cp_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SprdCpSipcState *s = opaque;

    s->regs[off / 4] = val;
    if (off == IPI_AP2CP && val) {
        qemu_bh_schedule(s->bh);        /* AP rang the doorbell */
    } else if (off == IPI_CP2AP_CLR && val) {
        qemu_set_irq(s->irq, 0);
        /* more messages may have been queued meanwhile */
        if (cp_ld(s->ring_base + SMSG_CP2AP_WRPTR) !=
            cp_ld(s->ring_base + SMSG_CP2AP_RDPTR)) {
            qemu_set_irq(s->irq, 1);
        }
    }
}

static const MemoryRegionOps cp_ops = {
    .read = cp_read,
    .write = cp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void cp_reset(DeviceState *dev)
{
    SprdCpSipcState *s = SPRD_CP_SIPC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->smem, 0, sizeof(s->smem));
    memset(s->open, 0, sizeof(s->open));
    memset(s->line, 0, sizeof(s->line));
    memset(s->fill, 0, sizeof(s->fill));
    qemu_set_irq(s->irq, 0);
}

static void cp_realize(DeviceState *dev, Error **errp)
{
    SprdCpSipcState *s = SPRD_CP_SIPC(dev);

    s->bh = qemu_bh_new(cp_bh, s);
}

static void cp_init(Object *obj)
{
    SprdCpSipcState *s = SPRD_CP_SIPC(obj);

    memory_region_init_io(&s->iomem, obj, &cp_ops, s, TYPE_SPRD_CP_SIPC,
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static Property cp_props[] = {
    DEFINE_PROP_UINT32("ring-base", SprdCpSipcState, ring_base, 0x89bff000),
    DEFINE_PROP_END_OF_LIST(),
};

static const VMStateDescription vmstate_cp = {
    .name = TYPE_SPRD_CP_SIPC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, SprdCpSipcState, 0x1000 / 4),
        VMSTATE_UINT32_ARRAY(smem, SprdCpSipcState, SMSG_CH_NR),
        VMSTATE_BOOL_ARRAY(open, SprdCpSipcState, SMSG_CH_NR),
        VMSTATE_END_OF_LIST()
    }
};

static void cp_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = cp_realize;
    device_class_set_legacy_reset(dc, cp_reset);
    device_class_set_props(dc, cp_props);
    dc->vmsd = &vmstate_cp;
    dc->desc = "Spreadtrum SC8830 modem (CP) SIPC stub";
}

static const TypeInfo cp_info = {
    .name = TYPE_SPRD_CP_SIPC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SprdCpSipcState),
    .instance_init = cp_init,
    .class_init = cp_class_init,
};

static void cp_register_types(void)
{
    type_register_static(&cp_info);
}

type_init(cp_register_types)
