/*
 * Zinitix BT432 capacitive touch controller (I2C), as used on the Samsung
 * Galaxy J1 (j13g).  Driven by QEMU's absolute pointer: a left-button press
 * is a finger down, motion while pressed a move, release a finger up.
 *
 * Follows drivers/input/touchscreen/bt432_ts.c (j13g kernel):
 *  - 16-bit registers, addressed by a 2-byte little-endian register number;
 *    reads return consecutive 16-bit registers, little-endian.
 *  - A 2-byte write to 0x0000..0x000f is a command (0x0003 clears the
 *    interrupt).  0xc000..0xcfff are the vendor power-up registers
 *    (0xcc00 reads the chip code).
 *  - Firmware/minor/register-data versions match the firmware image built
 *    into the driver (0x02/0x03/0x0c), so it never tries to reflash it;
 *    CHECKSUM_RESULT reads 0x55aa, EEPROM_INFO says calibrated, and I2C
 *    checksums are off (INTERNAL_FLAG_02 bit 15 clear).
 *  - Point data at 0x0080 (TOUCH_POINT_MODE 0): status, finger count,
 *    then per finger x, y, width | sub_status << 8.
 *  - INT is active low (GPIO 82, IRQF_TRIGGER_FALLING); it stays low until
 *    the driver clears it, then the next queued event re-asserts it.
 *  - Like the real chip, an idle controller raises an empty (status 0)
 *    interrupt every PERIODICAL_INTERRUPT_INTERVAL scans; the driver's ESD
 *    timer power-cycles the chip if it hears nothing for 3 s.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/timer.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "ui/input.h"
#include "ui/console.h"
#include "hw/arm/sc8830.h"

#define BT432_NREGS             0x400

#define REG_CLEAR_INT           0x0003
#define REG_TOUCH_MODE          0x0010
#define REG_CHIP_REVISION       0x0011
#define REG_FIRMWARE_VERSION    0x0012
#define REG_DATA_VERSION        0x0013
#define REG_HW_ID               0x0014
#define REG_EEPROM_INFO         0x0018
#define REG_VENDOR_ID           0x001c
#define REG_TOTAL_X             0x0060
#define REG_TOTAL_Y             0x0061
#define REG_POINT_STATUS        0x0080
#define REG_ICON_STATUS         0x00aa
#define REG_X_RESOLUTION        0x00c0
#define REG_Y_RESOLUTION        0x00c1
#define REG_INT_ENABLE          0x00f0
#define REG_PERIODIC_INT        0x00f1  /* heartbeat interval, 10 ms scans */
#define REG_MINOR_FW_VERSION    0x0121
#define REG_CHECKSUM_RESULT     0x012c
#define REG_CHIP_CODE           0xcc00

/* status bits */
#define ST_DOWN                 (1u << 1)
#define ST_MOVE                 (1u << 2)
#define ST_UP                   (1u << 3)
#define ST_PT_EXIST             (1u << 11)
/* per-finger sub_status bits */
#define SUB_EXIST               (1u << 0)
#define SUB_DOWN                (1u << 1)
#define SUB_MOVE                (1u << 2)
#define SUB_UP                  (1u << 3)

#define BT432_QUEUE             16

OBJECT_DECLARE_SIMPLE_TYPE(ZinitixBt432State, ZINITIX_BT432)

typedef struct Bt432Event {
    uint16_t x, y;
    uint8_t sub;        /* SUB_* */
} Bt432Event;

struct ZinitixBt432State {
    I2CSlave parent_obj;
    qemu_irq irq;               /* active low */
    QEMUTimer *timer;
    QEMUTimer *heartbeat;
    QemuInputHandlerState *hs;

    uint16_t regs[BT432_NREGS];
    uint16_t ptr;               /* register number */
    uint8_t nbytes;             /* bytes received in this write */
    uint8_t lo;                 /* pending low byte of a data word */
    bool odd;                   /* read: high byte of regs[ptr] next */

    Bt432Event q[BT432_QUEUE];
    uint8_t qhead, qlen;
    bool int_asserted;

    /* pointer state */
    uint16_t abs_x, abs_y;      /* 0..INPUT_EVENT_ABS_MAX */
    bool pressed;

    uint32_t width, height;     /* touch resolution (pixels) */
};

static uint16_t bt432_reg_read(ZinitixBt432State *s, uint16_t reg)
{
    if (reg == REG_CHIP_CODE) {
        return 0xe200;
    }
    return reg < BT432_NREGS ? s->regs[reg] : 0;
}

/* Present the head of the queue at 0x0080 and pull INT low. */
static void bt432_present(ZinitixBt432State *s)
{
    Bt432Event *e;
    uint16_t status;

    if (s->int_asserted || !s->qlen || !s->regs[REG_INT_ENABLE]) {
        return;
    }
    e = &s->q[s->qhead];
    status = (e->sub & SUB_DOWN ? ST_DOWN : 0) |
             (e->sub & SUB_MOVE ? ST_MOVE : 0) |
             (e->sub & SUB_UP ? ST_UP : 0) |
             (e->sub & SUB_EXIST ? ST_PT_EXIST : 0);

    memset(&s->regs[REG_POINT_STATUS], 0, 2 * 2 * 3 + 2 * 2);
    s->regs[REG_POINT_STATUS] = status;
    s->regs[REG_POINT_STATUS + 1] = (e->sub & SUB_EXIST) ? 1 : 0;
    s->regs[REG_POINT_STATUS + 2] = e->x;
    s->regs[REG_POINT_STATUS + 3] = e->y;
    s->regs[REG_POINT_STATUS + 4] = (e->sub & SUB_UP ? 0 : 5) | (e->sub << 8);

    s->int_asserted = true;
    qemu_set_irq(s->irq, 0);
}

static void bt432_timer_cb(void *opaque)
{
    bt432_present(opaque);
}

static void bt432_heartbeat_arm(ZinitixBt432State *s)
{
    uint16_t scans = s->regs[REG_PERIODIC_INT];

    if (scans) {
        timer_mod(s->heartbeat,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + scans * 10);
    } else {
        timer_del(s->heartbeat);
    }
}

static void bt432_heartbeat_cb(void *opaque)
{
    ZinitixBt432State *s = opaque;

    if (s->regs[REG_INT_ENABLE] && !s->qlen) {
        s->q[s->qhead] = (Bt432Event){ 0, 0, 0 };   /* status 0: idle */
        s->qlen = 1;
        bt432_present(s);
    }
    bt432_heartbeat_arm(s);
}

static void bt432_clear_int(ZinitixBt432State *s)
{
    if (s->int_asserted) {
        s->int_asserted = false;
        s->qhead = (s->qhead + 1) % BT432_QUEUE;
        s->qlen--;
        qemu_set_irq(s->irq, 1);
    }
    s->regs[REG_POINT_STATUS] = 0;
    if (s->qlen) {
        /* give the GPIO a visible rising edge before the next falling one */
        timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 2);
    }
}

static void bt432_queue(ZinitixBt432State *s, uint8_t sub)
{
    uint16_t x = (uint64_t)s->abs_x * s->width / (INPUT_EVENT_ABS_MAX + 1);
    uint16_t y = (uint64_t)s->abs_y * s->height / (INPUT_EVENT_ABS_MAX + 1);
    Bt432Event *last = s->qlen ?
        &s->q[(s->qhead + s->qlen - 1) % BT432_QUEUE] : NULL;

    /* coalesce moves that have not been presented yet */
    if (sub == (SUB_EXIST | SUB_MOVE) && last && last->sub == sub &&
        !(s->int_asserted && s->qlen == 1)) {
        last->x = x;
        last->y = y;
        return;
    }
    if (s->qlen == BT432_QUEUE) {
        return;
    }
    s->q[(s->qhead + s->qlen) % BT432_QUEUE] = (Bt432Event){ x, y, sub };
    s->qlen++;
    bt432_present(s);
}

static void bt432_input_event(DeviceState *dev, QemuConsole *src,
                              InputEvent *evt)
{
    ZinitixBt432State *s = ZINITIX_BT432(dev);
    InputMoveEvent *move;
    InputBtnEvent *btn;

    switch (evt->type) {
    case INPUT_EVENT_KIND_ABS:
        move = evt->u.abs.data;
        if (move->axis == INPUT_AXIS_X) {
            s->abs_x = move->value;
        } else if (move->axis == INPUT_AXIS_Y) {
            s->abs_y = move->value;
        }
        break;
    case INPUT_EVENT_KIND_BTN:
        btn = evt->u.btn.data;
        if (btn->button == INPUT_BUTTON_LEFT && btn->down != s->pressed) {
            s->pressed = btn->down;
            bt432_queue(s, btn->down ? (SUB_EXIST | SUB_DOWN) : SUB_UP);
        }
        break;
    default:
        break;
    }
}

static void bt432_input_sync(DeviceState *dev)
{
    ZinitixBt432State *s = ZINITIX_BT432(dev);
    Bt432Event *last = s->qlen ?
        &s->q[(s->qhead + s->qlen - 1) % BT432_QUEUE] : NULL;
    uint16_t x = (uint64_t)s->abs_x * s->width / (INPUT_EVENT_ABS_MAX + 1);
    uint16_t y = (uint64_t)s->abs_y * s->height / (INPUT_EVENT_ABS_MAX + 1);

    /* a drag: report a move unless the newest event is already here */
    if (s->pressed && !(last && last->x == x && last->y == y)) {
        bt432_queue(s, SUB_EXIST | SUB_MOVE);
    }
}

static const QemuInputHandler bt432_input_handler = {
    .name  = "Zinitix BT432 touchscreen",
    .mask  = INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_ABS,
    .event = bt432_input_event,
    .sync  = bt432_input_sync,
};

static int bt432_event(I2CSlave *i2c, enum i2c_event event)
{
    ZinitixBt432State *s = ZINITIX_BT432(i2c);

    switch (event) {
    case I2C_START_SEND:
        s->nbytes = 0;
        break;
    case I2C_START_RECV:
        s->odd = false;
        break;
    case I2C_FINISH:
        if (s->nbytes == 2 && s->ptr <= 0x000f) {
            if (s->ptr == REG_CLEAR_INT) {
                bt432_clear_int(s);
            }
            /* SWRESET/WAKEUP/IDLE/SLEEP/CALIBRATE...: nothing to do */
        }
        break;
    default:
        break;
    }
    return 0;
}

static int bt432_send(I2CSlave *i2c, uint8_t data)
{
    ZinitixBt432State *s = ZINITIX_BT432(i2c);

    if (s->nbytes == 0) {
        s->ptr = data;
    } else if (s->nbytes == 1) {
        s->ptr |= data << 8;
    } else if (!(s->nbytes & 1)) {
        s->lo = data;
    } else {
        uint16_t v = s->lo | (data << 8);

        if (s->ptr < BT432_NREGS && s->ptr != REG_POINT_STATUS) {
            s->regs[s->ptr] = v;
            if (s->ptr == REG_INT_ENABLE) {
                bt432_present(s);
            } else if (s->ptr == REG_PERIODIC_INT) {
                bt432_heartbeat_arm(s);
            }
        }
        s->ptr++;
    }
    if (s->nbytes < 0xff) {
        s->nbytes++;
    }
    return 0;
}

static uint8_t bt432_recv(I2CSlave *i2c)
{
    ZinitixBt432State *s = ZINITIX_BT432(i2c);
    uint16_t v = bt432_reg_read(s, s->ptr);

    if (!s->odd) {
        s->odd = true;
        return v;
    }
    s->odd = false;
    s->ptr++;
    return v >> 8;
}

static void bt432_reset(DeviceState *dev)
{
    ZinitixBt432State *s = ZINITIX_BT432(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[REG_CHIP_REVISION] = 0x0001;
    s->regs[REG_FIRMWARE_VERSION] = 0x0002;
    s->regs[REG_DATA_VERSION] = 0x000c;
    s->regs[REG_MINOR_FW_VERSION] = 0x0003;
    s->regs[REG_VENDOR_ID] = 0x5a49;            /* "ZI" */
    s->regs[REG_TOTAL_X] = 19;
    s->regs[REG_TOTAL_Y] = 10;
    s->regs[REG_X_RESOLUTION] = s->width - 1;
    s->regs[REG_Y_RESOLUTION] = s->height - 1;
    s->regs[REG_CHECKSUM_RESULT] = 0x55aa;
    s->ptr = 0;
    s->nbytes = 0;
    s->odd = false;
    s->qhead = s->qlen = 0;
    s->pressed = false;
    s->int_asserted = false;
    timer_del(s->timer);
    timer_del(s->heartbeat);
    qemu_set_irq(s->irq, 1);
}

static void bt432_realize(DeviceState *dev, Error **errp)
{
    ZinitixBt432State *s = ZINITIX_BT432(dev);

    s->timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, bt432_timer_cb, s);
    s->heartbeat = timer_new_ms(QEMU_CLOCK_VIRTUAL, bt432_heartbeat_cb, s);
    s->hs = qemu_input_handler_register(dev, &bt432_input_handler);
    qemu_input_handler_activate(s->hs);
}

static void bt432_init(Object *obj)
{
    ZinitixBt432State *s = ZINITIX_BT432(obj);

    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, "int", 1);
}

static Property bt432_props[] = {
    DEFINE_PROP_UINT32("width", ZinitixBt432State, width, 480),
    DEFINE_PROP_UINT32("height", ZinitixBt432State, height, 800),
    DEFINE_PROP_END_OF_LIST(),
};

static const VMStateDescription vmstate_bt432_event = {
    .name = "zinitix-bt432-event",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(x, Bt432Event),
        VMSTATE_UINT16(y, Bt432Event),
        VMSTATE_UINT8(sub, Bt432Event),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_bt432 = {
    .name = TYPE_ZINITIX_BT432,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, ZinitixBt432State),
        VMSTATE_UINT16_ARRAY(regs, ZinitixBt432State, BT432_NREGS),
        VMSTATE_UINT16(ptr, ZinitixBt432State),
        VMSTATE_UINT8(nbytes, ZinitixBt432State),
        VMSTATE_UINT8(lo, ZinitixBt432State),
        VMSTATE_BOOL(odd, ZinitixBt432State),
        VMSTATE_STRUCT_ARRAY(q, ZinitixBt432State, BT432_QUEUE, 1,
                             vmstate_bt432_event, Bt432Event),
        VMSTATE_UINT8(qhead, ZinitixBt432State),
        VMSTATE_UINT8(qlen, ZinitixBt432State),
        VMSTATE_BOOL(int_asserted, ZinitixBt432State),
        VMSTATE_UINT16(abs_x, ZinitixBt432State),
        VMSTATE_UINT16(abs_y, ZinitixBt432State),
        VMSTATE_BOOL(pressed, ZinitixBt432State),
        VMSTATE_TIMER_PTR(timer, ZinitixBt432State),
        VMSTATE_TIMER_PTR(heartbeat, ZinitixBt432State),
        VMSTATE_END_OF_LIST()
    }
};

static void bt432_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    dc->realize = bt432_realize;
    device_class_set_legacy_reset(dc, bt432_reset);
    device_class_set_props(dc, bt432_props);
    dc->vmsd = &vmstate_bt432;
    dc->desc = "Zinitix BT432 touchscreen controller";
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
    k->event = bt432_event;
    k->send = bt432_send;
    k->recv = bt432_recv;
}

static const TypeInfo bt432_info = {
    .name = TYPE_ZINITIX_BT432,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(ZinitixBt432State),
    .instance_init = bt432_init,
    .class_init = bt432_class_init,
};

static void bt432_register_types(void)
{
    type_register_static(&bt432_info);
}

type_init(bt432_register_types)
