/*
 * Spreadtrum SC8830 matrix keypad, and the SM-J100H's physical keys.
 *
 * sprd-keypad follows drivers/input/keyboard/sc_keypad.c (3.10):
 *   0x00 CTRL (bit0 enable, [15:8] columns, [23:16] rows)
 *   0x04 INT_EN, 0x08 INT_RAW, 0x0c INT_MASKED, 0x10 INT_CLR
 *   0x2c KEY_STATUS: four 8-bit slots, [2:0] column, [6:4] row, [7] down
 * Interrupt bits 0-3 are "slot n pressed", 4-7 "slot n released".
 * Input line n is row n / 8, column n % 8; high means pressed.
 *
 * j13g-keys turns host keys into board wiring, per the service schematic:
 *   Home         KEY0_OUT / KEY1_IN   matrix row 0, column 1
 *   Volume Up    KEY0_OUT / KEY0_IN   matrix row 0, column 0
 *                (R517 to KEY2_IN is not in the parts list)
 *   Power        SW_ON      -> PMIC PBINT,    PMIC EIC 2,  active low
 *   Volume Down  EXT_RST_N  -> PMIC EXTRSTN,  PMIC EIC 10, active low
 *   Flip cover   hall IC U504 -> GPIO 167, high = open
 * From the monitor: sendkey home | volumeup | volumedown | power.  F12 is
 * the magnet of a flip cover: closed while it is held.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "ui/input.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "hw/arm/sc8830.h"

OBJECT_DECLARE_SIMPLE_TYPE(SprdKeypadState, SPRD_KEYPAD)

#define KPD_CTRL    0x00
#define KPD_INT_EN  0x04
#define KPD_INT_RAW 0x08
#define KPD_INT_MSK 0x0c
#define KPD_INT_CLR 0x10
#define KPD_STATUS  0x2c

struct SprdKeypadState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[0x40 / 4];
    uint32_t raw;
    uint8_t slot[4];
};

static void sprd_keypad_update(SprdKeypadState *s)
{
    qemu_set_irq(s->irq, (s->raw & s->regs[KPD_INT_EN / 4]) != 0);
}

static void sprd_keypad_key(void *opaque, int n, int down)
{
    SprdKeypadState *s = opaque;
    unsigned row = n / 8, col = n % 8;
    uint8_t code = (row << 4) | col;
    uint32_t ctrl = s->regs[KPD_CTRL / 4];
    int i;

    if (!(ctrl & 1) || !(ctrl & (1u << (16 + row))) ||
        !(ctrl & (1u << (8 + col)))) {
        return;                     /* block off, or line not scanned */
    }
    if (down) {
        for (i = 0; i < 4 && (s->slot[i] & 0x80); i++) {
            if (s->slot[i] == (code | 0x80)) {
                return;             /* host auto-repeat */
            }
        }
        if (i == 4) {
            return;
        }
        s->slot[i] = code | 0x80;
        s->raw |= 1u << i;
    } else {
        for (i = 0; i < 4 && s->slot[i] != (code | 0x80); i++) {
            continue;
        }
        if (i == 4) {
            return;
        }
        s->slot[i] = code;
        s->raw |= 1u << (4 + i);
    }
    sprd_keypad_update(s);
}

static uint64_t sprd_keypad_read(void *opaque, hwaddr off, unsigned size)
{
    SprdKeypadState *s = opaque;

    switch (off) {
    case KPD_INT_RAW:
        return s->raw;
    case KPD_INT_MSK:
        return s->raw & s->regs[KPD_INT_EN / 4];
    case KPD_STATUS:
        return s->slot[0] | s->slot[1] << 8 | s->slot[2] << 16 |
               (uint32_t)s->slot[3] << 24;
    default:
        return off < sizeof(s->regs) ? s->regs[off / 4] : 0;
    }
}

static void sprd_keypad_write(void *opaque, hwaddr off, uint64_t val,
                              unsigned size)
{
    SprdKeypadState *s = opaque;

    if (off == KPD_INT_CLR) {
        s->raw &= ~val;
    } else if (off < sizeof(s->regs)) {
        s->regs[off / 4] = val;
    }
    sprd_keypad_update(s);
}

static const MemoryRegionOps sprd_keypad_ops = {
    .read = sprd_keypad_read,
    .write = sprd_keypad_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void sprd_keypad_reset(DeviceState *dev)
{
    SprdKeypadState *s = SPRD_KEYPAD(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->slot, 0, sizeof(s->slot));
    s->raw = 0;
    qemu_set_irq(s->irq, 0);
}

static void sprd_keypad_init(Object *obj)
{
    SprdKeypadState *s = SPRD_KEYPAD(obj);

    memory_region_init_io(&s->iomem, obj, &sprd_keypad_ops, s,
                          TYPE_SPRD_KEYPAD, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in(DEVICE(obj), sprd_keypad_key, 64);
}

static void sprd_keypad_class_init(ObjectClass *oc, void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(oc), sprd_keypad_reset);
}

/* ------------------------------------------------------------------ */

OBJECT_DECLARE_SIMPLE_TYPE(J13gKeysState, J13G_KEYS)

struct J13gKeysState {
    DeviceState parent_obj;
    qemu_irq line[J13G_KEY_COUNT];
};

static void j13g_keys_event(DeviceState *dev, QemuConsole *src,
                            InputEvent *evt)
{
    J13gKeysState *s = J13G_KEYS(dev);
    InputKeyEvent *key = evt->u.key.data;
    bool down = key->down;

    switch (qemu_input_key_value_to_qcode(key->key)) {
    case Q_KEY_CODE_HOME:
    case Q_KEY_CODE_AC_HOME:
        qemu_set_irq(s->line[J13G_KEY_HOME], down);
        break;
    case Q_KEY_CODE_VOLUMEUP:
        qemu_set_irq(s->line[J13G_KEY_VOLUP], down);
        break;
    case Q_KEY_CODE_VOLUMEDOWN:
        qemu_set_irq(s->line[J13G_KEY_VOLDOWN], down);
        break;
    case Q_KEY_CODE_POWER:
        qemu_set_irq(s->line[J13G_KEY_POWER], down);
        break;
    case Q_KEY_CODE_F12:
        qemu_set_irq(s->line[J13G_KEY_FLIP], !down);
        break;
    case Q_KEY_CODE_F11:
        qemu_set_irq(s->line[J13G_KEY_PLUG], !down);
        break;
    case Q_KEY_CODE_F10:        /* which button: "adc-headmic" of the PMIC */
        qemu_set_irq(s->line[J13G_KEY_HOOK], !down);
        break;
    default:
        break;
    }
}

static const QemuInputHandler j13g_keys_handler = {
    .name = "SM-J100H keys",
    .mask = INPUT_EVENT_MASK_KEY,
    .event = j13g_keys_event,
};

static void j13g_keys_realize(DeviceState *dev, Error **errp)
{
    qemu_input_handler_register(dev, &j13g_keys_handler);
}

static void j13g_keys_init(Object *obj)
{
    qdev_init_gpio_out(DEVICE(obj), J13G_KEYS(obj)->line, J13G_KEY_COUNT);
}

static void j13g_keys_class_init(ObjectClass *oc, void *data)
{
    DEVICE_CLASS(oc)->realize = j13g_keys_realize;
}

static const TypeInfo sprd_keypad_types[] = {
    {
        .name = TYPE_SPRD_KEYPAD,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(SprdKeypadState),
        .instance_init = sprd_keypad_init,
        .class_init = sprd_keypad_class_init,
    }, {
        .name = TYPE_J13G_KEYS,
        .parent = TYPE_DEVICE,
        .instance_size = sizeof(J13gKeysState),
        .instance_init = j13g_keys_init,
        .class_init = j13g_keys_class_init,
    },
};
DEFINE_TYPES(sprd_keypad_types)
