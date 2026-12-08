/*
 * Renesas RX E1/E2 emulator "debug virtual console" FIFO (0x84080)
 *
 * Used by the r_bsp charput() / charget() functions when no user
 * charput is configured:
 *   +0x00 tx_data   write: transmit one character
 *   +0x10 rx_data   read:  received character
 *   +0x40 dbgstat   bit 8 (TXFL0EN): 1 = transmit FIFO busy (always 0 here)
 *                   bit 12 (RXFL0EN): 1 = receive data available
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "chardev/char-fe.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#include "hw/char/rx_dbgcon.h"

#define A_TXDATA    0x00
#define A_RXDATA    0x10
#define A_DBGSTAT   0x40
#define DBGSTAT_RXFL0EN 0x1000

struct RXDbgConState {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    CharFrontend chr;
    CharFrontend *out_fallback;     /* output only, when chr is unset */
    bool rx_full;
    uint8_t rx_data;
};

void rx_dbgcon_set_output_fallback(RXDbgConState *s, CharFrontend *fe)
{
    s->out_fallback = fe;
}

static uint64_t dbgcon_read(void *opaque, hwaddr addr, unsigned size)
{
    RXDbgConState *s = opaque;

    switch (addr) {
    case A_RXDATA:
        if (s->rx_full) {
            s->rx_full = false;
            qemu_chr_fe_accept_input(&s->chr);
        }
        return s->rx_data;
    case A_DBGSTAT:
        return s->rx_full ? DBGSTAT_RXFL0EN : 0;
    default:
        return 0;
    }
}

static void dbgcon_write(void *opaque, hwaddr addr, uint64_t val,
                         unsigned size)
{
    RXDbgConState *s = opaque;
    uint8_t ch = val;

    if (addr == A_TXDATA) {
        if (qemu_chr_fe_backend_connected(&s->chr)) {
            qemu_chr_fe_write_all(&s->chr, &ch, 1);
        } else if (s->out_fallback &&
                   qemu_chr_fe_backend_connected(s->out_fallback)) {
            qemu_chr_fe_write_all(s->out_fallback, &ch, 1);
        }
    }
}

static const MemoryRegionOps dbgcon_ops = {
    .read = dbgcon_read,
    .write = dbgcon_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static int dbgcon_can_receive(void *opaque)
{
    RXDbgConState *s = opaque;
    return s->rx_full ? 0 : 1;
}

static void dbgcon_receive(void *opaque, const uint8_t *buf, int size)
{
    RXDbgConState *s = opaque;

    if (size > 0) {
        s->rx_data = buf[0];
        s->rx_full = true;
    }
}

static void dbgcon_realize(DeviceState *dev, Error **errp)
{
    RXDbgConState *s = RX_DBGCON(dev);

    memory_region_init_io(&s->mmio, OBJECT(dev), &dbgcon_ops, s,
                          "rx-dbgcon", 0x44);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);
    qemu_chr_fe_set_handlers(&s->chr, dbgcon_can_receive, dbgcon_receive,
                             NULL, NULL, s, NULL, true);
}

static const VMStateDescription vmstate_rx_dbgcon = {
    .name = "rx-dbgcon",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(rx_full, RXDbgConState),
        VMSTATE_UINT8(rx_data, RXDbgConState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property dbgcon_properties[] = {
    DEFINE_PROP_CHR("chardev", RXDbgConState, chr),
};

static void dbgcon_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Renesas RX debugger virtual console";
    dc->realize = dbgcon_realize;
    dc->vmsd = &vmstate_rx_dbgcon;
    device_class_set_props(dc, dbgcon_properties);
}

static const TypeInfo dbgcon_info = {
    .name = TYPE_RX_DBGCON,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RXDbgConState),
    .class_init = dbgcon_class_init,
};

static void dbgcon_register_types(void)
{
    type_register_static(&dbgcon_info);
}

type_init(dbgcon_register_types)
