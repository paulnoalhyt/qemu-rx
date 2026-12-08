/*
 * RX72N I/O ports (PORT0..PORTQ) and multi-function pin controller (MPC)
 *
 * PDR / PODR / PIDR / PMR / ODR0 / ODR1 / PCR / DSCR / DSCR2 per port and
 * the PFS pin function registers, with PWPR write protection (B0WI/PFSWE).
 * Output pins are exported as GPIO lines ("pin-out", port * 8 + bit) and
 * external input levels can be driven through "pin-in".  Output changes
 * are visible with -trace rx72n_port_*.
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_RX72N_PORT "rx72n-port"
OBJECT_DECLARE_SIMPLE_TYPE(RX72NPortState, RX72N_PORT)

#define NR_PORTS    24
#define NR_PINS     (NR_PORTS * 8)

/* PORT block (0x8C000) */
#define A_PDR       0x00
#define A_PODR      0x20
#define A_PIDR      0x40
#define A_PMR       0x60
#define A_ODR       0x80
#define A_PCR       0xc0
#define A_DSCR      0xe0

/* MPC block (0x8C100) */
#define A_PWPR      0x1f
#define A_DSCR2     0x28
#define A_PFS       0x40

#define PWPR_PFSWE  0x40
#define PWPR_B0WI   0x80

struct RX72NPortState {
    SysBusDevice parent_obj;

    MemoryRegion port_mmio;
    MemoryRegion mpc_mmio;
    qemu_irq out[NR_PINS];

    uint8_t pdr[NR_PORTS], podr[NR_PORTS], pmr[NR_PORTS], pcr[NR_PORTS];
    uint8_t dscr[NR_PORTS], dscr2[NR_PORTS];
    uint8_t odr[NR_PORTS * 2];
    uint8_t ext[NR_PORTS];      /* externally driven input levels */
    uint8_t mpc[0x100];         /* PFCSE..PWPR and PFS registers */
    uint8_t out_level[NR_PORTS];
};

static const char port_name[NR_PORTS] = "0123456789ABCDEFGHJKLMNQ";

static uint8_t pidr(RX72NPortState *s, int p)
{
    uint8_t out = s->pdr[p] & ~s->pmr[p];

    return (out & s->podr[p]) | (~out & (s->ext[p] | s->pcr[p]));
}

static void update_outputs(RX72NPortState *s, int p)
{
    /* pins in output mode drive PODR, others float (reported as 1) */
    uint8_t out = s->pdr[p] & ~s->pmr[p];
    uint8_t level = (out & s->podr[p]) | ~out;
    uint8_t changed = level ^ s->out_level[p];
    int b;

    s->out_level[p] = level;
    for (b = 0; b < 8; b++) {
        if (changed & (1 << b)) {
            trace_rx72n_port_out(port_name[p], b, (level >> b) & 1);
            qemu_set_irq(s->out[p * 8 + b], (level >> b) & 1);
        }
    }
}

static uint64_t port_read(void *opaque, hwaddr addr, unsigned size)
{
    RX72NPortState *s = opaque;
    int p;

    switch (addr) {
    case A_PDR ... A_PDR + NR_PORTS - 1:
        return s->pdr[addr - A_PDR];
    case A_PODR ... A_PODR + NR_PORTS - 1:
        return s->podr[addr - A_PODR];
    case A_PIDR ... A_PIDR + NR_PORTS - 1:
        return pidr(s, addr - A_PIDR);
    case A_PMR ... A_PMR + NR_PORTS - 1:
        return s->pmr[addr - A_PMR];
    case A_ODR ... A_ODR + NR_PORTS * 2 - 1:
        return s->odr[addr - A_ODR];
    case A_PCR ... A_PCR + NR_PORTS - 1:
        return s->pcr[addr - A_PCR];
    case A_DSCR ... A_DSCR + NR_PORTS - 1:
        p = addr - A_DSCR;
        return s->dscr[p];
    default:
        return 0;
    }
}

static void port_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RX72NPortState *s = opaque;
    int p;

    switch (addr) {
    case A_PDR ... A_PDR + NR_PORTS - 1:
        p = addr - A_PDR;
        s->pdr[p] = val;
        update_outputs(s, p);
        break;
    case A_PODR ... A_PODR + NR_PORTS - 1:
        p = addr - A_PODR;
        s->podr[p] = val;
        update_outputs(s, p);
        break;
    case A_PIDR ... A_PIDR + NR_PORTS - 1:
        break;
    case A_PMR ... A_PMR + NR_PORTS - 1:
        p = addr - A_PMR;
        s->pmr[p] = val;
        update_outputs(s, p);
        break;
    case A_ODR ... A_ODR + NR_PORTS * 2 - 1:
        s->odr[addr - A_ODR] = val;
        break;
    case A_PCR ... A_PCR + NR_PORTS - 1:
        s->pcr[addr - A_PCR] = val;
        break;
    case A_DSCR ... A_DSCR + NR_PORTS - 1:
        s->dscr[addr - A_DSCR] = val;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "rx72n-port: write to unknown "
                      "register 0x%" HWADDR_PRIx "\n", 0x8c000 + addr);
        break;
    }
}

static uint64_t mpc_read(void *opaque, hwaddr addr, unsigned size)
{
    RX72NPortState *s = opaque;

    if (addr >= A_DSCR2 && addr < A_DSCR2 + NR_PORTS) {
        return s->dscr2[addr - A_DSCR2];
    }
    return s->mpc[addr];
}

static void mpc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RX72NPortState *s = opaque;

    if (addr == A_PWPR) {
        uint8_t pwpr = s->mpc[A_PWPR];
        if (pwpr & PWPR_B0WI) {
            /* only B0WI can be written while B0WI = 1 */
            s->mpc[A_PWPR] = (pwpr & ~PWPR_B0WI) | (val & PWPR_B0WI);
        } else {
            s->mpc[A_PWPR] = val & (PWPR_B0WI | PWPR_PFSWE);
        }
        return;
    }
    if (addr >= A_DSCR2 && addr < A_DSCR2 + NR_PORTS) {
        s->dscr2[addr - A_DSCR2] = val;
        return;
    }
    if (addr >= A_PFS) {
        if (!(s->mpc[A_PWPR] & PWPR_PFSWE)) {
            qemu_log_mask(LOG_GUEST_ERROR, "rx72n-port: PFS write to "
                          "0x%" HWADDR_PRIx " while PWPR.PFSWE = 0\n",
                          0x8c100 + addr);
            return;
        }
        s->mpc[addr] = val & 0xff;
        trace_rx72n_port_pfs(port_name[(addr - A_PFS) / 8],
                             (addr - A_PFS) & 7, val & 0x3f);
        return;
    }
    s->mpc[addr] = val;
}

static const MemoryRegionOps port_ops = {
    .read = port_read,
    .write = port_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static const MemoryRegionOps mpc_ops = {
    .read = mpc_read,
    .write = mpc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void port_set_input(void *opaque, int n, int level)
{
    RX72NPortState *s = opaque;
    int p = n / 8, b = n % 8;

    if (level) {
        s->ext[p] |= 1 << b;
    } else {
        s->ext[p] &= ~(1 << b);
    }
}

static void port_reset_hold(Object *obj, ResetType type)
{
    RX72NPortState *s = RX72N_PORT(obj);

    memset(s->pdr, 0, sizeof(s->pdr));
    memset(s->podr, 0, sizeof(s->podr));
    memset(s->pmr, 0, sizeof(s->pmr));
    memset(s->pcr, 0, sizeof(s->pcr));
    memset(s->odr, 0, sizeof(s->odr));
    memset(s->dscr, 0, sizeof(s->dscr));
    memset(s->dscr2, 0, sizeof(s->dscr2));
    memset(s->mpc, 0, sizeof(s->mpc));
    memset(s->out_level, 0xff, sizeof(s->out_level));
    s->mpc[A_PWPR] = PWPR_B0WI;
}

static void port_init(Object *obj)
{
    RX72NPortState *s = RX72N_PORT(obj);

    memory_region_init_io(&s->port_mmio, obj, &port_ops, s, "rx72n-port",
                          0x100);
    memory_region_init_io(&s->mpc_mmio, obj, &mpc_ops, s, "rx72n-mpc",
                          0x100);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->port_mmio);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mpc_mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->out, "pin-out", NR_PINS);
    qdev_init_gpio_in_named(DEVICE(obj), port_set_input, "pin-in", NR_PINS);
}

static const VMStateDescription vmstate_rx72n_port = {
    .name = "rx72n-port",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(pdr, RX72NPortState, NR_PORTS),
        VMSTATE_UINT8_ARRAY(podr, RX72NPortState, NR_PORTS),
        VMSTATE_UINT8_ARRAY(pmr, RX72NPortState, NR_PORTS),
        VMSTATE_UINT8_ARRAY(pcr, RX72NPortState, NR_PORTS),
        VMSTATE_UINT8_ARRAY(dscr, RX72NPortState, NR_PORTS),
        VMSTATE_UINT8_ARRAY(dscr2, RX72NPortState, NR_PORTS),
        VMSTATE_UINT8_ARRAY(odr, RX72NPortState, NR_PORTS * 2),
        VMSTATE_UINT8_ARRAY(ext, RX72NPortState, NR_PORTS),
        VMSTATE_UINT8_ARRAY(mpc, RX72NPortState, 0x100),
        VMSTATE_UINT8_ARRAY(out_level, RX72NPortState, NR_PORTS),
        VMSTATE_END_OF_LIST()
    }
};

static void port_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "RX72N I/O ports and MPC";
    dc->vmsd = &vmstate_rx72n_port;
    rc->phases.hold = port_reset_hold;
}

static const TypeInfo port_info = {
    .name = TYPE_RX72N_PORT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RX72NPortState),
    .instance_init = port_init,
    .class_init = port_class_init,
};

static void port_register_types(void)
{
    type_register_static(&port_info);
}

type_init(port_register_types)
