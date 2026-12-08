/*
 * Renesas RX72N MCU and "rx72n" machine
 *
 * Memory map (R5F572NN):
 *   0x00000000  512 KB on-chip RAM
 *   0x00080000  peripheral I/O registers (unimplemented ones log with
 *               -d unimp)
 *   0x000a4000  8 KB standby RAM
 *   0x00100000  32 KB data flash
 *   0x00800000  512 KB expansion RAM
 *   0xfe7f5d00  option setting memory (MDE / OFS0 / OFS1)
 *   0xfe7f7d00  configuration area (TSCDR, unique ID)
 *   0xffc00000  4 MB code flash, reset vector at 0xfffffffc
 *
 * Peripherals: ICU, CMT0..3, SCI0..12, CAN0..2, ETHERC0/1 + EDMAC0/1 (with
 * a PHY each, on a shared MDIO bus), SYSTEM (clock, reset, protection),
 * RTC / FLASH / BSC / TEMPS storage, I/O ports + MPC, IWDT, WDT and the
 * E1/E2 debug console.
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "qom/object_interfaces.h"
#include "hw/rx/rx72n.h"
#include "hw/char/rx_dbgcon.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/misc/unimp.h"
#include "chardev/char.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/system.h"
#include "net/can_emu.h"
#include "net/net.h"
#include "elf.h"
#include <net/if.h>

/* peripheral addresses */
#define RX72N_IO_BASE       0x00080000
#define RX72N_IO_SIZE       0x00080000
#define RX72N_SYSTEM_BASE   0x00080000
#define RX72N_FLASHCTL_BASE 0x00081000
#define RX72N_BSC_BASE      0x00081300
#define RX72N_DBGCON_BASE   0x00084080
#define RX72N_ICU_BASE      0x00087000
#define RX72N_CMT_BASE      0x00088000
#define RX72N_WDT_BASE      0x00088020
#define RX72N_IWDT_BASE     0x00088030
#define RX72N_PORT_BASE     0x0008c000
#define RX72N_MPC_BASE      0x0008c100
#define RX72N_SYSEXT_BASE   0x0008c280
#define RX72N_RTC_BASE      0x0008c400
#define RX72N_TEMPS_BASE    0x0008c500
#define RX72N_CAN_BASE      0x00090200
#define RX72N_EDMAC_BASE    0x000c0000      /* + 0x200 per channel */
#define RX72N_ETHERC_BASE   0x000c0100      /* + 0x200 per channel */
#define RX72N_GRPAL1_EINT0  4               /* EINT1: bit 5 */

/* SCI channels */
static const struct {
    hwaddr base;
    int rxi;            /* RXI vector, TXI = RXI + 1 */
    int grp;            /* group for TEI / ERI */
    int tei_bit;        /* ERI = TEI + 1 */
    bool fifo;
    bool pclka;
} sci_info[RX72N_NR_SCI] = {
    { 0x0008a000,  58, RX72N_GRP_BL0, 0 },
    { 0x0008a020,  60, RX72N_GRP_BL0, 2 },
    { 0x0008a040,  62, RX72N_GRP_BL0, 4 },
    { 0x0008a060,  80, RX72N_GRP_BL0, 6 },
    { 0x0008a080,  82, RX72N_GRP_BL0, 8 },
    { 0x0008a0a0,  84, RX72N_GRP_BL0, 10 },
    { 0x0008a0c0,  86, RX72N_GRP_BL0, 12 },
    { 0x000d00e0,  98, RX72N_GRP_AL0, 22, true, true },
    { 0x000d0000, 100, RX72N_GRP_AL0, 0, true, true },
    { 0x000d0020, 102, RX72N_GRP_AL0, 4, true, true },
    { 0x000d0040, 104, RX72N_GRP_AL0, 8, true, true },
    { 0x000d0060, 114, RX72N_GRP_AL0, 12, true, true },
    { 0x0008b300, 116, RX72N_GRP_BL0, 16 },
};

static const char *const grp_names[RX72N_NR_GROUPS] = {
    [RX72N_GRP_BE0] = "grpbe0",
    [RX72N_GRP_BL0] = "grpbl0",
    [RX72N_GRP_BL1] = "grpbl1",
    [RX72N_GRP_BL2] = "grpbl2",
    [RX72N_GRP_AL0] = "grpal0",
    [RX72N_GRP_AL1] = "grpal1",
    [RX72N_GRP_IE0] = "grpie0",
};

/* selectable interrupt B source numbers */
#define PERIB_CMI2      1
#define PERIB_CMI3      2
#define PERIB_CAN0_RXF  50      /* RXF, TXF, RXM, TXM, then next channel */

#define VEC_CMI0        28
#define VEC_IWUNI       95
#define VEC_WUNI        96

/* module stop bits: MSTPCR register (0 = A .. 3 = D) and bit number */
#define MSTP(reg, bit) (((reg) << 8) | (bit))
static const uint16_t sci_mstp[RX72N_NR_SCI] = {
    MSTP(1, 31), MSTP(1, 30), MSTP(1, 29), MSTP(1, 28), MSTP(1, 27),
    MSTP(1, 26), MSTP(1, 25), MSTP(1, 24), MSTP(2, 27), MSTP(2, 26),
    MSTP(2, 25), MSTP(2, 24), MSTP(1, 4),
};
static const uint16_t cmt_mstp[RX72N_NR_CMT_UNITS] = {
    MSTP(0, 15), MSTP(0, 14),
};
static const uint16_t can_mstp[RX72N_NR_CAN] = {
    MSTP(1, 0), MSTP(1, 1), MSTP(1, 2),
};
static const uint16_t ether_mstp[RX72N_NR_ETHER] = {
    MSTP(1, 15), MSTP(1, 14),
};

static bool mstp_stopped(RX72NState *s, uint16_t m)
{
    return (rx72n_sysctl_mstpcr(&s->sysctl, m >> 8) >> (m & 0xff)) & 1;
}

/*
 * A module in module stop state does not respond: its registers are
 * hidden, accesses go to the unimplemented-device catch-all (reads as 0,
 * logged with -d unimp).
 */
static void rx72n_mstp_update(void *opaque)
{
    RX72NState *s = opaque;
    int i;

    for (i = 0; i < RX72N_NR_SCI; i++) {
        memory_region_set_enabled(sysbus_mmio_get_region(
                                      SYS_BUS_DEVICE(&s->sci[i]), 0),
                                  !s->mstp || !mstp_stopped(s, sci_mstp[i]));
    }
    for (i = 0; i < RX72N_NR_CMT_UNITS; i++) {
        memory_region_set_enabled(sysbus_mmio_get_region(
                                      SYS_BUS_DEVICE(&s->cmt[i]), 0),
                                  !s->mstp || !mstp_stopped(s, cmt_mstp[i]));
    }
    for (i = 0; i < RX72N_NR_CAN; i++) {
        memory_region_set_enabled(sysbus_mmio_get_region(
                                      SYS_BUS_DEVICE(&s->can[i]), 0),
                                  !s->mstp || !mstp_stopped(s, can_mstp[i]));
    }
    for (i = 0; i < RX72N_NR_ETHER; i++) {
        bool on = !s->mstp || !mstp_stopped(s, ether_mstp[i]);

        memory_region_set_enabled(sysbus_mmio_get_region(
                                      SYS_BUS_DEVICE(&s->ether[i]),
                                      RX_ETHER_MMIO_EDMAC), on);
        memory_region_set_enabled(sysbus_mmio_get_region(
                                      SYS_BUS_DEVICE(&s->ether[i]),
                                      RX_ETHER_MMIO_ETHERC), on);
    }
}

static qemu_irq icu_vec(RX72NState *s, int vec)
{
    return qdev_get_gpio_in_named(DEVICE(&s->icu), "vector", vec);
}

static void rx72n_cpu_reset(void *opaque)
{
    RXCPU *cpu = opaque;

    cpu_reset(CPU(cpu));
}

/*
 * Big-endian mode: the CPU accesses the I/O window with big-endian data
 * accesses. The peripheral models return register values at the
 * register's own width (and use the fixed, big-endian byte addresses for
 * narrower accesses), so forward each access at its own width and give
 * the value back unchanged.
 */
static MemTxResult rx72n_io_be_read(void *opaque, hwaddr addr,
                                    uint64_t *data, unsigned size,
                                    MemTxAttrs attrs)
{
    RX72NState *s = opaque;
    MemTxResult r;

    switch (size) {
    case 1:
        *data = address_space_ldub(&s->io_as, addr, attrs, &r);
        break;
    case 2:
        *data = address_space_lduw_le(&s->io_as, addr, attrs, &r);
        break;
    case 4:
        *data = address_space_ldl_le(&s->io_as, addr, attrs, &r);
        break;
    default:
        *data = address_space_ldq_le(&s->io_as, addr, attrs, &r);
        break;
    }
    return r;
}

static MemTxResult rx72n_io_be_write(void *opaque, hwaddr addr,
                                     uint64_t data, unsigned size,
                                     MemTxAttrs attrs)
{
    RX72NState *s = opaque;
    MemTxResult r;

    switch (size) {
    case 1:
        address_space_stb(&s->io_as, addr, data, attrs, &r);
        break;
    case 2:
        address_space_stw_le(&s->io_as, addr, data, attrs, &r);
        break;
    case 4:
        address_space_stl_le(&s->io_as, addr, data, attrs, &r);
        break;
    default:
        address_space_stq_le(&s->io_as, addr, data, attrs, &r);
        break;
    }
    return r;
}

static const MemoryRegionOps rx72n_io_be_ops = {
    .read_with_attrs = rx72n_io_be_read,
    .write_with_attrs = rx72n_io_be_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8,
               .unaligned = true },
    .impl = { .min_access_size = 1, .max_access_size = 8,
              .unaligned = true },
};

/* map a peripheral MMIO region into the I/O window */
static void rx72n_io_map(RX72NState *s, SysBusDevice *sbd, int n,
                         hwaddr addr)
{
    memory_region_add_subregion(&s->io, addr - RX72N_IO_BASE,
                                sysbus_mmio_get_region(sbd, n));
}

static bool init_rom(MemoryRegion *mr, Object *owner, const char *name,
                     uint64_t size, Error **errp)
{
    if (!memory_region_init_rom(mr, owner, name, size, errp)) {
        return false;
    }
    /* erased flash */
    memset(memory_region_get_ram_ptr(mr), 0xff, size);
    return true;
}

static void rx72n_realize(DeviceState *dev, Error **errp)
{
    RX72NState *s = RX72N_MCU(dev);
    DeviceState *d;
    SysBusDevice *sbd;
    uint8_t *cfg;
    int i;

    if (!s->sysmem) {
        error_setg(errp, "rx72n-mcu: main-bus not set");
        return;
    }

    /* memories */
    if (!memory_region_init_ram(&s->ram, OBJECT(dev), "rx72n.ram",
                                RX72N_RAM_SIZE, errp) ||
        !memory_region_init_ram(&s->expram, OBJECT(dev), "rx72n.expram",
                                RX72N_EXPRAM_SIZE, errp) ||
        !memory_region_init_ram(&s->stbram, OBJECT(dev), "rx72n.stbram",
                                RX72N_STBRAM_SIZE, errp)) {
        return;
    }
    memory_region_add_subregion(s->sysmem, RX72N_RAM_BASE, &s->ram);
    memory_region_add_subregion(s->sysmem, RX72N_EXPRAM_BASE, &s->expram);
    memory_region_add_subregion(s->sysmem, RX72N_STBRAM_BASE, &s->stbram);

    if (!init_rom(&s->cflash, OBJECT(dev), "rx72n.cflash",
                  RX72N_CFLASH_SIZE, errp) ||
        !init_rom(&s->dflash, OBJECT(dev), "rx72n.dflash",
                  RX72N_DFLASH_SIZE, errp) ||
        !init_rom(&s->ofs, OBJECT(dev), "rx72n.ofs", RX72N_OFS_SIZE, errp) ||
        !init_rom(&s->config, OBJECT(dev), "rx72n.config",
                  RX72N_CONFIG_SIZE, errp)) {
        return;
    }
    memory_region_add_subregion(s->sysmem, RX72N_CFLASH_BASE, &s->cflash);
    memory_region_add_subregion(s->sysmem, RX72N_DFLASH_BASE, &s->dflash);
    memory_region_add_subregion(s->sysmem, RX72N_OFS_BASE, &s->ofs);
    memory_region_add_subregion(s->sysmem, RX72N_CONFIG_BASE, &s->config);
    /* configuration area: TSCDR (0x7c) and unique ID (0x90..0x9f) */
    cfg = memory_region_get_ram_ptr(&s->config);
    {
        /* 32-bit words, in the selected data endianness */
        static const struct { int off; uint32_t val; } cfg_words[] = {
            { 0x7c, 0x00000800 },
            { 0x90, 0x52583732 },       /* "27XR" (little endian) */
            { 0x94, 0x0051454d },       /* "MEQ\0" */
            { 0x98, 0x00000001 },
            { 0x9c, 0x00000000 },
        };
        for (i = 0; i < ARRAY_SIZE(cfg_words); i++) {
            if (s->big_endian) {
                stl_be_p(cfg + cfg_words[i].off, cfg_words[i].val);
            } else {
                stl_le_p(cfg + cfg_words[i].off, cfg_words[i].val);
            }
        }
    }

    /* peripheral I/O window */
    memory_region_init(&s->io, OBJECT(dev), "rx72n.io", RX72N_IO_SIZE);
    if (s->big_endian) {
        address_space_init(&s->io_as, &s->io, "rx72n-io");
        memory_region_init_io(&s->io_be, OBJECT(dev), &rx72n_io_be_ops, s,
                              "rx72n.io-be", RX72N_IO_SIZE);
        memory_region_add_subregion(s->sysmem, RX72N_IO_BASE, &s->io_be);
    } else {
        memory_region_add_subregion(s->sysmem, RX72N_IO_BASE, &s->io);
    }

    /* catch-all for unimplemented peripherals */
    d = qdev_new(TYPE_UNIMPLEMENTED_DEVICE);
    object_property_add_child(OBJECT(dev), "peripherals", OBJECT(d));
    qdev_prop_set_string(d, "name", "rx72n.peripherals");
    qdev_prop_set_uint64(d, "size", RX72N_IO_SIZE);
    if (!sysbus_realize_and_unref(SYS_BUS_DEVICE(d), errp)) {
        return;
    }
    memory_region_add_subregion_overlap(&s->io, 0, sysbus_mmio_get_region(
                                            SYS_BUS_DEVICE(d), 0), -1000);
    create_unimplemented_device("rx72n.flash-io", 0x007f0000, 0x10000);

    /* CPU */
    qdev_prop_set_bit(DEVICE(&s->cpu), "gnurx-dfpu-compat",
                      s->gnurx_dfpu_compat);
    qdev_prop_set_bit(DEVICE(&s->cpu), "big-endian", s->big_endian);
    if (!qdev_realize(DEVICE(&s->cpu), NULL, errp)) {
        return;
    }
    qemu_register_reset(rx72n_cpu_reset, &s->cpu);

    /* ICU */
    sbd = SYS_BUS_DEVICE(&s->icu);
    if (!sysbus_realize(sbd, errp)) {
        return;
    }
    rx72n_io_map(s, sbd, 0, RX72N_ICU_BASE);
    qdev_connect_gpio_out_named(DEVICE(sbd), "cpu-irq", 0,
                                qdev_get_gpio_in(DEVICE(&s->cpu), RX_CPU_IRQ));
    qdev_connect_gpio_out_named(DEVICE(sbd), "cpu-fir", 0,
                                qdev_get_gpio_in(DEVICE(&s->cpu), RX_CPU_FIR));
    qdev_connect_gpio_out_named(DEVICE(sbd), "cpu-nmi", 0,
                                qdev_get_gpio_in(DEVICE(&s->cpu), RX_CPU_NMI));
    s->cpu.env.ack = qdev_get_gpio_in_named(DEVICE(sbd), "ack", 0);

    /* system control */
    d = DEVICE(&s->sysctl);
    qdev_prop_set_uint32(d, "xtal-frequency-hz", s->xtal_freq_hz);
    sbd = SYS_BUS_DEVICE(d);
    if (!sysbus_realize(sbd, errp)) {
        return;
    }
    rx72n_io_map(s, sbd, RX72N_SYSCTL_MMIO_SYSTEM, RX72N_SYSTEM_BASE);
    rx72n_io_map(s, sbd, RX72N_SYSCTL_MMIO_FLASH, RX72N_FLASHCTL_BASE);
    rx72n_io_map(s, sbd, RX72N_SYSCTL_MMIO_BSC, RX72N_BSC_BASE);
    rx72n_io_map(s, sbd, RX72N_SYSCTL_MMIO_SYSEXT, RX72N_SYSEXT_BASE);
    rx72n_io_map(s, sbd, RX72N_SYSCTL_MMIO_RTC, RX72N_RTC_BASE);
    rx72n_io_map(s, sbd, RX72N_SYSCTL_MMIO_TEMPS, RX72N_TEMPS_BASE);

    /* CMT: unit 0 = CMT0/1 (vectors 28/29), unit 1 = CMT2/3 (perib 1/2) */
    for (i = 0; i < RX72N_NR_CMT_UNITS; i++) {
        d = DEVICE(&s->cmt[i]);
        qdev_connect_clock_in(d, "pclk",
                              qdev_get_clock_out(DEVICE(&s->sysctl), "pclkb"));
        sbd = SYS_BUS_DEVICE(d);
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        rx72n_io_map(s, sbd, 0, RX72N_CMT_BASE + i * 0x10);
        if (i == 0) {
            sysbus_connect_irq(sbd, 0, icu_vec(s, VEC_CMI0));
            sysbus_connect_irq(sbd, 1, icu_vec(s, VEC_CMI0 + 1));
        } else {
            sysbus_connect_irq(sbd, 0, qdev_get_gpio_in_named(
                                   DEVICE(&s->icu), "perib", PERIB_CMI2));
            sysbus_connect_irq(sbd, 1, qdev_get_gpio_in_named(
                                   DEVICE(&s->icu), "perib", PERIB_CMI3));
        }
    }

    /* SCI */
    for (i = 0; i < RX72N_NR_SCI; i++) {
        d = DEVICE(&s->sci[i]);
        qdev_prop_set_bit(d, "fifo", sci_info[i].fifo);
        qdev_prop_set_uint32(d, "regsize", i == 12 ? 0x40 : 0x20);
        qdev_connect_clock_in(d, "pclk",
                              qdev_get_clock_out(DEVICE(&s->sysctl),
                                                 sci_info[i].pclka ?
                                                 "pclka" : "pclkb"));
        sbd = SYS_BUS_DEVICE(d);
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        rx72n_io_map(s, sbd, 0, sci_info[i].base);
        sysbus_connect_irq(sbd, RX_SCI_IRQ_RXI, icu_vec(s, sci_info[i].rxi));
        sysbus_connect_irq(sbd, RX_SCI_IRQ_TXI,
                           icu_vec(s, sci_info[i].rxi + 1));
        sysbus_connect_irq(sbd, RX_SCI_IRQ_TEI, qdev_get_gpio_in_named(
                               DEVICE(&s->icu), grp_names[sci_info[i].grp],
                               sci_info[i].tei_bit));
        sysbus_connect_irq(sbd, RX_SCI_IRQ_ERI, qdev_get_gpio_in_named(
                               DEVICE(&s->icu), grp_names[sci_info[i].grp],
                               sci_info[i].tei_bit + 1));
    }

    /* CAN */
    for (i = 0; i < RX72N_NR_CAN; i++) {
        int src = PERIB_CAN0_RXF + i * 4;

        d = DEVICE(&s->can[i]);
        if (s->canbus[i]) {
            object_property_set_link(OBJECT(d), "canbus",
                                     OBJECT(s->canbus[i]), &error_abort);
        }
        qdev_connect_clock_in(d, "pclk",
                              qdev_get_clock_out(DEVICE(&s->sysctl), "pclkb"));
        sbd = SYS_BUS_DEVICE(d);
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        rx72n_io_map(s, sbd, 0, RX72N_CAN_BASE + i * 0x1000);
        sysbus_connect_irq(sbd, RX_CAN_IRQ_RXF, qdev_get_gpio_in_named(
                               DEVICE(&s->icu), "perib", src));
        sysbus_connect_irq(sbd, RX_CAN_IRQ_TXF, qdev_get_gpio_in_named(
                               DEVICE(&s->icu), "perib", src + 1));
        sysbus_connect_irq(sbd, RX_CAN_IRQ_RXM, qdev_get_gpio_in_named(
                               DEVICE(&s->icu), "perib", src + 2));
        sysbus_connect_irq(sbd, RX_CAN_IRQ_TXM, qdev_get_gpio_in_named(
                               DEVICE(&s->icu), "perib", src + 3));
        sysbus_connect_irq(sbd, RX_CAN_IRQ_ERS, qdev_get_gpio_in_named(
                               DEVICE(&s->icu), "grpbe0", i));
    }

    /*
     * Ethernet: ETHERC0/1 + EDMAC0/1, EINTn in group AL1. The PHYs (MII
     * management addresses 0 and 1) share one MDIO bus. Network backends
     * are bound in order: the first -nic / -net nic (or the default user
     * network) to ETHER0, the second to ETHER1.
     */
    for (i = 0; i < RX72N_NR_ETHER; i++) {
        d = DEVICE(&s->ether[i]);
        qdev_prop_set_uint8(d, "channel", i);
        qdev_prop_set_uint8(d, "phy-addr", i);
        object_property_set_link(OBJECT(d), "dma-memory", OBJECT(s->sysmem),
                                 &error_abort);
        object_property_set_link(OBJECT(d), "mdio-peer",
                                 OBJECT(&s->ether[i ^ 1]), &error_abort);
        qemu_configure_nic_device(d, true, NULL);
        sbd = SYS_BUS_DEVICE(d);
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        rx72n_io_map(s, sbd, RX_ETHER_MMIO_EDMAC,
                     RX72N_EDMAC_BASE + i * 0x200);
        rx72n_io_map(s, sbd, RX_ETHER_MMIO_ETHERC,
                     RX72N_ETHERC_BASE + i * 0x200);
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in_named(
                               DEVICE(&s->icu), "grpal1",
                               RX72N_GRPAL1_EINT0 + i));
    }

    /* module stop gating */
    s->sysctl.mstp_notify = rx72n_mstp_update;
    s->sysctl.mstp_opaque = s;
    rx72n_mstp_update(s);

    /* I/O ports and MPC */
    s->port = SYS_BUS_DEVICE(qdev_new("rx72n-port"));
    object_property_add_child(OBJECT(dev), "port", OBJECT(s->port));
    if (!sysbus_realize_and_unref(s->port, errp)) {
        return;
    }
    rx72n_io_map(s, s->port, 0, RX72N_PORT_BASE);
    rx72n_io_map(s, s->port, 1, RX72N_MPC_BASE);

    /* watchdogs */
    for (i = 0; i < 2; i++) {
        bool iwdt = i == 0;
        DeviceState *w = qdev_new("rx-wdt");

        object_property_add_child(OBJECT(dev), iwdt ? "iwdt" : "wdt",
                                  OBJECT(w));
        qdev_prop_set_bit(w, "independent", iwdt);
        qdev_prop_set_bit(w, "enabled", s->watchdog);
        qdev_prop_set_uint64(w, "ofs0-addr", RX72N_OFS_BASE + 4);
        qdev_prop_set_bit(w, "big-endian", s->big_endian);
        object_property_set_link(OBJECT(w), "sysctl", OBJECT(&s->sysctl),
                                 &error_abort);
        qdev_connect_clock_in(w, "pclk",
                              qdev_get_clock_out(DEVICE(&s->sysctl), "pclkb"));
        if (!sysbus_realize_and_unref(SYS_BUS_DEVICE(w), errp)) {
            return;
        }
        rx72n_io_map(s, SYS_BUS_DEVICE(w), 0,
                     iwdt ? RX72N_IWDT_BASE : RX72N_WDT_BASE);
        qdev_connect_gpio_out_named(w, "nmi", 0, qdev_get_gpio_in_named(
                                        DEVICE(&s->icu), "nmi",
                                        iwdt ? RX72N_NMI_IWDT :
                                               RX72N_NMI_WDT));
        qdev_connect_gpio_out_named(w, "irq", 0,
                                    icu_vec(s, iwdt ? VEC_IWUNI : VEC_WUNI));
        if (iwdt) {
            s->iwdt = SYS_BUS_DEVICE(w);
        } else {
            s->wdt = SYS_BUS_DEVICE(w);
        }
    }

    /* E1/E2 debug console */
    s->dbgcon = SYS_BUS_DEVICE(qdev_new("rx-dbgcon"));
    object_property_add_child(OBJECT(dev), "dbgcon", OBJECT(s->dbgcon));
    if (s->dbgcon_chr) {
        qdev_prop_set_chr(DEVICE(s->dbgcon), "chardev", s->dbgcon_chr);
    }
    if (!sysbus_realize_and_unref(s->dbgcon, errp)) {
        return;
    }
    if (!s->dbgcon_chr) {
        /* no own chardev: print on the console SCI (output only) */
        rx_dbgcon_set_output_fallback(RX_DBGCON(s->dbgcon),
                                      &s->sci[s->sci_console].chr);
    }
    rx72n_io_map(s, s->dbgcon, 0, RX72N_DBGCON_BASE);
}

static void rx72n_init(Object *obj)
{
    RX72NState *s = RX72N_MCU(obj);
    int i;

    object_initialize_child(obj, "cpu", &s->cpu, TYPE_RX72N_CPU);
    object_initialize_child(obj, "icu", &s->icu, TYPE_RX72N_ICU);
    object_initialize_child(obj, "sysctl", &s->sysctl, TYPE_RX72N_SYSCTL);
    for (i = 0; i < RX72N_NR_CMT_UNITS; i++) {
        object_initialize_child(obj, i ? "cmt1" : "cmt0", &s->cmt[i],
                                TYPE_RENESAS_CMT);
    }
    for (i = 0; i < RX72N_NR_SCI; i++) {
        g_autofree char *name = g_strdup_printf("sci%d", i);
        object_initialize_child(obj, name, &s->sci[i], TYPE_RX_SCI);
    }
    for (i = 0; i < RX72N_NR_CAN; i++) {
        g_autofree char *name = g_strdup_printf("can%d", i);
        object_initialize_child(obj, name, &s->can[i], TYPE_RX_CAN);
    }
    for (i = 0; i < RX72N_NR_ETHER; i++) {
        g_autofree char *name = g_strdup_printf("ether%d", i);
        object_initialize_child(obj, name, &s->ether[i], TYPE_RX_ETHER);
    }
}

static const Property rx72n_properties[] = {
    DEFINE_PROP_LINK("main-bus", RX72NState, sysmem, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT32("xtal-frequency-hz", RX72NState, xtal_freq_hz,
                       16000000),
    DEFINE_PROP_BOOL("watchdog", RX72NState, watchdog, true),
    DEFINE_PROP_BOOL("mstp", RX72NState, mstp, true),
    DEFINE_PROP_BOOL("gnurx-dfpu-compat", RX72NState, gnurx_dfpu_compat,
                     false),
    DEFINE_PROP_BOOL("big-endian", RX72NState, big_endian, false),
    DEFINE_PROP_LINK("canbus0", RX72NState, canbus[0], TYPE_CAN_BUS,
                     CanBusState *),
    DEFINE_PROP_LINK("canbus1", RX72NState, canbus[1], TYPE_CAN_BUS,
                     CanBusState *),
    DEFINE_PROP_LINK("canbus2", RX72NState, canbus[2], TYPE_CAN_BUS,
                     CanBusState *),
};

static void rx72n_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rx72n_realize;
    dc->desc = "Renesas RX72N MCU";
    /* reason: only usable as part of the rx72n machine */
    dc->user_creatable = false;
    device_class_set_props(dc, rx72n_properties);
}

static const TypeInfo rx72n_info = {
    .name = TYPE_RX72N_MCU,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(RX72NState),
    .instance_init = rx72n_init,
    .class_init = rx72n_class_init,
};

/*
 * Machine
 */
#define TYPE_RX72N_MACHINE MACHINE_TYPE_NAME("rx72n")

enum {
    RX72N_ENDIAN_AUTO,
    RX72N_ENDIAN_LITTLE,
    RX72N_ENDIAN_BIG,
};
static const char * const rx72n_endian_names[] = { "auto", "little", "big" };
OBJECT_DECLARE_SIMPLE_TYPE(RX72NMachineState, RX72N_MACHINE)

struct RX72NMachineState {
    MachineState parent_obj;

    RX72NState mcu;
    uint32_t sci_console;
    uint32_t xtal_hz;
    bool watchdog;
    bool mstp;
    bool gnurx_dfpu_compat;
    int endian;                 /* RX72N_ENDIAN_* */
    char *can_if[RX72N_NR_CAN];
    CanBusState *canbus[RX72N_NR_CAN];
    char *dbgcon;
    uint64_t entry;
};

/*
 * Make sure the host SocketCAN interface exists: try to create it as a
 * virtual CAN interface (needs CAP_NET_ADMIN) when it does not.
 */
static void ensure_host_can_if(const char *ifname)
{
    char *argv_add[] = { (char *)"ip", (char *)"link", (char *)"add",
                         (char *)"dev", (char *)ifname, (char *)"type",
                         (char *)"vcan", NULL };
    char *argv_up[] = { (char *)"ip", (char *)"link", (char *)"set",
                        (char *)"dev", (char *)ifname, (char *)"up", NULL };
    g_autoptr(GError) err = NULL;
    gint status = 0;

    if (if_nametoindex(ifname)) {
        return;
    }
    if (!g_spawn_sync(NULL, argv_add, NULL, G_SPAWN_SEARCH_PATH |
                      G_SPAWN_STDOUT_TO_DEV_NULL |
                      G_SPAWN_STDERR_TO_DEV_NULL,
                      NULL, NULL, NULL, NULL, &status, &err) ||
        !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        warn_report("rx72n: SocketCAN interface %s does not exist and could "
                    "not be created (try: ip link add dev %s type vcan && "
                    "ip link set up %s)", ifname, ifname, ifname);
        return;
    }
    g_spawn_sync(NULL, argv_up, NULL, G_SPAWN_SEARCH_PATH |
                 G_SPAWN_STDOUT_TO_DEV_NULL | G_SPAWN_STDERR_TO_DEV_NULL,
                 NULL, NULL, NULL, NULL, &status, NULL);
    info_report("rx72n: created virtual CAN interface %s", ifname);
}

/* create can-bus + can-host-socketcan objects for a host interface */
static CanBusState *create_host_can(int ch, const char *ifname)
{
    g_autofree char *bus_id = g_strdup_printf("rx72n-canbus%d", ch);
    g_autofree char *host_id = g_strdup_printf("rx72n-canhost%d", ch);
    Object *container = object_get_objects_root();
    Object *bus, *host;

    ensure_host_can_if(ifname);

    bus = object_new_with_props(TYPE_CAN_BUS, container, bus_id,
                                &error_fatal, NULL);
    host = object_new_with_props("can-host-socketcan", container, host_id,
                                 &error_fatal,
                                 "if", ifname,
                                 "canbus", bus_id,
                                 NULL);
    (void)host;
    info_report("rx72n: CAN%d connected to host SocketCAN interface %s",
                ch, ifname);
    return CAN_BUS(bus);
}

/*
 * Motorola S-record loader (the Renesas tools produce .mot files).
 * Returns the number of bytes loaded, -1 if the file is not an S-record
 * file, and exits on a malformed file.
 */
static int hexval(const char *p, int n, uint32_t *out)
{
    uint32_t v = 0;
    int i;

    for (i = 0; i < n; i++) {
        int c = g_ascii_xdigit_value(p[i]);
        if (c < 0) {
            return -1;
        }
        v = (v << 4) | c;
    }
    *out = v;
    return 0;
}

static ssize_t load_srec(const char *filename, uint64_t *entry)
{
    g_autofree char *buf = NULL;
    g_autoptr(GByteArray) chunk = g_byte_array_new();
    gsize len;
    char **lines, **l;
    uint32_t chunk_addr = 0;
    ssize_t total = 0;
    int nchunk = 0;

    if (!g_file_get_contents(filename, &buf, &len, NULL) || len < 2 ||
        buf[0] != 'S' || !g_ascii_isdigit(buf[1])) {
        return -1;
    }
    lines = g_strsplit_set(buf, "\r\n", -1);
    for (l = lines; *l; l++) {
        const char *rec = *l;
        uint32_t count, addr, b = 0, sum;
        int alen, i, ndata;

        if (!rec[0]) {
            continue;
        }
        if (rec[0] != 'S' || strlen(rec) < 4 || hexval(rec + 2, 2, &count)) {
            goto bad;
        }
        switch (rec[1]) {
        case '1': case '9':
            alen = 2;
            break;
        case '2': case '8':
            alen = 3;
            break;
        case '3': case '7':
            alen = 4;
            break;
        default:
            continue;   /* S0 header, S5/S6 counts */
        }
        if (strlen(rec) < 4 + count * 2 ||
            hexval(rec + 4, alen * 2, &addr)) {
            goto bad;
        }
        sum = count;
        for (i = 0; i < count; i++) {
            if (hexval(rec + 4 + i * 2, 2, &b)) {
                goto bad;
            }
            if (i < count - 1) {
                sum += b;
            } else if (((~sum) & 0xff) != b) {
                goto bad;
            }
        }
        if (rec[1] >= '7') {
            *entry = addr;
            continue;
        }
        ndata = count - alen - 1;
        if (chunk->len && addr != chunk_addr + chunk->len) {
            g_autofree char *name = g_strdup_printf("%s.%d", filename,
                                                    nchunk++);
            rom_add_blob_fixed(name, chunk->data, chunk->len, chunk_addr);
            g_byte_array_set_size(chunk, 0);
        }
        if (!chunk->len) {
            chunk_addr = addr;
        }
        for (i = 0; i < ndata; i++) {
            hexval(rec + 4 + (alen + i) * 2, 2, &b);
            g_byte_array_append(chunk, (guint8 *)&(uint8_t){ b }, 1);
        }
        total += ndata;
    }
    if (chunk->len) {
        g_autofree char *name = g_strdup_printf("%s.%d", filename, nchunk);
        rom_add_blob_fixed(name, chunk->data, chunk->len, chunk_addr);
    }
    g_strfreev(lines);
    return total;

bad:
    error_report("rx72n: malformed S-record in '%s': %s", filename, *l);
    exit(1);
}

/*
 * Endianness selected by OFSM.MDE in the loaded image: 1 big, 0 little,
 * -1 not present. The option-setting memory holds 32-bit words in the
 * firmware's own data endianness (e.g. .LWORD 0FFFFFFF8H), with all
 * reserved bits 1, so MDE[2:0] = 000b can only be in the last byte.
 */
static int rx72n_mde_endian(void)
{
    uint8_t *p = rom_ptr(RX72N_OFS_BASE, 4);

    if (!p) {
        return -1;
    }
    if ((ldl_be_p(p) & 7) == 0) {
        return 1;
    }
    if ((ldl_le_p(p) & 7) == 7) {
        return 0;
    }
    warn_report("rx72n: OFSM.MDE = %02x %02x %02x %02x selects neither "
                "endian (prohibited setting): using little endian",
                p[0], p[1], p[2], p[3]);
    return 0;
}

/* load -bios / -kernel; returns the endianness the image asks for */
static int rx72n_load_firmware(MachineState *machine, uint64_t *entry)
{
    int elf_endian = -1, mde;

    if (machine->firmware) {
        /* raw code flash image, aligned to the end of the address space */
        int64_t size = get_image_size(machine->firmware, NULL);
        if (size <= 0 || size > RX72N_CFLASH_SIZE ||
            load_image_targphys(machine->firmware, 0x100000000ULL - size,
                                size, NULL) < 0) {
            error_report("rx72n: could not load flash image '%s'",
                         machine->firmware);
            exit(1);
        }
    }
    if (machine->kernel_filename) {
        ssize_t r = load_elf(machine->kernel_filename, NULL, NULL, NULL,
                             entry, NULL, NULL, NULL, ELFDATA2LSB, EM_RX,
                             0, 0);
        if (r >= 0) {
            elf_endian = 0;
        } else if (r == ELF_LOAD_WRONG_ENDIAN) {
            r = load_elf(machine->kernel_filename, NULL, NULL, NULL,
                         entry, NULL, NULL, NULL, ELFDATA2MSB, EM_RX, 0, 0);
            /*
             * Code sections are stored as the flash holds them (32-bit
             * words in big-endian order); the CPU fetches them that way.
             */
            if (r >= 0) {
                elf_endian = 1;
            }
        }
        if (r < 0 && load_srec(machine->kernel_filename, entry) >= 0) {
            r = 0;
        }
        if (r < 0) {
            error_report("rx72n: could not load '%s' (ELF or S-record): %s",
                         machine->kernel_filename, load_elf_strerror(r));
            exit(1);
        }
    }

    mde = rx72n_mde_endian();
    if (elf_endian >= 0 && mde >= 0 && elf_endian != mde) {
        warn_report("rx72n: %s-endian ELF but OFSM.MDE selects %s endian: "
                    "using %s endian", elf_endian ? "big" : "little",
                    mde ? "big" : "little", elf_endian ? "big" : "little");
    }
    return elf_endian >= 0 ? elf_endian : mde;
}

static void rx72n_entry_reset(void *opaque)
{
    RX72NMachineState *m = opaque;

    cpu_set_pc(CPU(&m->mcu.cpu), m->entry);
}

static void rx72n_machine_init(MachineState *machine)
{
    RX72NMachineState *m = RX72N_MACHINE(machine);
    DeviceState *mcu;
    int i, n, image_endian;
    uint64_t entry = 0;
    bool big;
    Chardev *console;

    object_initialize_child(OBJECT(machine), "mcu", &m->mcu, TYPE_RX72N_MCU);
    mcu = DEVICE(&m->mcu);
    object_property_set_link(OBJECT(mcu), "main-bus",
                             OBJECT(get_system_memory()), &error_abort);
    qdev_prop_set_uint32(mcu, "xtal-frequency-hz", m->xtal_hz);
    qdev_prop_set_bit(mcu, "watchdog", m->watchdog);
    qdev_prop_set_bit(mcu, "mstp", m->mstp);
    qdev_prop_set_bit(mcu, "gnurx-dfpu-compat", m->gnurx_dfpu_compat);

    /* CAN buses */
    for (i = 0; i < RX72N_NR_CAN; i++) {
        CanBusState *bus = m->canbus[i];

        if (m->can_if[i] && *m->can_if[i]) {
            if (bus) {
                error_report("rx72n: can%d and canbus%d are mutually "
                             "exclusive", i, i);
                exit(1);
            }
            bus = create_host_can(i, m->can_if[i]);
        }
        if (bus) {
            g_autofree char *prop = g_strdup_printf("canbus%d", i);
            object_property_set_link(OBJECT(mcu), prop, OBJECT(bus),
                                     &error_abort);
        }
    }

    /*
     * Serial ports: the first -serial goes to the console SCI (SCI2 by
     * default, the USB serial port of the RX72N Envision Kit), the following
     * ones to the remaining channels in ascending order.
     */
    if (m->sci_console >= RX72N_NR_SCI) {
        error_report("rx72n: sci-console must be 0..%d", RX72N_NR_SCI - 1);
        exit(1);
    }
    console = serial_hd(0);
    if (console) {
        qdev_prop_set_chr(DEVICE(&m->mcu.sci[m->sci_console]), "chardev",
                          console);
    }
    for (i = 0, n = 1; i < RX72N_NR_SCI; i++) {
        Chardev *chr;
        if (i == m->sci_console) {
            continue;
        }
        chr = serial_hd(n++);
        if (chr) {
            qdev_prop_set_chr(DEVICE(&m->mcu.sci[i]), "chardev", chr);
        }
    }

    /* debug console: explicit chardev, or share a multiplexed console */
    if (m->dbgcon) {
        Chardev *chr = qemu_chr_find(m->dbgcon);
        if (!chr) {
            error_report("rx72n: chardev '%s' not found", m->dbgcon);
            exit(1);
        }
        m->mcu.dbgcon_chr = chr;
    }
    m->mcu.sci_console = m->sci_console;

    /*
     * Firmware first: the data endianness (ELF header or OFSM.MDE in the
     * image) is needed to build the MCU. The loader only records ROM
     * blobs, which are copied into flash at reset.
     */
    image_endian = rx72n_load_firmware(machine, &entry);
    switch (m->endian) {
    case RX72N_ENDIAN_LITTLE:
    case RX72N_ENDIAN_BIG:
        big = m->endian == RX72N_ENDIAN_BIG;
        if (image_endian >= 0 && image_endian != big) {
            warn_report("rx72n: the image is %s endian, running it as %s "
                        "endian (endian=%s)", image_endian ? "big" : "little",
                        big ? "big" : "little", rx72n_endian_names[m->endian]);
        }
        break;
    default:
        big = image_endian > 0;
        if (image_endian < 0 && (machine->firmware ||
                                 machine->kernel_filename)) {
            info_report("rx72n: no OFSM.MDE in the image, running it as "
                        "little endian (use endian=big for big-endian "
                        "firmware)");
        }
        break;
    }
    qdev_prop_set_bit(mcu, "big-endian", big);

    qdev_realize(mcu, NULL, &error_fatal);

    if (machine->kernel_filename && !rom_ptr(0xfffffffc, 4)) {
        /* no reset vector in the image: start at the ELF entry point */
        m->entry = entry;
        qemu_register_reset(rx72n_entry_reset, m);
    }
}

static char *get_endian(Object *obj, Error **errp)
{
    return g_strdup(rx72n_endian_names[RX72N_MACHINE(obj)->endian]);
}

static void set_endian(Object *obj, const char *v, Error **errp)
{
    int i;

    for (i = 0; i < ARRAY_SIZE(rx72n_endian_names); i++) {
        if (!strcmp(v, rx72n_endian_names[i])) {
            RX72N_MACHINE(obj)->endian = i;
            return;
        }
    }
    error_setg(errp, "endian must be auto, little or big");
}

static char *get_can_if(Object *obj, int i)
{
    return g_strdup(RX72N_MACHINE(obj)->can_if[i]);
}

static void set_can_if(Object *obj, int i, const char *value)
{
    RX72NMachineState *m = RX72N_MACHINE(obj);
    g_free(m->can_if[i]);
    m->can_if[i] = g_strdup(value);
}

#define CAN_IF_ACCESSORS(n)                                             \
    static char *get_can##n(Object *obj, Error **errp)                  \
    {                                                                   \
        return get_can_if(obj, n);                                      \
    }                                                                   \
    static void set_can##n(Object *obj, const char *v, Error **errp)    \
    {                                                                   \
        set_can_if(obj, n, v);                                          \
    }

CAN_IF_ACCESSORS(0)
CAN_IF_ACCESSORS(1)
CAN_IF_ACCESSORS(2)

static char *get_dbgcon(Object *obj, Error **errp)
{
    return g_strdup(RX72N_MACHINE(obj)->dbgcon);
}

static void set_dbgcon(Object *obj, const char *v, Error **errp)
{
    RX72NMachineState *m = RX72N_MACHINE(obj);
    g_free(m->dbgcon);
    m->dbgcon = g_strdup(v);
}

static bool get_watchdog(Object *obj, Error **errp)
{
    return RX72N_MACHINE(obj)->watchdog;
}

static void set_watchdog(Object *obj, bool v, Error **errp)
{
    RX72N_MACHINE(obj)->watchdog = v;
}

static bool get_mstp(Object *obj, Error **errp)
{
    return RX72N_MACHINE(obj)->mstp;
}

static void set_mstp(Object *obj, bool v, Error **errp)
{
    RX72N_MACHINE(obj)->mstp = v;
}

static bool get_gnurx(Object *obj, Error **errp)
{
    return RX72N_MACHINE(obj)->gnurx_dfpu_compat;
}

static void set_gnurx(Object *obj, bool v, Error **errp)
{
    RX72N_MACHINE(obj)->gnurx_dfpu_compat = v;
}

static void rx72n_machine_instance_init(Object *obj)
{
    RX72NMachineState *m = RX72N_MACHINE(obj);
    int i;

    m->sci_console = 2;
    m->xtal_hz = 16000000;
    m->watchdog = true;
    m->mstp = true;
    object_property_add_uint32_ptr(obj, "sci-console", &m->sci_console,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "sci-console",
                                    "SCI channel connected to the first "
                                    "-serial (default 2)");
    object_property_add_uint32_ptr(obj, "xtal", &m->xtal_hz,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "xtal",
                                    "Main clock oscillator frequency in Hz "
                                    "(default 16000000)");
    for (i = 0; i < RX72N_NR_CAN; i++) {
        g_autofree char *name = g_strdup_printf("canbus%d", i);
        object_property_add_link(obj, name, TYPE_CAN_BUS,
                                 (Object **)&m->canbus[i],
                                 object_property_allow_set_link,
                                 OBJ_PROP_LINK_STRONG);
        object_property_set_description(obj, name,
                                        "can-bus object for this CAN "
                                        "channel");
    }
}

static void rx72n_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    static const char * const valid_cpu_types[] = { TYPE_RX72N_CPU, NULL };

    mc->desc = "Renesas RX72N (R5F572NN) MCU board";
    mc->init = rx72n_machine_init;
    mc->default_cpu_type = TYPE_RX72N_CPU;
    mc->valid_cpu_types = valid_cpu_types;
    mc->default_ram_size = 0;
    mc->no_parallel = 1;
    mc->no_floppy = 1;
    mc->no_cdrom = 1;

    object_class_property_add_str(oc, "can0", get_can0, set_can0);
    object_class_property_set_description(oc, "can0",
        "Host SocketCAN interface for CAN0 (created as vcan if missing)");
    object_class_property_add_str(oc, "can1", get_can1, set_can1);
    object_class_property_set_description(oc, "can1",
        "Host SocketCAN interface for CAN1 (created as vcan if missing)");
    object_class_property_add_str(oc, "can2", get_can2, set_can2);
    object_class_property_set_description(oc, "can2",
        "Host SocketCAN interface for CAN2 (created as vcan if missing)");
    object_class_property_add_str(oc, "dbgcon", get_dbgcon, set_dbgcon);
    object_class_property_set_description(oc, "dbgcon",
        "Chardev id for the E1/E2 debug console (charput)");
    object_class_property_add_bool(oc, "watchdog", get_watchdog,
                                   set_watchdog);
    object_class_property_set_description(oc, "watchdog",
        "Emulate IWDT/WDT time-outs (default on)");
    object_class_property_add_bool(oc, "gnurx-dfpu-compat", get_gnurx,
                                   set_gnurx);
    object_class_property_set_description(oc, "gnurx-dfpu-compat",
        "Run DFPU code as the GNURX 14.2 toolchain assumes (DMOV.D "
        "displacement x4, inverted DCMPUN) instead of as the hardware "
        "manual specifies (default off)");
    object_class_property_add_str(oc, "endian", get_endian, set_endian);
    object_class_property_set_description(oc, "endian",
        "Data endianness: auto (default: from the ELF header or OFSM.MDE "
        "in the image, else little), little or big");
    object_class_property_add_bool(oc, "mstp", get_mstp, set_mstp);
    object_class_property_set_description(oc, "mstp",
        "Hide the registers of modules in module stop state (default on)");
}

static const TypeInfo rx72n_machine_info = {
    .name = TYPE_RX72N_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(RX72NMachineState),
    .instance_init = rx72n_machine_instance_init,
    .class_init = rx72n_machine_class_init,
};

static void rx72n_register_types(void)
{
    type_register_static(&rx72n_info);
    type_register_static(&rx72n_machine_info);
}

type_init(rx72n_register_types)
