/*
 * Renesas RX72N MCU (R5F572NN, 4 MB code flash, 1 MB RAM)
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#ifndef HW_RX_RX72N_H
#define HW_RX_RX72N_H

#include "target/rx/cpu.h"
#include "hw/intc/rx72n_icu.h"
#include "hw/timer/renesas_cmt.h"
#include "hw/char/rx_sci.h"
#include "hw/net/rx_can.h"
#include "hw/net/rx_ether.h"
#include "hw/misc/rx72n_sysctl.h"
#include "qom/object.h"

#define TYPE_RX72N_MCU "rx72n-mcu"
OBJECT_DECLARE_SIMPLE_TYPE(RX72NState, RX72N_MCU)

#define RX72N_RAM_BASE      0x00000000
#define RX72N_RAM_SIZE      (512 * KiB)
#define RX72N_EXPRAM_BASE   0x00800000
#define RX72N_EXPRAM_SIZE   (512 * KiB)
#define RX72N_STBRAM_BASE   0x000a4000
#define RX72N_STBRAM_SIZE   (8 * KiB)
#define RX72N_DFLASH_BASE   0x00100000
#define RX72N_DFLASH_SIZE   (32 * KiB)
#define RX72N_CFLASH_BASE   0xffc00000
#define RX72N_CFLASH_SIZE   (4 * MiB)
#define RX72N_OFS_BASE      0xfe7f5d00
#define RX72N_OFS_SIZE      0x100
#define RX72N_CONFIG_BASE   0xfe7f7d00
#define RX72N_CONFIG_SIZE   0x100

#define RX72N_NR_CMT_UNITS  2
#define RX72N_NR_SCI        13
#define RX72N_NR_CAN        3
#define RX72N_NR_ETHER      2

struct RX72NState {
    DeviceState parent_obj;

    RXCPU cpu;
    RX72NICUState icu;
    RX72NSysCtlState sysctl;
    RCMTState cmt[RX72N_NR_CMT_UNITS];
    RXSCIState sci[RX72N_NR_SCI];
    RXCANState can[RX72N_NR_CAN];
    RXEtherState ether[RX72N_NR_ETHER];
    SysBusDevice *port;
    SysBusDevice *iwdt;
    SysBusDevice *wdt;
    SysBusDevice *dbgcon;

    MemoryRegion *sysmem;
    MemoryRegion ram;
    MemoryRegion expram;
    MemoryRegion stbram;
    MemoryRegion dflash;
    MemoryRegion cflash;
    MemoryRegion ofs;
    MemoryRegion config;
    /*
     * Peripheral I/O window. Little endian: mapped directly. Big endian:
     * reached through io_be, which keeps full-width register values
     * (the register byte addresses are the same in both modes).
     */
    MemoryRegion io;
    MemoryRegion io_be;
    AddressSpace io_as;

    /* properties */
    uint32_t xtal_freq_hz;
    bool watchdog;
    bool gnurx_dfpu_compat;
    bool mstp;          /* hide the registers of modules in module stop */
    bool big_endian;    /* data endianness (OFSM.MDE) */
    CanBusState *canbus[RX72N_NR_CAN];
    Chardev *dbgcon_chr;
    uint32_t sci_console;     /* SCI channel of the first -serial */
};

#endif
