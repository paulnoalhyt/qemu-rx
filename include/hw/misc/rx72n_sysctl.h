/*
 * RX72N system control: clock generation, register write protection,
 * module stop, resets, plus small store-only blocks used by the startup
 * code (FLASH wait states, BSC, RTC sub-clock control, TEMPS).
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#ifndef HW_MISC_RX72N_SYSCTL_H
#define HW_MISC_RX72N_SYSCTL_H

#include "hw/core/sysbus.h"
#include "hw/core/clock.h"
#include "qom/object.h"

#define TYPE_RX72N_SYSCTL "rx72n-sysctl"
OBJECT_DECLARE_SIMPLE_TYPE(RX72NSysCtlState, RX72N_SYSCTL)

/* MMIO regions, in sysbus_mmio order */
enum {
    RX72N_SYSCTL_MMIO_SYSTEM,   /* 0x00080000, 0x400 */
    RX72N_SYSCTL_MMIO_FLASH,    /* 0x00081000, 0x100 (ROMCE, MEMWAIT, ...) */
    RX72N_SYSCTL_MMIO_BSC,      /* 0x00081300, 0x20 */
    RX72N_SYSCTL_MMIO_SYSEXT,   /* 0x0008C280, 0x80 (RSTSR0/1, DPSBY, ...) */
    RX72N_SYSCTL_MMIO_RTC,      /* 0x0008C400, 0x80 */
    RX72N_SYSCTL_MMIO_TEMPS,    /* 0x0008C500, 0x10 */
    RX72N_SYSCTL_NR_MMIO,
};

/* RSTSR2 */
#define RX72N_RSTSR2_IWDTRF 0x01
#define RX72N_RSTSR2_WDTRF  0x02
#define RX72N_RSTSR2_SWRF   0x04

struct RX72NSysCtlState {
    SysBusDevice parent_obj;

    MemoryRegion mmio[RX72N_SYSCTL_NR_MMIO];

    uint32_t xtal_hz;
    uint8_t sys[0x400];
    uint8_t flash[0x100];
    uint8_t bsc[0x20];
    uint8_t sysext[0x80];
    uint8_t rtc[0x80];
    uint8_t temps[0x10];

    /* reset flags that survive non power-on resets */
    uint8_t rstsr0, rstsr1, rstsr2;
    bool cold;

    Clock *iclk, *pclka, *pclkb, *pclkc, *pclkd, *fclk, *bclk;

    /* called whenever MSTPCRA..D may have changed */
    void (*mstp_notify)(void *opaque);
    void *mstp_opaque;
};

/* MSTPCRA..D value (reg 0..3) */
uint32_t rx72n_sysctl_mstpcr(RX72NSysCtlState *s, int reg);

/* record the cause of the next reset (RSTSR2 bit) and request it */
void rx72n_sysctl_reset_request(RX72NSysCtlState *s, uint8_t rstsr2_flag);

#endif
