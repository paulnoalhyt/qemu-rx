/*
 * Renesas RX Ethernet controller (ETHERC) + Ethernet DMA controller (EDMAC)
 * with an attached PHY, as found on the RX72N (two channels).
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#ifndef HW_NET_RX_ETHER_H
#define HW_NET_RX_ETHER_H

#include "hw/core/sysbus.h"
#include "net/net.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_RX_ETHER "rx-ether"
OBJECT_DECLARE_SIMPLE_TYPE(RXEtherState, RX_ETHER)

/* MMIO regions */
#define RX_ETHER_MMIO_EDMAC     0
#define RX_ETHER_MMIO_ETHERC    1
#define RX_ETHER_EDMAC_SIZE     0x100
#define RX_ETHER_ETHERC_SIZE    0x100

#define RX_ETHER_MAX_FRAME      2048

/*
 * One ETHERC + EDMAC channel and the PHY on its MII.
 *
 * GPIO / IRQ output 0: EINTn (EDMAC interrupt, a level sent to the ICU
 * group AL1 interrupt).
 *
 * The PHYs of all channels share one MDIO bus (as on boards that wire both
 * PHYs to one ETn_MDC/ETn_MDIO pair): a management frame clocked out
 * through any channel's PIR reaches the PHY with the matching address,
 * on this channel or on the "mdio-peer" channel.
 */
struct RXEtherState {
    SysBusDevice parent_obj;

    MemoryRegion edmac_mmio;
    MemoryRegion etherc_mmio;
    AddressSpace dma_as;
    NICState *nic;
    NICConf conf;
    qemu_irq irq;
    QEMUTimer *an_timer;

    /* EDMAC */
    uint32_t edmr;
    uint32_t edtrr;
    uint32_t edrrr;
    uint32_t tdlar;
    uint32_t rdlar;
    uint32_t eesr;
    uint32_t eesipr;
    uint32_t trscer;
    uint32_t rmfcr;
    uint32_t tftr;
    uint32_t fdr;
    uint32_t rmcr;
    uint32_t tfucr;
    uint32_t rfocr;
    uint32_t iosr;
    uint32_t fcftr;
    uint32_t rpadir;
    uint32_t trimd;
    uint32_t rbwar;
    uint32_t rdfar;
    uint32_t tbrar;
    uint32_t tdfar;
    uint32_t tx_cur;            /* current transmit descriptor */
    uint32_t rx_cur;            /* current receive descriptor */

    /* ETHERC */
    uint32_t ecmr;
    uint32_t rflr;
    uint32_t ecsr;
    uint32_t ecsipr;
    uint32_t pir;
    uint32_t rdmlr;
    uint32_t ipgr;
    uint32_t apr;
    uint32_t mpr;
    uint32_t rfcf;
    uint32_t tpauser;
    uint32_t tpausecr;
    uint32_t bcfrr;
    uint32_t mahr;
    uint32_t malr;
    uint32_t trocr;
    uint32_t cdcr;
    uint32_t lccr;
    uint32_t cndcr;
    uint32_t cefcr;
    uint32_t frecr;
    uint32_t tsfrcr;
    uint32_t tlfrcr;
    uint32_t rfcr;
    uint32_t mafcr;

    /* MDIO management frame decoder (driven by this channel's PIR) */
    uint8_t mdio_state;
    uint8_t mdio_bit;
    uint8_t mdio_ones;
    uint8_t mdio_out;           /* level the PHY drives on MDIO */
    uint32_t mdio_frame;
    uint16_t mdio_rdata;

    /* PHY */
    uint16_t phy_bmcr;
    uint16_t phy_anar;
    uint16_t phy_ctrl1;         /* KSZ8041: 0x1e */
    uint16_t phy_ctrl2;         /* KSZ8041: 0x1f */
    bool phy_an_done;
    bool linksta;               /* current link signal (true: link up) */

    uint8_t frame[RX_ETHER_MAX_FRAME];

    /* properties */
    uint8_t channel;
    uint8_t phy_addr;
    uint32_t an_delay_ms;
    bool linksta_active_low;
    MemoryRegion *dma_mr;
    RXEtherState *mdio_peer;
};

#endif
