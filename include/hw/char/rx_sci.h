/*
 * Renesas RX SCIg / SCIh / SCIi serial communication interface
 * (asynchronous mode), as found on the RX72N.
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#ifndef HW_CHAR_RX_SCI_H
#define HW_CHAR_RX_SCI_H

#include "chardev/char-fe.h"
#include "hw/core/sysbus.h"
#include "hw/core/clock.h"
#include "qemu/fifo8.h"
#include "qom/object.h"

#define TYPE_RX_SCI "rx-sci"
OBJECT_DECLARE_SIMPLE_TYPE(RXSCIState, RX_SCI)

enum {
    RX_SCI_IRQ_RXI,     /* edge */
    RX_SCI_IRQ_TXI,     /* edge */
    RX_SCI_IRQ_TEI,     /* level */
    RX_SCI_IRQ_ERI,     /* level */
    RX_SCI_NR_IRQ,
};

#define RX_SCI_FIFO_SIZE 16

struct RXSCIState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    CharFrontend chr;
    Clock *pclk;
    QEMUTimer tx_timer;
    QEMUTimer rx_timer;
    qemu_irq irq[RX_SCI_NR_IRQ];

    /* properties */
    bool has_fifo;      /* SCIi (SCI7..SCI11) */
    uint32_t regsize;

    /* registers */
    uint8_t smr, brr, scr, tdr, ssr, rdr, scmr, semr, snfr;
    uint8_t simr1, simr2, simr3, sisr, spmr, mddr, dccr, sptr;
    uint16_t cdr, fcr;
    uint8_t ext[0x20];  /* SCI12 extended serial mode registers etc. */

    /* transmitter */
    bool tdr_full;      /* data waiting in TDR */
    bool tx_busy;       /* shift register busy */
    uint16_t tsr;
    Fifo8 tx_fifo;
    /* receiver */
    Fifo8 rx_fifo;
    uint8_t lsr_fnum;
    bool rdf;           /* FIFO mode: latched receive FIFO data full flag */
    bool tdfe;          /* FIFO mode: latched transmit FIFO data empty */
};

#endif
