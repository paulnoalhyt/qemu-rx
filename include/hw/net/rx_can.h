/*
 * Renesas RX CAN module (RSCAN-less "CAN" peripheral of RX62N/RX63N/RX72N)
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#ifndef HW_NET_RX_CAN_H
#define HW_NET_RX_CAN_H

#include "hw/core/sysbus.h"
#include "hw/core/clock.h"
#include "qemu/timer.h"
#include "net/can_emu.h"
#include "qom/object.h"

#define TYPE_RX_CAN "rx-can"
OBJECT_DECLARE_SIMPLE_TYPE(RXCANState, RX_CAN)

#define RX_CAN_NR_MB    32
#define RX_CAN_FIFO_LEN 4

enum {
    RX_CAN_IRQ_RXF,     /* receive FIFO (edge) */
    RX_CAN_IRQ_TXF,     /* transmit FIFO (edge) */
    RX_CAN_IRQ_RXM,     /* mailbox receive complete (edge) */
    RX_CAN_IRQ_TXM,     /* mailbox transmit complete (edge) */
    RX_CAN_IRQ_ERS,     /* error (level, group BE0) */
    RX_CAN_NR_IRQ,
};

typedef struct RXCANMailbox {
    uint8_t b[16];      /* ID (4), DLC (2), DATA (8), TS (2) */
} RXCANMailbox;

struct RXCANState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq[RX_CAN_NR_IRQ];
    Clock *pclk;
    CanBusState *canbus;
    CanBusClientState bus_client;

    RXCANMailbox mb[RX_CAN_NR_MB];
    uint32_t mkr[8];
    uint32_t fidcr[2];
    uint32_t mkivlr;
    uint32_t mier;
    uint8_t mctl[RX_CAN_NR_MB];
    uint16_t ctlr;
    uint32_t bcr;
    uint8_t rfcr, tfcr;
    uint8_t eier, eifr;
    uint16_t recr, tecr;    /* error counters (TEC > 255: bus off) */
    uint8_t err_state;      /* 0 active, 1 passive, 2 bus off */
    bool ack_errors;        /* injection: no node acknowledges our frames */
    QEMUTimer busoff_timer; /* bus off recovery (128 x 11 recessive bits) */
    QEMUTimer retry_timer;  /* retransmission after an error frame */
    uint8_t ecsr, cssr, msmr, tcr;
    uint16_t afsr;
    uint8_t cssr_work;

    /* operating mode as seen in STR */
    bool sleep;
    uint8_t mode;       /* CANM: 0 operation, 1 reset, 2 halt */

    /* receive / transmit FIFOs (FIFO mailbox mode) */
    RXCANMailbox rxfifo[RX_CAN_FIFO_LEN];
    uint8_t rxfifo_rd, rxfifo_cnt;
    RXCANMailbox txfifo[RX_CAN_FIFO_LEN];
    uint8_t txfifo_rd, txfifo_cnt;

    /* time stamp counter */
    int64_t tsr_base_ns;
    uint16_t tsr_base;

    /* statistics */
    uint64_t tx_frames, rx_frames;
};

#endif
