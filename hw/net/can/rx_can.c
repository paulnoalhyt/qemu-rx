/*
 * Renesas RX CAN module (RX62N / RX63N / RX64M / RX72N "CAN")
 *
 * Each channel is a QEMU CAN bus client ("canbus" link property), so it can
 * be connected to other emulated controllers or, through a
 * can-host-socketcan object, to a SocketCAN interface on the host.
 *
 * Emulated:
 * - 32 mailboxes (ID / DLC / 8 data bytes / time stamp)
 * - normal mailbox mode and FIFO mailbox mode (MB24..27 transmit FIFO,
 *   MB28..31 receive FIFO)
 * - acceptance filtering: MKR0..7, MKIVLR, FIDCR0/1, standard / extended /
 *   mixed ID formats (CTLR.IDFM), data / remote frames
 * - overwrite / overrun mode (CTLR.MLM), ID or mailbox number transmit
 *   priority (CTLR.TPM), transmit abort (TRMABT)
 * - operation / reset / halt / sleep modes, mirrored in STR immediately
 * - RXM / TXM / RXF / TXF interrupts (MIER) and the ERS error interrupt
 *   (EIER / EIFR)
 * - test modes: listen only, self test 0 (external loopback) and self
 *   test 1 (internal loopback)
 * - time stamp counter (TSR) running at the configured bit rate
 * - mailbox search (MSMR / MSSR / CSSR) and acceptance filter support (AFSR)
 *
 * Error handling: the emulated bus itself never produces errors, but bus
 * errors can be injected at run time through QOM properties (qom-set on
 * /machine/mcu/canN):
 *   tec, rec        set the error counters (TEC > 255 = bus off)
 *   inject-error    "stuff", "form", "ack", "crc", "bit0", "bit1" for an
 *                   error while transmitting (TEC += 8), "rx-<type>" for an
 *                   error while receiving (REC += 1)
 *   ack-errors      true: nobody acknowledges our frames, transmissions
 *                   fail with ACK errors and are retried
 * Fault confinement follows ISO 11898-1 (error warning at 96, error passive
 * at 128, bus off above 255, ACK errors in error passive do not count),
 * successful frames decrement the counters, EIFR / ECSR / STR.EPST / BOST
 * and the ERS interrupt are updated, and bus off recovery honours CTLR.BOM
 * and RBOC.  The bit timing (BCR) drives the time stamp counter and the
 * recovery / retry timing.
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bitops.h"
#include "qemu/timer.h"
#include "qemu/host-utils.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/net/rx_can.h"
#include "migration/vmstate.h"
#include "trace.h"

#define A_MB        0x000
#define A_MKR       0x200
#define A_FIDCR0    0x220
#define A_FIDCR1    0x224
#define A_MKIVLR    0x228
#define A_MIER      0x22c
#define A_MCTL      0x620
#define A_CTLR      0x640
#define A_STR       0x642
#define A_BCR       0x644
#define A_RFCR      0x648
#define A_RFPCR     0x649
#define A_TFCR      0x64a
#define A_TFPCR     0x64b
#define A_EIER      0x64c
#define A_EIFR      0x64d
#define A_RECR      0x64e
#define A_TECR      0x64f
#define A_ECSR      0x650
#define A_CSSR      0x651
#define A_MSSR      0x652
#define A_MSMR      0x653
#define A_TSR       0x654
#define A_AFSR      0x656
#define A_TCR       0x658
#define RX_CAN_MMIO_SIZE 0x660

/* MCTL */
#define MCTL_SENTDATA   0x01    /* transmit */
#define MCTL_NEWDATA    0x01    /* receive */
#define MCTL_TRMACTIVE  0x02    /* transmit */
#define MCTL_INVALDATA  0x02    /* receive */
#define MCTL_TRMABT     0x04    /* transmit */
#define MCTL_MSGLOST    0x04    /* receive */
#define MCTL_ONESHOT    0x10
#define MCTL_RECREQ     0x40
#define MCTL_TRMREQ     0x80

/* CTLR */
#define CTLR_MBM        0x0001
#define CTLR_IDFM_SHIFT 1
#define CTLR_IDFM_MASK  0x0006
#define CTLR_MLM        0x0008
#define CTLR_TPM        0x0010
#define CTLR_TSRC       0x0020
#define CTLR_TSPS_SHIFT 6
#define CTLR_CANM_SHIFT 8
#define CTLR_CANM_MASK  0x0300
#define CTLR_SLPM       0x0400

#define IDFM_STANDARD   0
#define IDFM_EXTENDED   1
#define IDFM_MIXED      2

#define CANM_OPERATION  0
#define CANM_RESET      1
#define CANM_HALT       2

/* STR */
#define STR_NDST        0x0001
#define STR_SDST        0x0002
#define STR_RFST        0x0004
#define STR_TFST        0x0008
#define STR_NMLST       0x0010
#define STR_FMLST       0x0020
#define STR_TABST       0x0040
#define STR_EST         0x0080
#define STR_RSTST       0x0100
#define STR_HLTST       0x0200
#define STR_SLPST       0x0400

/* RFCR / TFCR */
#define RFCR_RFE        0x01
#define RFCR_RFMLF      0x10
#define RFCR_RFFST      0x20
#define RFCR_RFWST      0x40
#define RFCR_RFEST      0x80
#define TFCR_TFE        0x01
#define TFCR_TFFST      0x40
#define TFCR_TFEST      0x80

/* TCR */
#define TCR_TSTE        0x01
#define TSTM_LISTEN     1
#define TSTM_EXT_LOOP   2
#define TSTM_INT_LOOP   3

/* mailbox ID register */
#define ID_IDE          (1u << 31)
#define ID_RTR          (1u << 30)
#define ID_SID_SHIFT    18
#define ID_SID_MASK     (0x7ffu << ID_SID_SHIFT)
#define ID_EID_MASK     0x3ffffu
#define ID_ALL_MASK     (ID_SID_MASK | ID_EID_MASK)

/* MIER bits in FIFO mailbox mode */
#define MIER_TXF_EN     (1u << 24)
#define MIER_TXF_EMPTY  (1u << 25)
#define MIER_RXF_EN     (1u << 28)
#define MIER_RXF_WARN   (1u << 29)

#define TX_FIFO_MB      24
#define TX_FIFO_SEL     RX_CAN_NR_MB    /* try_transmit: the TX FIFO */
#define RX_FIFO_MB      28

static bool fifo_mode(RXCANState *s)
{
    return s->ctlr & CTLR_MBM;
}

static int idfm(RXCANState *s)
{
    return (s->ctlr & CTLR_IDFM_MASK) >> CTLR_IDFM_SHIFT;
}

static int nr_normal_mb(RXCANState *s)
{
    return fifo_mode(s) ? TX_FIFO_MB : RX_CAN_NR_MB;
}

static int test_mode(RXCANState *s)
{
    return (s->tcr & TCR_TSTE) ? (s->tcr >> 1) & 3 : 0;
}

static uint32_t mb_id(const RXCANMailbox *m)
{
    return ldl_le_p(&m->b[0]);
}

static bool on_bus(RXCANState *s)
{
    return s->mode == CANM_OPERATION && !s->sleep;
}

#define ERR_ACTIVE      0
#define ERR_PASSIVE     1
#define ERR_BUSOFF      2

/* EIFR */
#define EIF_BEIF        0x01
#define EIF_EWIF        0x02
#define EIF_EPIF        0x04
#define EIF_BOEIF       0x08
#define EIF_BORIF       0x10
#define EIF_ORIF        0x20
#define EIF_OLIF        0x40
#define EIF_BLIF        0x80

/* CTLR */
#define CTLR_BOM_SHIFT  11
#define CTLR_RBOC       0x2000

static bool bus_active(RXCANState *s)
{
    return on_bus(s) && s->err_state != ERR_BUSOFF;
}

/*
 * Time stamp counter
 */
static uint64_t bit_time_ns(RXCANState *s)
{
    uint64_t hz = clock_has_source(s->pclk) ? clock_get_hz(s->pclk) : 0;
    uint32_t brp = extract32(s->bcr, 16, 10) + 1;
    uint32_t tseg1 = extract32(s->bcr, 28, 4) + 1;
    uint32_t tseg2 = extract32(s->bcr, 8, 3) + 1;
    uint32_t tq = 1 + tseg1 + tseg2;

    if (hz == 0) {
        return 2000;    /* assume 500 kbit/s */
    }
    return muldiv64((uint64_t)brp * tq, NANOSECONDS_PER_SECOND, hz);
}

static uint16_t tsr_value(RXCANState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t unit;

    if (!on_bus(s)) {
        return s->tsr_base;
    }
    unit = bit_time_ns(s) << ((s->ctlr >> CTLR_TSPS_SHIFT) & 3);
    if (unit == 0) {
        return s->tsr_base;
    }
    return s->tsr_base + (now - s->tsr_base_ns) / unit;
}

static void tsr_freeze(RXCANState *s)
{
    s->tsr_base = tsr_value(s);
    s->tsr_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

/*
 * Interrupts
 */
static void update_ers(RXCANState *s)
{
    qemu_set_irq(s->irq[RX_CAN_IRQ_ERS], (s->eifr & s->eier) != 0);
}

static void ctlr_write(RXCANState *s, uint16_t val);

/* re-evaluate the fault confinement state after a counter change */
static void err_update(RXCANState *s)
{
    uint8_t old = s->err_state;
    bool warn_old = s->eifr & EIF_EWIF;

    if (s->tecr > 255) {
        s->err_state = ERR_BUSOFF;
    } else if (old == ERR_BUSOFF) {
        /* leaving bus off only happens through err_busoff_recover() */
    } else if (s->tecr >= 128 || s->recr >= 128) {
        s->err_state = ERR_PASSIVE;
    } else {
        s->err_state = ERR_ACTIVE;
    }
    if ((s->tecr >= 96 || s->recr >= 96) && !warn_old &&
        s->err_state != ERR_BUSOFF) {
        s->eifr |= EIF_EWIF;
    }
    if (s->err_state == ERR_PASSIVE && old == ERR_ACTIVE) {
        s->eifr |= EIF_EPIF;
    }
    if (s->err_state == ERR_BUSOFF && old != ERR_BUSOFF) {
        int bom = (s->ctlr >> CTLR_BOM_SHIFT) & 3;
        s->eifr |= EIF_BOEIF;
        trace_rx_can_error_state(s->err_state, s->tecr, s->recr);
        if (bom == 1) {
            /* BOM = 01: enter halt mode at the start of bus off */
            ctlr_write(s, (s->ctlr & ~CTLR_CANM_MASK) |
                          (CANM_HALT << CTLR_CANM_SHIFT));
        }
        if (bom != 3) {
            /* recovery after 128 occurrences of 11 recessive bits */
            timer_mod(&s->busoff_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      128 * 11 * bit_time_ns(s));
        }
    } else if (old != s->err_state) {
        trace_rx_can_error_state(s->err_state, s->tecr, s->recr);
    }
    update_ers(s);
}

static void try_transmit(RXCANState *s);

static void err_busoff_recover(RXCANState *s)
{
    int bom = (s->ctlr >> CTLR_BOM_SHIFT) & 3;

    timer_del(&s->busoff_timer);
    if (s->err_state != ERR_BUSOFF) {
        return;
    }
    s->tecr = s->recr = 0;
    s->err_state = ERR_ACTIVE;
    s->eifr |= EIF_BORIF;
    trace_rx_can_error_state(s->err_state, s->tecr, s->recr);
    if (bom == 2) {
        /* BOM = 10: enter halt mode at the end of bus off */
        ctlr_write(s, (s->ctlr & ~CTLR_CANM_MASK) |
                      (CANM_HALT << CTLR_CANM_SHIFT));
    }
    update_ers(s);
    try_transmit(s);
}

static void busoff_timer_cb(void *opaque)
{
    err_busoff_recover(opaque);
}

static void retry_timer_cb(void *opaque)
{
    try_transmit(opaque);
}

/* a bus error was detected: ECSR flag, BEIF, counters */
static void err_bus_error(RXCANState *s, uint8_t ecsr_bit, bool tx)
{
    s->ecsr |= ecsr_bit;
    s->eifr |= EIF_BEIF;
    if (tx) {
        /* ACK errors of an error passive transmitter do not count */
        if (!(ecsr_bit == 0x04 && s->err_state == ERR_PASSIVE)) {
            s->tecr += 8;
        }
    } else if (s->recr < 255) {
        s->recr += 1;
    }
    err_update(s);
}

static void err_tx_ok(RXCANState *s)
{
    if (s->tecr > 0) {
        s->tecr--;
        err_update(s);
    }
}

static void err_rx_ok(RXCANState *s)
{
    if (s->recr > 127) {
        s->recr = 120;
        err_update(s);
    } else if (s->recr > 0) {
        s->recr--;
        err_update(s);
    }
}

static void pulse(RXCANState *s, int n)
{
    trace_rx_can_irq(n);
    qemu_irq_pulse(s->irq[n]);
}

/*
 * Frame conversion
 */
static void frame_to_mb(RXCANState *s, const qemu_can_frame *f,
                        RXCANMailbox *m)
{
    uint32_t id;
    uint8_t len = MIN(f->can_dlc, 8);

    if (f->can_id & QEMU_CAN_EFF_FLAG) {
        id = ID_IDE | (f->can_id & QEMU_CAN_EFF_MASK);
    } else {
        id = (f->can_id & QEMU_CAN_SFF_MASK) << ID_SID_SHIFT;
    }
    if (f->can_id & QEMU_CAN_RTR_FLAG) {
        id |= ID_RTR;
    }
    memset(m->b, 0, sizeof(m->b));
    stl_le_p(&m->b[0], id);
    stw_le_p(&m->b[4], MIN(f->can_dlc, 15));
    memcpy(&m->b[6], f->data, len);
    stw_le_p(&m->b[14], tsr_value(s));
}

static void mb_to_frame(RXCANState *s, const RXCANMailbox *m,
                        qemu_can_frame *f)
{
    uint32_t id = mb_id(m);
    bool ext;

    switch (idfm(s)) {
    case IDFM_STANDARD:
        ext = false;
        break;
    case IDFM_EXTENDED:
        ext = true;
        break;
    default:
        ext = id & ID_IDE;
        break;
    }
    memset(f, 0, sizeof(*f));
    if (ext) {
        f->can_id = QEMU_CAN_EFF_FLAG | (id & QEMU_CAN_EFF_MASK);
    } else {
        f->can_id = (id >> ID_SID_SHIFT) & QEMU_CAN_SFF_MASK;
    }
    if (id & ID_RTR) {
        f->can_id |= QEMU_CAN_RTR_FLAG;
    }
    f->can_dlc = MIN(lduw_le_p(&m->b[4]) & 0xf, 8);
    if (!(id & ID_RTR)) {
        memcpy(f->data, &m->b[6], f->can_dlc);
    }
}

/*
 * Reception
 */
static bool id_match(RXCANState *s, uint32_t mbid, uint32_t mask,
                     uint32_t fid)
{
    bool ext = fid & ID_IDE;
    uint32_t idmask = ext ? ID_ALL_MASK : ID_SID_MASK;

    if (idfm(s) == IDFM_MIXED && ((mbid ^ fid) & ID_IDE)) {
        return false;
    }
    if ((mbid ^ fid) & ID_RTR) {
        return false;
    }
    return ((mbid ^ fid) & mask & idmask) == 0;
}

static void rx_fifo_push(RXCANState *s, const RXCANMailbox *m)
{
    bool was_warn;

    if (s->rxfifo_cnt == RX_CAN_FIFO_LEN) {
        s->rfcr |= RFCR_RFMLF;
        if (!(s->ctlr & CTLR_MLM)) {
            /* overwrite mode: the newest message is replaced */
            int last = (s->rxfifo_rd + RX_CAN_FIFO_LEN - 1) % RX_CAN_FIFO_LEN;
            s->rxfifo[last] = *m;
        }
        return;
    }
    was_warn = s->rxfifo_cnt >= 3;
    s->rxfifo[(s->rxfifo_rd + s->rxfifo_cnt) % RX_CAN_FIFO_LEN] = *m;
    s->rxfifo_cnt++;
    if (s->mier & MIER_RXF_EN) {
        if (!(s->mier & MIER_RXF_WARN) || (!was_warn && s->rxfifo_cnt >= 3)) {
            pulse(s, RX_CAN_IRQ_RXF);
        }
    }
}

static void receive_frame(RXCANState *s, const qemu_can_frame *f)
{
    RXCANMailbox m;
    uint32_t fid;
    int j;

    if (f->flags & QEMU_CAN_FRMF_TYPE_FD) {
        return;
    }
    if (f->can_id & QEMU_CAN_ERR_FLAG) {
        return;
    }
    if (idfm(s) == IDFM_STANDARD && (f->can_id & QEMU_CAN_EFF_FLAG)) {
        return;
    }
    if (idfm(s) == IDFM_EXTENDED && !(f->can_id & QEMU_CAN_EFF_FLAG)) {
        return;
    }
    if (s->err_state == ERR_BUSOFF) {
        return;
    }
    frame_to_mb(s, f, &m);
    fid = mb_id(&m);
    s->rx_frames++;
    err_rx_ok(s);

    for (j = 0; j < nr_normal_mb(s); j++) {
        uint8_t ctl = s->mctl[j];
        uint32_t mask;

        if (!(ctl & MCTL_RECREQ) || (ctl & MCTL_TRMREQ)) {
            continue;
        }
        mask = (s->mkivlr & (1u << j)) ? ~0u : s->mkr[j / 4];
        if (!id_match(s, mb_id(&s->mb[j]), mask, fid)) {
            continue;
        }
        trace_rx_can_rx_mb(f->can_id, j);
        if (ctl & MCTL_NEWDATA) {
            s->mctl[j] |= MCTL_MSGLOST;
            if (s->ctlr & CTLR_MLM) {
                /* overrun mode: the new message is discarded */
                return;
            }
        }
        if (idfm(s) == IDFM_STANDARD) {
            /* keep IDE / EID as programmed in standard ID mode */
            uint32_t id = (mb_id(&s->mb[j]) & ~(ID_SID_MASK | ID_RTR)) |
                          (fid & (ID_SID_MASK | ID_RTR));
            stl_le_p(&m.b[0], id);
        }
        s->mb[j] = m;
        s->mctl[j] |= MCTL_NEWDATA;
        if (s->mier & (1u << j)) {
            pulse(s, RX_CAN_IRQ_RXM);
        }
        return;
    }

    /* receive FIFO */
    if (fifo_mode(s) && (s->rfcr & RFCR_RFE)) {
        if (id_match(s, s->fidcr[0], s->mkr[6], fid) ||
            id_match(s, s->fidcr[1], s->mkr[7], fid)) {
            trace_rx_can_rx_mb(f->can_id, RX_FIFO_MB);
            rx_fifo_push(s, &m);
            return;
        }
    }
    trace_rx_can_rx_drop(f->can_id);
}

/*
 * Transmission
 */
/* returns false when the transmission failed (error frame) */
static bool deliver(RXCANState *s, const RXCANMailbox *m)
{
    qemu_can_frame f;
    int tm = test_mode(s);

    if (s->ack_errors && tm != TSTM_INT_LOOP && tm != TSTM_EXT_LOOP) {
        err_bus_error(s, 0x04, true);   /* AEF */
        return false;
    }
    mb_to_frame(s, m, &f);
    trace_rx_can_tx(f.can_id, f.can_dlc);
    s->tx_frames++;
    if (tm != TSTM_INT_LOOP && s->bus_client.bus) {
        can_bus_client_send(&s->bus_client, &f, 1);
    }
    if (tm == TSTM_INT_LOOP || tm == TSTM_EXT_LOOP) {
        receive_frame(s, &f);
    }
    err_tx_ok(s);
    return true;
}

static bool mb_tx_pending(RXCANState *s, int j)
{
    uint8_t ctl = s->mctl[j];

    return (ctl & MCTL_TRMREQ) && !(ctl & MCTL_RECREQ) &&
           !(ctl & (MCTL_SENTDATA | MCTL_TRMABT));
}

/* arbitration key: lower wins (bit order of the CAN arbitration field) */
static uint64_t tx_key(RXCANState *s, const RXCANMailbox *m, int j)
{
    qemu_can_frame f;
    uint32_t arb, sid, rtr;

    if (s->ctlr & CTLR_TPM) {
        return j;
    }
    mb_to_frame(s, m, &f);
    rtr = (f.can_id & QEMU_CAN_RTR_FLAG) ? 1 : 0;
    if (f.can_id & QEMU_CAN_EFF_FLAG) {
        uint32_t id = f.can_id & QEMU_CAN_EFF_MASK;
        sid = id >> 18;
        /* SID, SRR = 1, IDE = 1, EID, RTR */
        arb = (sid << 21) | (1u << 20) | (1u << 19) |
              ((id & 0x3ffff) << 1) | rtr;
    } else {
        sid = f.can_id & QEMU_CAN_SFF_MASK;
        /* SID, RTR, IDE = 0 */
        arb = (sid << 21) | (rtr << 20);
    }
    return ((uint64_t)arb << 8) | j;
}

static void tx_fifo_sent(RXCANState *s)
{
    assert(s->txfifo_cnt > 0);
    s->txfifo_rd = (s->txfifo_rd + 1) % RX_CAN_FIFO_LEN;
    s->txfifo_cnt--;
    if (s->mier & MIER_TXF_EN) {
        if (!(s->mier & MIER_TXF_EMPTY) || s->txfifo_cnt == 0) {
            pulse(s, RX_CAN_IRQ_TXF);
        }
    }
}

/* send everything that is pending, in priority order */
static void try_transmit(RXCANState *s)
{
    if (!bus_active(s) || test_mode(s) == TSTM_LISTEN) {
        return;
    }
    for (;;) {
        uint64_t best_key = UINT64_MAX;
        int best = -1, j;

        for (j = 0; j < nr_normal_mb(s); j++) {
            if (mb_tx_pending(s, j)) {
                uint64_t k = tx_key(s, &s->mb[j], j);
                if (k < best_key) {
                    best_key = k;
                    best = j;
                }
            }
        }
        if (fifo_mode(s) && (s->tfcr & TFCR_TFE) && s->txfifo_cnt) {
            uint64_t k = tx_key(s, &s->txfifo[s->txfifo_rd], TX_FIFO_MB);
            if (k < best_key) {
                best = TX_FIFO_SEL;
            }
        }
        if (best < 0 || !bus_active(s)) {
            return;
        }
        if (best == TX_FIFO_SEL) {
            RXCANMailbox m = s->txfifo[s->txfifo_rd];
            stw_le_p(&m.b[14], tsr_value(s));
            if (!deliver(s, &m)) {
                goto retry;
            }
            tx_fifo_sent(s);
        } else {
            /* the frame occupies the bus: TRMACTIVE while sending */
            s->mctl[best] |= MCTL_TRMACTIVE;
            if (!deliver(s, &s->mb[best])) {
                if (s->mctl[best] & MCTL_ONESHOT) {
                    /* one-shot: no retransmission, report as aborted */
                    s->mctl[best] &= ~MCTL_TRMACTIVE;
                    s->mctl[best] |= MCTL_TRMABT;
                    continue;
                }
                goto retry;
            }
            s->mctl[best] &= ~MCTL_TRMACTIVE;
            s->mctl[best] |= MCTL_SENTDATA;
            stw_le_p(&s->mb[best].b[14], tsr_value(s));
            if (s->mier & (1u << best)) {
                pulse(s, RX_CAN_IRQ_TXM);
            }
        }
    }
    return;

retry:
    /* error frame: automatic retransmission after an error frame + IFS */
    timer_mod(&s->retry_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (128 + 31) * bit_time_ns(s));
}

/*
 * Mode handling
 */
static void enter_reset(RXCANState *s)
{
    memset(s->mctl, 0, sizeof(s->mctl));
    s->eifr = 0;
    s->recr = s->tecr = 0;
    s->err_state = ERR_ACTIVE;
    timer_del(&s->busoff_timer);
    timer_del(&s->retry_timer);
    s->ecsr &= 0x80;
    s->msmr = 0;
    s->rfcr = RFCR_RFEST;
    s->tfcr = TFCR_TFEST;
    s->rxfifo_rd = s->rxfifo_cnt = 0;
    s->txfifo_rd = s->txfifo_cnt = 0;
    s->tsr_base = 0;
    s->tsr_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    update_ers(s);
}

static void ctlr_write(RXCANState *s, uint16_t val)
{
    uint8_t old_mode = s->mode;
    bool old_sleep = s->sleep;
    uint8_t canm = (val & CTLR_CANM_MASK) >> CTLR_CANM_SHIFT;

    tsr_freeze(s);
    if (val & CTLR_TSRC) {
        s->tsr_base = 0;
        val &= ~CTLR_TSRC;
    }
    s->ctlr = val & ~CTLR_RBOC;
    if ((val & CTLR_RBOC) && s->err_state == ERR_BUSOFF) {
        /* forced return from bus off */
        err_busoff_recover(s);
    }

    if (canm == 3) {
        canm = CANM_RESET;  /* forced reset */
    }
    if (val & CTLR_SLPM) {
        if (canm != CANM_OPERATION) {
            s->sleep = true;
        } else if (!old_sleep) {
            qemu_log_mask(LOG_GUEST_ERROR, "rx-can: sleep mode requested "
                          "in operation mode\n");
        }
    } else {
        s->sleep = false;
    }
    s->mode = canm;
    if (s->mode == CANM_RESET && old_mode != CANM_RESET) {
        enter_reset(s);
    }
    if (old_mode != s->mode || old_sleep != s->sleep) {
        trace_rx_can_mode(s->mode, s->sleep);
    }
    if (on_bus(s)) {
        try_transmit(s);
    }
}

static uint16_t str_value(RXCANState *s)
{
    uint16_t v = 0;
    int j;

    for (j = 0; j < nr_normal_mb(s); j++) {
        uint8_t ctl = s->mctl[j];
        if (ctl & MCTL_RECREQ) {
            if (ctl & MCTL_NEWDATA) {
                v |= STR_NDST;
            }
            if (ctl & MCTL_MSGLOST) {
                v |= STR_NMLST;
            }
        } else {
            /* transmit mailbox (TRMABT stays set after TRMREQ = 0) */
            if (ctl & MCTL_SENTDATA) {
                v |= STR_SDST;
            }
            if (ctl & MCTL_TRMABT) {
                v |= STR_TABST;
            }
        }
    }
    if (fifo_mode(s)) {
        if (s->rxfifo_cnt) {
            v |= STR_RFST;
        }
        if (s->txfifo_cnt < RX_CAN_FIFO_LEN) {
            v |= STR_TFST;
        }
        if (s->rfcr & RFCR_RFMLF) {
            v |= STR_FMLST;
        }
    }
    if (s->eifr) {
        v |= STR_EST;
    }
    if (s->err_state == ERR_PASSIVE) {
        v |= 1u << 11;  /* EPST */
    }
    if (s->err_state == ERR_BUSOFF) {
        v |= 1u << 12;  /* BOST */
    }
    if (s->mode == CANM_RESET) {
        v |= STR_RSTST;
    }
    if (s->mode == CANM_HALT) {
        v |= STR_HLTST;
    }
    if (s->sleep) {
        v |= STR_SLPST;
    }
    return v;
}

static uint8_t rfcr_value(RXCANState *s)
{
    uint8_t v = s->rfcr & (RFCR_RFE | RFCR_RFMLF);

    v |= MIN(s->rxfifo_cnt, 4) << 1;
    if (s->rxfifo_cnt == RX_CAN_FIFO_LEN) {
        v |= RFCR_RFFST;
    }
    if (s->rxfifo_cnt >= 3) {
        v |= RFCR_RFWST;
    }
    if (s->rxfifo_cnt == 0) {
        v |= RFCR_RFEST;
    }
    return v;
}

static uint8_t tfcr_value(RXCANState *s)
{
    uint8_t v = s->tfcr & TFCR_TFE;

    v |= MIN(s->txfifo_cnt, 4) << 1;
    if (s->txfifo_cnt == RX_CAN_FIFO_LEN) {
        v |= TFCR_TFFST;
    }
    if (s->txfifo_cnt == 0) {
        v |= TFCR_TFEST;
    }
    return v;
}

static uint8_t mssr_value(RXCANState *s, bool consume)
{
    int j;

    switch (s->msmr & 3) {
    case 0:     /* receive mailbox search */
    case 2:     /* message lost search */
        for (j = 0; j < nr_normal_mb(s); j++) {
            uint8_t ctl = s->mctl[j];
            uint8_t bit = (s->msmr & 3) ? MCTL_MSGLOST : MCTL_NEWDATA;
            if ((ctl & MCTL_RECREQ) && !(ctl & MCTL_TRMREQ) && (ctl & bit)) {
                return j;
            }
        }
        break;
    case 1:     /* transmit mailbox search */
        for (j = 0; j < nr_normal_mb(s); j++) {
            uint8_t ctl = s->mctl[j];
            if ((ctl & MCTL_TRMREQ) && (ctl & MCTL_SENTDATA)) {
                return j;
            }
        }
        break;
    case 3:     /* channel search */
        if (s->cssr_work) {
            j = ctz32(s->cssr_work);
            if (consume) {
                s->cssr_work &= ~(1u << j);
            }
            return j;
        }
        break;
    }
    return 0x80;    /* SEST: no search result */
}

static void mctl_write(RXCANState *s, int j, uint8_t val)
{
    uint8_t old = s->mctl[j];
    uint8_t req = val & (MCTL_TRMREQ | MCTL_RECREQ | MCTL_ONESHOT);
    uint8_t status = 0;

    if (fifo_mode(s) && j >= TX_FIFO_MB) {
        return;
    }
    if ((val & (MCTL_TRMREQ | MCTL_RECREQ)) ==
        (MCTL_TRMREQ | MCTL_RECREQ)) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx-can: MCTL%d: TRMREQ and RECREQ "
                      "both set\n", j);
        return;
    }
    if (old & MCTL_TRMREQ) {
        /* SENTDATA / TRMABT: writing 0 clears, only together with TRMREQ=0 */
        status = old & (MCTL_SENTDATA | MCTL_TRMABT);
        if (!(val & MCTL_TRMREQ)) {
            status &= val;
            if (mb_tx_pending(s, j)) {
                /* abort a transmission that has not started */
                status |= MCTL_TRMABT;
                trace_rx_can_abort(j);
            }
        }
    } else if (old & MCTL_RECREQ) {
        /* NEWDATA / MSGLOST: writing 0 clears */
        status = old & val & (MCTL_NEWDATA | MCTL_MSGLOST);
        if (val & MCTL_TRMREQ) {
            status = 0;
        }
    }
    s->mctl[j] = req | status;
    if (mb_tx_pending(s, j)) {
        try_transmit(s);
    }
}

/*
 * Register access (byte granular)
 */
static RXCANMailbox *mb_for_access(RXCANState *s, int j)
{
    if (fifo_mode(s)) {
        if (j >= RX_FIFO_MB) {
            return &s->rxfifo[s->rxfifo_rd];
        }
        if (j >= TX_FIFO_MB) {
            return &s->txfifo[(s->txfifo_rd + s->txfifo_cnt) %
                              RX_CAN_FIFO_LEN];
        }
    }
    return &s->mb[j];
}

static uint64_t can_read(void *opaque, hwaddr addr, unsigned size)
{
    RXCANState *s = RX_CAN(opaque);

    switch (addr) {
    case A_MB ... A_MB + 0x1ff:
        if (fifo_mode(s) && addr >= A_MB + RX_FIFO_MB * 16 &&
            s->rxfifo_cnt == 0) {
            return 0;
        }
        return mb_for_access(s, addr >> 4)->b[addr & 0xf];
    case A_MKR ... A_MKR + 0x1f:
        return extract32(s->mkr[(addr - A_MKR) >> 2], (addr & 3) * 8, 8);
    case A_FIDCR0 ... A_FIDCR1 + 3:
        return extract32(s->fidcr[(addr - A_FIDCR0) >> 2], (addr & 3) * 8, 8);
    case A_MKIVLR ... A_MKIVLR + 3:
        return extract32(s->mkivlr, (addr & 3) * 8, 8);
    case A_MIER ... A_MIER + 3:
        return extract32(s->mier, (addr & 3) * 8, 8);
    case A_MCTL ... A_MCTL + 0x1f:
        return s->mctl[addr - A_MCTL];
    case A_CTLR:
    case A_CTLR + 1:
        return extract32(s->ctlr, (addr - A_CTLR) * 8, 8);
    case A_STR:
    case A_STR + 1:
        return extract32(str_value(s), (addr - A_STR) * 8, 8);
    case A_BCR ... A_BCR + 3:
        return extract32(s->bcr, (addr - A_BCR) * 8, 8);
    case A_RFCR:
        return rfcr_value(s);
    case A_RFPCR:
    case A_TFPCR:
        return 0;
    case A_TFCR:
        return tfcr_value(s);
    case A_EIER:
        return s->eier;
    case A_EIFR:
        return s->eifr;
    case A_RECR:
        return MIN(s->recr, 255);
    case A_TECR:
        return s->err_state == ERR_BUSOFF ? 0 : MIN(s->tecr, 255);
    case A_ECSR:
        return s->ecsr;
    case A_CSSR:
        return s->cssr;
    case A_MSSR:
        return mssr_value(s, true);
    case A_MSMR:
        return s->msmr;
    case A_TSR:
    case A_TSR + 1:
        return extract32(tsr_value(s), (addr - A_TSR) * 8, 8);
    case A_AFSR: {
        uint16_t sid = (s->afsr >> 2) & 0x7ff;
        uint16_t v = ((sid >> 3) << 8) | (1u << (sid & 7));
        return v & 0xff;
    }
    case A_AFSR + 1: {
        uint16_t sid = (s->afsr >> 2) & 0x7ff;
        return (sid >> 3) & 0xff;
    }
    case A_TCR:
        return s->tcr;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "rx-can: read from unknown register "
                      "0x%" HWADDR_PRIx "\n", addr);
        return 0;
    }
}

static void can_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RXCANState *s = RX_CAN(opaque);
    int sh = (addr & 3) * 8;

    switch (addr) {
    case A_MB ... A_MB + 0x1ff:
        if (fifo_mode(s) && addr >= A_MB + RX_FIFO_MB * 16) {
            break;      /* receive FIFO is read only */
        }
        mb_for_access(s, addr >> 4)->b[addr & 0xf] = val;
        break;
    case A_MKR ... A_MKR + 0x1f:
        s->mkr[(addr - A_MKR) >> 2] =
            deposit32(s->mkr[(addr - A_MKR) >> 2], sh, 8, val);
        break;
    case A_FIDCR0 ... A_FIDCR1 + 3:
        s->fidcr[(addr - A_FIDCR0) >> 2] =
            deposit32(s->fidcr[(addr - A_FIDCR0) >> 2], sh, 8, val);
        break;
    case A_MKIVLR ... A_MKIVLR + 3:
        s->mkivlr = deposit32(s->mkivlr, sh, 8, val);
        break;
    case A_MIER ... A_MIER + 3:
        s->mier = deposit32(s->mier, sh, 8, val);
        break;
    case A_MCTL ... A_MCTL + 0x1f:
        mctl_write(s, addr - A_MCTL, val);
        break;
    case A_CTLR:
        /* low byte: configuration bits, mode bits are in the high byte */
        tsr_freeze(s);
        if (val & CTLR_TSRC) {
            s->tsr_base = 0;
        }
        s->ctlr = (s->ctlr & 0xff00) | (val & 0xff & ~CTLR_TSRC);
        break;
    case A_CTLR + 1:
        ctlr_write(s, (s->ctlr & 0x00ff) | ((val & 0x3f) << 8));
        break;
    case A_STR:
    case A_STR + 1:
        break;
    case A_BCR ... A_BCR + 3:
        tsr_freeze(s);
        s->bcr = deposit32(s->bcr, (addr - A_BCR) * 8, 8, val);
        break;
    case A_RFCR:
        if (!(val & RFCR_RFE)) {
            s->rxfifo_rd = s->rxfifo_cnt = 0;
        }
        s->rfcr = (val & RFCR_RFE) | (s->rfcr & val & RFCR_RFMLF);
        break;
    case A_RFPCR:
        if (val == 0xff && s->rxfifo_cnt) {
            s->rxfifo_rd = (s->rxfifo_rd + 1) % RX_CAN_FIFO_LEN;
            s->rxfifo_cnt--;
        }
        break;
    case A_TFCR:
        if (!(val & TFCR_TFE)) {
            s->txfifo_rd = s->txfifo_cnt = 0;
        }
        s->tfcr = val & TFCR_TFE;
        try_transmit(s);
        break;
    case A_TFPCR:
        if (val == 0xff && (s->tfcr & TFCR_TFE) &&
            s->txfifo_cnt < RX_CAN_FIFO_LEN) {
            s->txfifo_cnt++;
            try_transmit(s);
        }
        break;
    case A_EIER:
        s->eier = val;
        update_ers(s);
        break;
    case A_EIFR:
        s->eifr &= val;
        update_ers(s);
        break;
    case A_RECR:
    case A_TECR:
        break;
    case A_ECSR:
        s->ecsr = (s->ecsr & val & 0x7f) | (val & 0x80);
        break;
    case A_CSSR:
        s->cssr = val;
        s->cssr_work = val;
        break;
    case A_MSSR:
        break;
    case A_MSMR:
        s->msmr = val & 3;
        break;
    case A_TSR:
    case A_TSR + 1:
        break;
    case A_AFSR:
        s->afsr = (s->afsr & 0xff00) | (val & 0xff);
        break;
    case A_AFSR + 1:
        s->afsr = (s->afsr & 0x00ff) | (val << 8);
        break;
    case A_TCR:
        s->tcr = val & 0x07;
        try_transmit(s);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "rx-can: write to unknown register "
                      "0x%" HWADDR_PRIx "\n", addr);
        break;
    }
}

/*
 * RX I/O registers have big endian byte addresses (the upper byte of CTLR
 * is at 0x640) while 16 / 32 bit accesses return the register value.  The
 * byte handlers above use little endian byte offsets inside a register, so
 * sub-width accesses are mapped onto the matching part of the register.
 */
static unsigned reg_width(hwaddr addr, hwaddr *base)
{
    hwaddr off;

    if (addr < A_MKR) {             /* mailboxes */
        off = addr & 0xf;
        *base = addr & ~0xfULL;
        if (off < 4) {
            return 4;               /* ID */
        }
        if (off < 6) {
            *base += 4;
            return 2;               /* DLC */
        }
        if (off >= 14) {
            *base += 14;
            return 2;               /* TS */
        }
        *base = addr;
        return 1;                   /* DATA */
    }
    if (addr >= A_MKR && addr < A_MCTL) {
        *base = addr & ~3ULL;
        return 4;                   /* MKR, FIDCR, MKIVLR, MIER */
    }
    if (addr >= A_BCR && addr < A_BCR + 4) {
        *base = A_BCR;
        return 4;
    }
    if (addr == A_CTLR || addr == A_CTLR + 1 || addr == A_STR ||
        addr == A_STR + 1 || addr == A_TSR || addr == A_TSR + 1 ||
        addr == A_AFSR || addr == A_AFSR + 1) {
        *base = addr & ~1ULL;
        return 2;
    }
    *base = addr;
    return 1;
}

static hwaddr le_pos(hwaddr addr, unsigned size)
{
    hwaddr base;
    unsigned w = reg_width(addr, &base);

    if (size >= w) {
        return addr;
    }
    return base + w - (addr - base) - size;
}

static uint64_t can_io_read(void *opaque, hwaddr addr, unsigned size)
{
    hwaddr a = le_pos(addr, size);
    uint64_t v = 0;
    unsigned i;

    for (i = 0; i < size; i++) {
        v |= can_read(opaque, a + i, 1) << (8 * i);
    }
    return v;
}

static void can_io_write(void *opaque, hwaddr addr, uint64_t val,
                         unsigned size)
{
    hwaddr a = le_pos(addr, size);
    unsigned i;

    for (i = 0; i < size; i++) {
        can_write(opaque, a + i, (val >> (8 * i)) & 0xff, 1);
    }
}

static const MemoryRegionOps can_ops = {
    .read = can_io_read,
    .write = can_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/*
 * CAN bus client
 */
static bool can_bus_can_receive(CanBusClientState *client)
{
    RXCANState *s = container_of(client, RXCANState, bus_client);

    return bus_active(s);
}

static ssize_t can_bus_receive(CanBusClientState *client,
                               const qemu_can_frame *frames, size_t cnt)
{
    RXCANState *s = container_of(client, RXCANState, bus_client);
    size_t i;

    if (!on_bus(s)) {
        return 0;
    }
    for (i = 0; i < cnt; i++) {
        receive_frame(s, &frames[i]);
    }
    return 1;
}

static CanBusClientInfo rx_can_bus_client_info = {
    .can_receive = can_bus_can_receive,
    .receive = can_bus_receive,
};

static void can_reset_hold(Object *obj, ResetType type)
{
    RXCANState *s = RX_CAN(obj);

    memset(s->mb, 0, sizeof(s->mb));
    memset(s->mkr, 0, sizeof(s->mkr));
    memset(s->fidcr, 0, sizeof(s->fidcr));
    s->mkivlr = 0;
    s->mier = 0;
    s->ctlr = (CANM_RESET << CTLR_CANM_SHIFT) | CTLR_SLPM;
    s->mode = CANM_RESET;
    s->sleep = true;
    s->bcr = 0;
    s->eier = 0;
    s->tcr = 0;
    s->cssr = s->cssr_work = 0;
    s->afsr = 0;
    s->ecsr = 0;
    enter_reset(s);
}

static void can_realize(DeviceState *dev, Error **errp)
{
    RXCANState *s = RX_CAN(dev);

    memory_region_init_io(&s->mmio, OBJECT(dev), &can_ops, s, "rx-can",
                          RX_CAN_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);

    if (s->canbus) {
        s->bus_client.info = &rx_can_bus_client_info;
        if (can_bus_insert_client(s->canbus, &s->bus_client) < 0) {
            error_setg(errp, "rx-can: can_bus_insert_client failed");
            return;
        }
    }
}

static void can_init(Object *obj)
{
    RXCANState *s = RX_CAN(obj);
    int i;

    for (i = 0; i < RX_CAN_NR_IRQ; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[i]);
    }
    s->pclk = qdev_init_clock_in(DEVICE(obj), "pclk", NULL, NULL, 0);
    timer_init_ns(&s->busoff_timer, QEMU_CLOCK_VIRTUAL, busoff_timer_cb, s);
    timer_init_ns(&s->retry_timer, QEMU_CLOCK_VIRTUAL, retry_timer_cb, s);
}

/*
 * Error injection through QOM properties
 */
static void prop_get_counter(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    RXCANState *s = RX_CAN(obj);
    uint32_t val = strcmp(name, "tec") ? s->recr : s->tecr;

    visit_type_uint32(v, name, &val, errp);
}

static void prop_set_counter(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    RXCANState *s = RX_CAN(obj);
    uint32_t val;

    if (!visit_type_uint32(v, name, &val, errp)) {
        return;
    }
    if (!strcmp(name, "tec")) {
        s->tecr = MIN(val, 256);
    } else {
        s->recr = MIN(val, 255);
    }
    err_update(s);
}

static void prop_set_inject(Object *obj, const char *value, Error **errp)
{
    static const struct { const char *name; uint8_t bit; } types[] = {
        { "stuff", 0x01 }, { "form", 0x02 }, { "ack", 0x04 },
        { "crc", 0x08 }, { "bit1", 0x10 }, { "bit0", 0x20 },
        { "ack-delimiter", 0x40 },
    };
    RXCANState *s = RX_CAN(obj);
    bool tx = true;
    int i;

    if (!strncmp(value, "rx-", 3)) {
        tx = false;
        value += 3;
    }
    for (i = 0; i < ARRAY_SIZE(types); i++) {
        if (!strcmp(value, types[i].name)) {
            err_bus_error(s, types[i].bit, tx);
            return;
        }
    }
    error_setg(errp, "unknown CAN error type '%s'", value);
}

static bool prop_get_ack_errors(Object *obj, Error **errp)
{
    return RX_CAN(obj)->ack_errors;
}

static void prop_set_ack_errors(Object *obj, bool value, Error **errp)
{
    RXCANState *s = RX_CAN(obj);

    s->ack_errors = value;
    if (!value) {
        try_transmit(s);
    }
}

static char *prop_get_state(Object *obj, Error **errp)
{
    static const char *const names[] = { "active", "passive", "bus-off" };
    return g_strdup(names[RX_CAN(obj)->err_state]);
}

static const VMStateDescription vmstate_rx_can_mb = {
    .name = "rx-can-mailbox",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(b, RXCANMailbox, 16),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_rx_can = {
    .name = "rx-can",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(mb, RXCANState, RX_CAN_NR_MB, 1,
                             vmstate_rx_can_mb, RXCANMailbox),
        VMSTATE_UINT32_ARRAY(mkr, RXCANState, 8),
        VMSTATE_UINT32_ARRAY(fidcr, RXCANState, 2),
        VMSTATE_UINT32(mkivlr, RXCANState),
        VMSTATE_UINT32(mier, RXCANState),
        VMSTATE_UINT8_ARRAY(mctl, RXCANState, RX_CAN_NR_MB),
        VMSTATE_UINT16(ctlr, RXCANState),
        VMSTATE_UINT32(bcr, RXCANState),
        VMSTATE_UINT8(rfcr, RXCANState),
        VMSTATE_UINT8(tfcr, RXCANState),
        VMSTATE_UINT8(eier, RXCANState),
        VMSTATE_UINT8(eifr, RXCANState),
        VMSTATE_UINT8(tcr, RXCANState),
        VMSTATE_UINT16(tecr, RXCANState),
        VMSTATE_UINT16(recr, RXCANState),
        VMSTATE_UINT8(err_state, RXCANState),
        VMSTATE_BOOL(ack_errors, RXCANState),
        VMSTATE_TIMER(busoff_timer, RXCANState),
        VMSTATE_TIMER(retry_timer, RXCANState),
        VMSTATE_UINT8(msmr, RXCANState),
        VMSTATE_BOOL(sleep, RXCANState),
        VMSTATE_UINT8(mode, RXCANState),
        VMSTATE_STRUCT_ARRAY(rxfifo, RXCANState, RX_CAN_FIFO_LEN, 1,
                             vmstate_rx_can_mb, RXCANMailbox),
        VMSTATE_UINT8(rxfifo_rd, RXCANState),
        VMSTATE_UINT8(rxfifo_cnt, RXCANState),
        VMSTATE_STRUCT_ARRAY(txfifo, RXCANState, RX_CAN_FIFO_LEN, 1,
                             vmstate_rx_can_mb, RXCANMailbox),
        VMSTATE_UINT8(txfifo_rd, RXCANState),
        VMSTATE_UINT8(txfifo_cnt, RXCANState),
        VMSTATE_INT64(tsr_base_ns, RXCANState),
        VMSTATE_UINT16(tsr_base, RXCANState),
        VMSTATE_CLOCK(pclk, RXCANState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property can_properties[] = {
    DEFINE_PROP_LINK("canbus", RXCANState, canbus, TYPE_CAN_BUS,
                     CanBusState *),
};

static void can_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Renesas RX CAN module";
    dc->realize = can_realize;
    dc->vmsd = &vmstate_rx_can;
    rc->phases.hold = can_reset_hold;
    device_class_set_props(dc, can_properties);

    object_class_property_add(klass, "tec", "uint32", prop_get_counter,
                              prop_set_counter, NULL, NULL);
    object_class_property_set_description(klass, "tec",
        "Transmit error counter (> 255: bus off)");
    object_class_property_add(klass, "rec", "uint32", prop_get_counter,
                              prop_set_counter, NULL, NULL);
    object_class_property_set_description(klass, "rec",
        "Receive error counter");
    object_class_property_add_str(klass, "inject-error", NULL,
                                  prop_set_inject);
    object_class_property_set_description(klass, "inject-error",
        "Inject a bus error: stuff, form, ack, crc, bit0, bit1, "
        "ack-delimiter (transmit side) or rx-<type> (receive side)");
    object_class_property_add_bool(klass, "ack-errors", prop_get_ack_errors,
                                   prop_set_ack_errors);
    object_class_property_set_description(klass, "ack-errors",
        "Make all transmissions fail with ACK errors");
    object_class_property_add_str(klass, "error-state", prop_get_state, NULL);
}

static const TypeInfo can_info = {
    .name = TYPE_RX_CAN,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RXCANState),
    .instance_init = can_init,
    .class_init = can_class_init,
};

static void can_register_types(void)
{
    type_register_static(&can_info);
}

type_init(can_register_types)
