/*
 * Renesas RX SCIg / SCIh / SCIi serial communication interface
 * (asynchronous mode), as found on the RX72N.
 *
 * - Bit rate derived from PCLK, SMR.CKS, BRR, SEMR.ABCS/BGDM/BRME and MDDR;
 *   transmission takes one character time on the virtual clock.
 * - RXI / TXI are edge (pulse) outputs, TEI / ERI are level outputs (the
 *   latter two are routed through the ICU group interrupts BL0 / AL0).
 * - SCIi channels (SCI7..SCI11) have 16 byte transmit / receive FIFOs that
 *   are used when FCR.FM = 1.
 * - Clock synchronous, smart card, simple I2C and simple SPI modes are not
 *   emulated: the registers are stored but the channel behaves as a UART.
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/host-utils.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/char/rx_sci.h"
#include "migration/vmstate.h"
#include "trace.h"

#define A_SMR       0x00
#define A_BRR       0x01
#define A_SCR       0x02
#define A_TDR       0x03
#define A_SSR       0x04
#define A_RDR       0x05
#define A_SCMR      0x06
#define A_SEMR      0x07
#define A_SNFR      0x08
#define A_SIMR1     0x09
#define A_SIMR2     0x0a
#define A_SIMR3     0x0b
#define A_SISR      0x0c
#define A_SPMR      0x0d
#define A_TDRHL     0x0e
#define A_RDRHL     0x10
#define A_MDDR      0x12
#define A_DCCR      0x13
#define A_FCR       0x14
#define A_FDR       0x16
#define A_LSR       0x18
#define A_CDR       0x1a
#define A_SPTR      0x1c
#define A_EXT       0x20

#define SMR_CKS     0x03
#define SMR_STOP    0x08
#define SMR_PE      0x20
#define SMR_CHR     0x40
#define SMR_CM      0x80

#define SCR_TEIE    0x04
#define SCR_RE      0x10
#define SCR_TE      0x20
#define SCR_RIE     0x40
#define SCR_TIE     0x80

#define SSR_MPBT    0x01
#define SSR_DR      0x01    /* FIFO mode */
#define SSR_MPB     0x02
#define SSR_TEND    0x04
#define SSR_PER     0x08
#define SSR_FER     0x10
#define SSR_ORER    0x20
#define SSR_RDRF    0x40
#define SSR_TDRE    0x80
#define SSR_ERR     (SSR_PER | SSR_FER | SSR_ORER)

#define SCMR_CHR1   0x10
#define SEMR_BRME   0x04
#define SEMR_ABCS   0x10
#define SEMR_BGDM   0x40

#define FCR_FM      0x0001
#define FCR_RFRST   0x0002
#define FCR_TFRST   0x0004
#define FCR_DRES    0x0008

static bool fifo_mode(RXSCIState *s)
{
    return s->has_fifo && (s->fcr & FCR_FM);
}

static unsigned ttrg(RXSCIState *s)
{
    return (s->fcr >> 4) & 0xf;
}

static unsigned rtrg(RXSCIState *s)
{
    unsigned t = (s->fcr >> 8) & 0xf;
    return t ? t : 1;
}

/* bits per character, including start / parity / stop */
static unsigned char_bits(RXSCIState *s)
{
    unsigned data;

    /* SCMR.CHR1 / SMR.CHR: 1/0 = 8 bit, 1/1 = 7 bit, 0/0 = 9 bit, 0/1 = 8 */
    if (s->scmr & SCMR_CHR1) {
        data = (s->smr & SMR_CHR) ? 7 : 8;
    } else {
        data = (s->smr & SMR_CHR) ? 8 : 9;
    }
    return 1 + data + ((s->smr & SMR_PE) ? 1 : 0) +
           ((s->smr & SMR_STOP) ? 2 : 1);
}

/* duration of one character on the line */
static int64_t char_time_ns(RXSCIState *s)
{
    uint64_t hz = 0, div;
    unsigned mul = 1;

    if (clock_has_source(s->pclk)) {
        hz = clock_get_hz(s->pclk);
    }
    if (hz == 0) {
        /* no clock information: assume 115200 bit/s */
        return muldiv64(char_bits(s), NANOSECONDS_PER_SECOND, 115200);
    }
    if (s->semr & SEMR_ABCS) {
        mul *= 2;
    }
    if (s->semr & SEMR_BGDM) {
        mul *= 2;
    }
    /* B = PCLK * mul / (32 * 4^n * (N + 1)) [* MDDR / 256] */
    div = 32ULL << (2 * (s->smr & SMR_CKS));
    div *= (uint64_t)s->brr + 1;
    if ((s->semr & SEMR_BRME) && s->mddr >= 128) {
        /* bit rate modulation: B' = B * MDDR / 256 */
        return muldiv64((uint64_t)char_bits(s) * div * 256,
                        NANOSECONDS_PER_SECOND, hz * mul * s->mddr);
    }
    return muldiv64((uint64_t)char_bits(s) * div, NANOSECONDS_PER_SECOND,
                    hz * mul);
}

static bool tx_idle(RXSCIState *s)
{
    if (fifo_mode(s)) {
        return !s->tx_busy && fifo8_is_empty(&s->tx_fifo);
    }
    return !s->tx_busy && !s->tdr_full;
}

static uint8_t ssr_value(RXSCIState *s)
{
    uint8_t v = s->ssr & (SSR_ERR | SSR_MPB | SSR_MPBT);

    if (tx_idle(s)) {
        v |= SSR_TEND;
    }
    if (fifo_mode(s)) {
        v &= ~SSR_MPBT;
        if (s->tdfe) {
            v |= SSR_TDRE;      /* TDFE */
        }
        if (s->rdf) {
            v |= SSR_RDRF;      /* RDF */
        }
        if (s->ssr & SSR_DR) {
            v |= SSR_DR;
        }
    } else {
        if (!s->tdr_full) {
            v |= SSR_TDRE;
        }
        if (!fifo8_is_empty(&s->rx_fifo)) {
            v |= SSR_RDRF;
        }
    }
    return v;
}

static void update_levels(RXSCIState *s)
{
    bool tei = (s->scr & SCR_TEIE) && (s->scr & SCR_TE) && tx_idle(s);
    bool eri = (s->scr & SCR_RIE) &&
               ((s->ssr & SSR_ERR) || (fifo_mode(s) && (s->ssr & SSR_DR)));

    qemu_set_irq(s->irq[RX_SCI_IRQ_TEI], tei);
    qemu_set_irq(s->irq[RX_SCI_IRQ_ERI], eri);
}

static void raise_txi(RXSCIState *s)
{
    if ((s->scr & SCR_TIE) && (s->scr & SCR_TE)) {
        qemu_irq_pulse(s->irq[RX_SCI_IRQ_TXI]);
    }
}

static void raise_rxi(RXSCIState *s)
{
    if ((s->scr & SCR_RIE) && (s->scr & SCR_RE)) {
        qemu_irq_pulse(s->irq[RX_SCI_IRQ_RXI]);
    }
}

/*
 * FIFO mode: RDF / TDFE are latched; they are set (and RXI / TXI requested)
 * whenever the FIFO level reaches the trigger and they are not already set,
 * including right after software clears them.
 */
static void fifo_update_flags(RXSCIState *s)
{
    if (!fifo_mode(s)) {
        return;
    }
    if (!s->rdf && fifo8_num_used(&s->rx_fifo) >= rtrg(s)) {
        s->rdf = true;
        raise_rxi(s);
    }
    if (!s->tdfe && fifo8_num_used(&s->tx_fifo) <= ttrg(s)) {
        s->tdfe = true;
        raise_txi(s);
    }
}

/* move the next character into the shift register and start sending it */
static void tx_start(RXSCIState *s)
{
    bool txi = false;

    if (s->tx_busy || !(s->scr & SCR_TE)) {
        return;
    }
    if (fifo_mode(s)) {
        if (fifo8_is_empty(&s->tx_fifo)) {
            return;
        }
        s->tsr = fifo8_pop(&s->tx_fifo);
    } else {
        if (!s->tdr_full) {
            return;
        }
        s->tsr = s->tdr;
        s->tdr_full = false;
        txi = true;     /* TDR became empty */
    }
    s->tx_busy = true;
    timer_mod(&s->tx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              char_time_ns(s));
    if (txi) {
        raise_txi(s);
    }
    fifo_update_flags(s);
    update_levels(s);
}

static void tx_done(void *opaque)
{
    RXSCIState *s = opaque;
    uint8_t ch = s->tsr;

    s->tx_busy = false;
    trace_rx_sci_tx(ch);
    /* XXX this blocks entire thread. Rewrite to use
     * qemu_chr_fe_write and background I/O callbacks */
    qemu_chr_fe_write_all(&s->chr, &ch, 1);
    tx_start(s);
    update_levels(s);
}

static void tx_write(RXSCIState *s, uint8_t val)
{
    if (fifo_mode(s)) {
        if (fifo8_is_full(&s->tx_fifo)) {
            qemu_log_mask(LOG_GUEST_ERROR, "rx-sci: transmit FIFO overflow\n");
            return;
        }
        fifo8_push(&s->tx_fifo, val);
    } else {
        if (s->tdr_full) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "rx-sci: TDR written while not empty\n");
        }
        s->tdr = val;
        s->tdr_full = true;
    }
    tx_start(s);
    update_levels(s);
}

static uint8_t rx_read(RXSCIState *s)
{
    uint8_t ch = s->rdr;

    if (!fifo8_is_empty(&s->rx_fifo)) {
        ch = fifo8_pop(&s->rx_fifo);
        s->rdr = ch;
    }
    if (fifo_mode(s) && fifo8_is_empty(&s->rx_fifo)) {
        s->ssr &= ~SSR_DR;
    }
    update_levels(s);
    qemu_chr_fe_accept_input(&s->chr);
    return ch;
}

static int sci_can_receive(void *opaque)
{
    RXSCIState *s = opaque;

    if (!(s->scr & SCR_RE)) {
        return 0;
    }
    if (fifo_mode(s)) {
        return fifo8_num_free(&s->rx_fifo);
    }
    return fifo8_is_empty(&s->rx_fifo) ? 1 : 0;
}

/* receive timeout: data below the trigger level for 1.5 characters */
static void rx_timeout(void *opaque)
{
    RXSCIState *s = opaque;

    if (fifo_mode(s) && !fifo8_is_empty(&s->rx_fifo) &&
        fifo8_num_used(&s->rx_fifo) < rtrg(s)) {
        s->ssr |= SSR_DR;
        update_levels(s);
    }
}

static void sci_receive(void *opaque, const uint8_t *buf, int size)
{
    RXSCIState *s = opaque;
    int i;

    for (i = 0; i < size; i++) {
        trace_rx_sci_rx(buf[i]);
        if (fifo8_is_full(&s->rx_fifo)) {
            s->ssr |= SSR_ORER;
            continue;
        }
        fifo8_push(&s->rx_fifo, buf[i]);
        if (fifo_mode(s)) {
            fifo_update_flags(s);
        } else {
            raise_rxi(s);
        }
    }
    if (fifo_mode(s)) {
        timer_mod(&s->rx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  char_time_ns(s) * 3 / 2);
    }
    update_levels(s);
}

static void scr_write(RXSCIState *s, uint8_t val)
{
    uint8_t old = s->scr;

    s->scr = val;
    if (!(val & SCR_TE)) {
        /* transmitter disabled: abort shifting */
        timer_del(&s->tx_timer);
        s->tx_busy = false;
    }
    /* TXI is requested when TIE (with TE) is enabled and TDR is empty */
    if ((val & SCR_TE) && (val & SCR_TIE) &&
        (!(old & SCR_TIE) || !(old & SCR_TE))) {
        if (fifo_mode(s) ? s->tdfe : !s->tdr_full) {
            raise_txi(s);
        }
    }
    if ((val & SCR_RE) && !(old & SCR_RE)) {
        qemu_chr_fe_accept_input(&s->chr);
    }
    tx_start(s);
    update_levels(s);
}

static uint16_t fdr_value(RXSCIState *s)
{
    return (fifo8_num_used(&s->tx_fifo) << 8) | fifo8_num_used(&s->rx_fifo);
}

/*
 * 16-bit registers (TDRHL, RDRHL, FCR, FDR, LSR, CDR) have big endian byte
 * addresses: e.g. TDRH (upper) at 0x0E, TDRL at 0x0F.  The handlers below
 * use little endian offsets, so swap the byte address of 8-bit accesses.
 */
static hwaddr sci_byte_addr(hwaddr addr, unsigned size)
{
    if (size == 1 && addr >= A_TDRHL && addr < A_SPTR &&
        addr != A_MDDR && addr != A_DCCR) {
        return addr ^ 1;
    }
    return addr;
}

static uint64_t sci_read(void *opaque, hwaddr addr, unsigned size)
{
    RXSCIState *s = RX_SCI(opaque);

    addr = sci_byte_addr(addr, size);

    switch (addr) {
    case A_SMR:
        return s->smr;
    case A_BRR:
        return s->brr;
    case A_SCR:
        return s->scr;
    case A_TDR:
        return s->tdr;
    case A_SSR:
        return ssr_value(s);
    case A_RDR:
        return rx_read(s);
    case A_SCMR:
        return s->scmr;
    case A_SEMR:
        return s->semr;
    case A_SNFR:
        return s->snfr;
    case A_SIMR1:
        return s->simr1;
    case A_SIMR2:
        return s->simr2;
    case A_SIMR3:
        return s->simr3;
    case A_SISR:
        return s->sisr;
    case A_SPMR:
        return s->spmr;
    case A_TDRHL:
        return size == 2 ? 0xfe00 | s->tdr : s->tdr;
    case A_TDRHL + 1:
        return 0xff;
    case A_RDRHL: {
        uint64_t v = (s->ssr & SSR_MPB) ? 0x100 : 0;
        if (fifo_mode(s)) {
            /* FRDRHL: bit 14 = DR, bit 13 = FER, bit 12 = PER */
            if (s->ssr & SSR_DR) {
                v |= 0x4000;
            }
        }
        return (size == 2 ? v : 0) | rx_read(s);
    }
    case A_RDRHL + 1:
        return 0;
    case A_MDDR:
        return s->mddr;
    case A_DCCR:
        return s->dccr;
    case A_FCR:
        return size == 2 ? s->fcr : (s->fcr & 0xff);
    case A_FCR + 1:
        return s->fcr >> 8;
    case A_FDR:
        return size == 2 ? fdr_value(s) : (fdr_value(s) & 0xff);
    case A_FDR + 1:
        return fdr_value(s) >> 8;
    case A_LSR: {
        uint16_t v = ((s->ssr & SSR_ORER) ? 1 : 0) | (s->lsr_fnum << 2) |
                     (0 << 8);
        return size == 2 ? v : (v & 0xff);
    }
    case A_LSR + 1:
        return 0;
    case A_CDR:
        return size == 2 ? s->cdr : (s->cdr & 0xff);
    case A_CDR + 1:
        return s->cdr >> 8;
    case A_SPTR:
        return s->sptr;
    default:
        if (addr >= A_EXT && addr < A_EXT + sizeof(s->ext)) {
            return s->ext[addr - A_EXT];
        }
        return 0;
    }
}

static void sci_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RXSCIState *s = RX_SCI(opaque);

    addr = sci_byte_addr(addr, size);

    switch (addr) {
    case A_SMR:
        s->smr = val;
        break;
    case A_BRR:
        s->brr = val;
        break;
    case A_SCR:
        scr_write(s, val);
        break;
    case A_TDR:
        tx_write(s, val);
        break;
    case A_SSR:
        /* error flags and DR are cleared by writing 0 */
        s->ssr &= val | ~(SSR_ERR | (fifo_mode(s) ? SSR_DR : 0));
        if (!fifo_mode(s)) {
            s->ssr = (s->ssr & ~SSR_MPBT) | (val & SSR_MPBT);
        } else {
            if (!(val & SSR_RDRF)) {
                s->rdf = false;
            }
            if (!(val & SSR_TDRE)) {
                s->tdfe = false;
            }
            fifo_update_flags(s);
        }
        update_levels(s);
        break;
    case A_RDR:
        break;
    case A_SCMR:
        s->scmr = val | 0x62;
        break;
    case A_SEMR:
        s->semr = val;
        break;
    case A_SNFR:
        s->snfr = val & 7;
        break;
    case A_SIMR1:
        s->simr1 = val;
        break;
    case A_SIMR2:
        s->simr2 = val;
        break;
    case A_SIMR3:
        s->simr3 = val;
        break;
    case A_SISR:
        break;
    case A_SPMR:
        s->spmr = val;
        break;
    case A_TDRHL:
        tx_write(s, val & 0xff);
        break;
    case A_TDRHL + 1:
        break;
    case A_RDRHL:
    case A_RDRHL + 1:
        break;
    case A_MDDR:
        s->mddr = val;
        break;
    case A_DCCR:
        s->dccr = val;
        break;
    case A_FCR:
        if (!s->has_fifo) {
            break;
        }
        if (size == 2) {
            s->fcr = val;
        } else {
            s->fcr = (s->fcr & 0xff00) | (val & 0xff);
        }
        if (s->fcr & FCR_RFRST) {
            fifo8_reset(&s->rx_fifo);
            s->rdf = false;
            s->ssr &= ~SSR_DR;
            s->fcr &= ~FCR_RFRST;
            qemu_chr_fe_accept_input(&s->chr);
        }
        if (s->fcr & FCR_TFRST) {
            fifo8_reset(&s->tx_fifo);
            s->fcr &= ~FCR_TFRST;
        }
        fifo_update_flags(s);
        update_levels(s);
        break;
    case A_FCR + 1:
        if (s->has_fifo) {
            s->fcr = (s->fcr & 0x00ff) | (val << 8);
        }
        break;
    case A_FDR:
    case A_FDR + 1:
    case A_LSR + 1:
        break;
    case A_LSR:
        if (!(val & 1)) {
            s->ssr &= ~SSR_ORER;
            update_levels(s);
        }
        break;
    case A_CDR:
        s->cdr = size == 2 ? val : ((s->cdr & 0xff00) | (val & 0xff));
        break;
    case A_CDR + 1:
        s->cdr = (s->cdr & 0x00ff) | (val << 8);
        break;
    case A_SPTR:
        s->sptr = val;
        break;
    default:
        if (addr >= A_EXT && addr < A_EXT + sizeof(s->ext)) {
            s->ext[addr - A_EXT] = val;
            break;
        }
        qemu_log_mask(LOG_GUEST_ERROR, "rx-sci: write to unknown register "
                      "0x%" HWADDR_PRIx "\n", addr);
        break;
    }
}

static const MemoryRegionOps sci_ops = {
    .read = sci_read,
    .write = sci_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 1,
        .max_access_size = 2,
    },
    .valid = {
        .min_access_size = 1,
        .max_access_size = 2,
    },
};

static void sci_reset_hold(Object *obj, ResetType type)
{
    RXSCIState *s = RX_SCI(obj);

    s->smr = 0;
    s->brr = 0xff;
    s->scr = 0;
    s->tdr = 0xff;
    s->ssr = 0;
    s->rdr = 0;
    s->scmr = 0xf2;
    s->semr = 0;
    s->snfr = 0;
    s->simr1 = s->simr2 = s->simr3 = s->sisr = 0;
    s->spmr = 0;
    s->mddr = 0xff;
    s->dccr = 0;
    s->sptr = 0x03;
    s->cdr = 0;
    s->fcr = 0xf800;
    memset(s->ext, 0, sizeof(s->ext));
    s->tdr_full = false;
    s->tx_busy = false;
    s->lsr_fnum = 0;
    s->rdf = false;
    s->tdfe = true;
    fifo8_reset(&s->tx_fifo);
    fifo8_reset(&s->rx_fifo);
    timer_del(&s->tx_timer);
    timer_del(&s->rx_timer);
}

static void sci_reset_exit(Object *obj, ResetType type)
{
    update_levels(RX_SCI(obj));
}

static void sci_realize(DeviceState *dev, Error **errp)
{
    RXSCIState *s = RX_SCI(dev);

    memory_region_init_io(&s->mmio, OBJECT(dev), &sci_ops, s, "rx-sci",
                          s->regsize);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);
    qemu_chr_fe_set_handlers(&s->chr, sci_can_receive, sci_receive, NULL,
                             NULL, s, NULL, true);
}

static void sci_init(Object *obj)
{
    RXSCIState *s = RX_SCI(obj);
    int i;

    for (i = 0; i < RX_SCI_NR_IRQ; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[i]);
    }
    timer_init_ns(&s->tx_timer, QEMU_CLOCK_VIRTUAL, tx_done, s);
    timer_init_ns(&s->rx_timer, QEMU_CLOCK_VIRTUAL, rx_timeout, s);
    fifo8_create(&s->tx_fifo, RX_SCI_FIFO_SIZE);
    fifo8_create(&s->rx_fifo, RX_SCI_FIFO_SIZE);
    s->pclk = qdev_init_clock_in(DEVICE(obj), "pclk", NULL, NULL, 0);
}

static void sci_finalize(Object *obj)
{
    RXSCIState *s = RX_SCI(obj);

    fifo8_destroy(&s->tx_fifo);
    fifo8_destroy(&s->rx_fifo);
}

static const VMStateDescription vmstate_rx_sci = {
    .name = "rx-sci",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(smr, RXSCIState),
        VMSTATE_UINT8(brr, RXSCIState),
        VMSTATE_UINT8(scr, RXSCIState),
        VMSTATE_UINT8(tdr, RXSCIState),
        VMSTATE_UINT8(ssr, RXSCIState),
        VMSTATE_UINT8(rdr, RXSCIState),
        VMSTATE_UINT8(scmr, RXSCIState),
        VMSTATE_UINT8(semr, RXSCIState),
        VMSTATE_UINT8(mddr, RXSCIState),
        VMSTATE_UINT16(fcr, RXSCIState),
        VMSTATE_BOOL(tdr_full, RXSCIState),
        VMSTATE_BOOL(tx_busy, RXSCIState),
        VMSTATE_BOOL(rdf, RXSCIState),
        VMSTATE_BOOL(tdfe, RXSCIState),
        VMSTATE_UINT16(tsr, RXSCIState),
        VMSTATE_FIFO8(tx_fifo, RXSCIState),
        VMSTATE_FIFO8(rx_fifo, RXSCIState),
        VMSTATE_TIMER(tx_timer, RXSCIState),
        VMSTATE_TIMER(rx_timer, RXSCIState),
        VMSTATE_CLOCK(pclk, RXSCIState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sci_properties[] = {
    DEFINE_PROP_CHR("chardev", RXSCIState, chr),
    DEFINE_PROP_BOOL("fifo", RXSCIState, has_fifo, false),
    DEFINE_PROP_UINT32("regsize", RXSCIState, regsize, 0x20),
};

static void sci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Renesas RX serial communication interface";
    dc->realize = sci_realize;
    dc->vmsd = &vmstate_rx_sci;
    rc->phases.hold = sci_reset_hold;
    rc->phases.exit = sci_reset_exit;
    device_class_set_props(dc, sci_properties);
}

static const TypeInfo sci_info = {
    .name = TYPE_RX_SCI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RXSCIState),
    .instance_init = sci_init,
    .instance_finalize = sci_finalize,
    .class_init = sci_class_init,
};

static void sci_register_types(void)
{
    type_register_static(&sci_info);
}

type_init(sci_register_types)
