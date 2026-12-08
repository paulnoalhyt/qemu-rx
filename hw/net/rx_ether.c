/*
 * Renesas RX Ethernet controller (ETHERC) + Ethernet DMA controller (EDMAC)
 * with an attached PHY, as found on the RX72N (two channels).
 *
 * Modelled from the RX72N hardware manual and checked against the Renesas
 * FIT driver r_ether_rx (used by the NetX Duo driver nx_driver_rx_fit):
 *
 * - EDMAC: transmit / receive descriptor rings (16, 32 or 64 byte
 *   descriptors, EDMR.DL), descriptor words in little endian (EDMR.DE = 1)
 *   or big endian (EDMR.DE = 0), frames split over several descriptors,
 *   EESR status / EESIPR interrupt enables, EINTn output. Receive keeps
 *   frames queued in QEMU while no descriptor is free (EESR.RDE and
 *   EDRRR.RR cleared, as the hardware does), they are delivered once the
 *   driver sets EDRRR.RR again.
 * - ETHERC: ECMR (RE / TE / PRM), MAC address filter (MAHR / MALR,
 *   broadcast, multicast), ECSR / ECSIPR (LCHNG) folded into EESR.ECI,
 *   PSR.LMON (ETn_LINKSTA), PIR (MII management, bit-banged).
 * - PHY: an IEEE 802.3 clause 22 PHY with the identifiers of the Micrel
 *   KSZ8041NL (the PHY of the RX72N Envision Kit). A reset or an
 *   auto-negotiation restart takes the link down; auto-negotiation then
 *   completes after "an-delay-ms" of virtual time, with a 100 Mbit/s full
 *   duplex link partner, if the network backend link is up.
 *
 * Frames are exchanged without the FCS. Received frames shorter than the
 * Ethernet minimum are padded to 60 bytes (as the network would).
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/net/rx_ether.h"
#include "net/eth.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/address-spaces.h"
#include "trace.h"

/* EDMAC registers */
#define A_EDMR      0x00
#define A_EDTRR     0x08
#define A_EDRRR     0x10
#define A_TDLAR     0x18
#define A_RDLAR     0x20
#define A_EESR      0x28
#define A_EESIPR    0x30
#define A_TRSCER    0x38
#define A_RMFCR     0x40
#define A_TFTR      0x48
#define A_FDR       0x50
#define A_RMCR      0x58
#define A_TFUCR     0x64
#define A_RFOCR     0x68
#define A_IOSR      0x6c
#define A_FCFTR     0x70
#define A_RPADIR    0x78
#define A_TRIMD     0x7c
#define A_RBWAR     0xc8
#define A_RDFAR     0xcc
#define A_TBRAR     0xd4
#define A_TDFAR     0xd8

#define EDMR_SWR    (1u << 0)
#define EDMR_DL     (3u << 4)
#define EDMR_DE     (1u << 6)

#define EESR_PRE    (1u << 1)
#define EESR_RMAF   (1u << 7)
#define EESR_RFOF   (1u << 16)
#define EESR_RDE    (1u << 17)
#define EESR_FR     (1u << 18)
#define EESR_TDE    (1u << 20)
#define EESR_TC     (1u << 21)
#define EESR_ECI    (1u << 22)
#define EESR_TWB    (1u << 30)
#define EESR_MASK   0x47ff0f9fu         /* implemented status bits */

#define RMCR_RNC    (1u << 0)

/* descriptor word 0 */
#define DESC_ACT    (1u << 31)          /* TACT / RACT */
#define DESC_DLE    (1u << 30)          /* TDLE / RDLE */
#define DESC_FP1    (1u << 29)          /* frame start */
#define DESC_FP0    (1u << 28)          /* frame end */
#define DESC_FE     (1u << 27)          /* TFE / RFE */
#define TD_TWBI     (1u << 26)
#define RD_RFS_MASK 0x07ffffffu
#define RD_RFS7     (1u << 7)           /* multicast address frame */

/* ETHERC registers */
#define A_ECMR      0x00
#define A_RFLR      0x08
#define A_ECSR      0x10
#define A_ECSIPR    0x18
#define A_PIR       0x20
#define A_PSR       0x28
#define A_RDMLR     0x40
#define A_IPGR      0x50
#define A_APR       0x54
#define A_MPR       0x58
#define A_RFCF      0x60
#define A_TPAUSER   0x64
#define A_TPAUSECR  0x68
#define A_BCFRR     0x6c
#define A_MAHR      0xc0
#define A_MALR      0xc8
#define A_TROCR     0xd0
#define A_CDCR      0xd4
#define A_LCCR      0xd8
#define A_CNDCR     0xdc
#define A_CEFCR     0xe4
#define A_FRECR     0xe8
#define A_TSFRCR    0xec
#define A_TLFRCR    0xf0
#define A_RFCR      0xf4
#define A_MAFCR     0xf8

#define ECMR_PRM    (1u << 0)
#define ECMR_TE     (1u << 5)
#define ECMR_RE     (1u << 6)
#define ECMR_MASK   0x001f16efu

#define ECSR_LCHNG  (1u << 2)
#define ECSR_MASK   0x00000037u

#define PIR_MDC     (1u << 0)
#define PIR_MMD     (1u << 1)
#define PIR_MDO     (1u << 2)
#define PIR_MDI     (1u << 3)

#define PSR_LMON    (1u << 0)

/* PHY registers */
#define MII_BMCR_RESET      (1u << 15)
#define MII_BMCR_ANRESTART  (1u << 9)
#define PHY_BMCR_DEFAULT    0x3100      /* 100 Mbit/s, AN enable, FD */
#define PHY_BMSR_BASE       0x7809      /* 100/10 FD/HD, extended regs */
#define PHY_BMSR_ANEGABLE   0x0008
#define PHY_BMSR_LINK       0x0004
#define PHY_BMSR_ANDONE     0x0020
#define PHY_ID1             0x0022      /* Micrel KSZ8041NL */
#define PHY_ID2             0x1513
#define PHY_ANAR_DEFAULT    0x01e1
#define PHY_ANLPAR          0x45e1      /* ACK, pause, 100/10 FD/HD */

enum {
    MDIO_IDLE,
    MDIO_HEADER,
    MDIO_READ,
    MDIO_WRITE,
};

static bool backend_link_up(RXEtherState *s)
{
    NetClientState *nc = qemu_get_queue(s->nic);

    return nc->peer && !nc->link_down;
}

static uint32_t eesr_value(RXEtherState *s)
{
    uint32_t v = s->eesr;

    if (s->ecsr & s->ecsipr) {
        v |= EESR_ECI;
    }
    return v;
}

static void update_irq(RXEtherState *s)
{
    qemu_set_irq(s->irq, (eesr_value(s) & s->eesipr) != 0);
}

/*
 * Link signal (ETn_LINKSTA from the PHY): a change sets ECSR.LCHNG.
 */
static void update_link(RXEtherState *s)
{
    bool up = s->phy_an_done && backend_link_up(s);

    if (up != s->linksta) {
        s->linksta = up;
        s->ecsr |= ECSR_LCHNG;
        trace_rx_ether_link(s->channel, up);
        update_irq(s);
    }
}

/* PHY */

static void phy_start_an(RXEtherState *s)
{
    s->phy_an_done = false;
    update_link(s);
    timer_mod(s->an_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
              s->an_delay_ms);
}

static void phy_an_timer(void *opaque)
{
    RXEtherState *s = opaque;

    s->phy_an_done = true;
    update_link(s);
}

static void phy_reset(RXEtherState *s)
{
    s->phy_bmcr = PHY_BMCR_DEFAULT;
    s->phy_anar = PHY_ANAR_DEFAULT;
    s->phy_ctrl1 = 0;
    s->phy_ctrl2 = 0;
}

static uint16_t phy_read(RXEtherState *s, unsigned reg)
{
    bool link = s->phy_an_done && backend_link_up(s);

    switch (reg) {
    case 0:
        return s->phy_bmcr;
    case 1:
        return PHY_BMSR_BASE | PHY_BMSR_ANEGABLE |
               (s->phy_an_done ? PHY_BMSR_ANDONE : 0) |
               (link ? PHY_BMSR_LINK : 0);
    case 2:
        return PHY_ID1;
    case 3:
        return PHY_ID2;
    case 4:
        return s->phy_anar;
    case 5:
        return s->phy_an_done ? PHY_ANLPAR : 0;
    case 6:
        return s->phy_an_done ? 0x0001 : 0;
    case 0x1e:
        /* KSZ8041 PHY control 1: link status in bit 8 */
        return s->phy_ctrl1 | (link ? 0x0100 : 0);
    case 0x1f:
        /* KSZ8041 PHY control 2: operation mode 100BASE-TX FD */
        return (s->phy_ctrl2 & ~0x001c) | (link ? 0x0018 : 0);
    default:
        return 0;
    }
}

static void phy_write(RXEtherState *s, unsigned reg, uint16_t val)
{
    switch (reg) {
    case 0:
        if (val & MII_BMCR_RESET) {
            phy_reset(s);
            phy_start_an(s);
            return;
        }
        s->phy_bmcr = val & ~MII_BMCR_ANRESTART;
        if (val & MII_BMCR_ANRESTART) {
            phy_start_an(s);
        }
        break;
    case 4:
        s->phy_anar = val;
        break;
    case 0x1e:
        s->phy_ctrl1 = val & ~0x0100;
        break;
    case 0x1f:
        s->phy_ctrl2 = val;
        break;
    default:
        break;
    }
}

static RXEtherState *mdio_find_phy(RXEtherState *s, unsigned addr)
{
    if (s->phy_addr == addr) {
        return s;
    }
    if (s->mdio_peer && s->mdio_peer->phy_addr == addr) {
        return s->mdio_peer;
    }
    return NULL;
}

/*
 * MII management frame: preamble (32 x 1), ST (01), OP (10 read, 01
 * write), PHYAD, REGAD, TA, 16 data bits, all sampled on rising MDC.
 * r_ether_rx reads MDI right after it raises MDC, so after each rising
 * edge the PHY drives the bit of the next clock period (output delay).
 */
static void mdio_clock(RXEtherState *s, bool mmd, bool mdo)
{
    RXEtherState *phy;
    unsigned op, pa, ra, n;

    switch (s->mdio_state) {
    case MDIO_IDLE:
        s->mdio_out = 1;
        if (mmd && mdo) {
            if (s->mdio_ones < 32) {
                s->mdio_ones++;
            }
        } else if (mmd && s->mdio_ones >= 32) {
            /* first ST bit (0) */
            s->mdio_state = MDIO_HEADER;
            s->mdio_frame = 0;
            s->mdio_bit = 1;
        } else {
            s->mdio_ones = 0;
        }
        break;
    case MDIO_HEADER:
        s->mdio_frame = (s->mdio_frame << 1) | mdo;
        if (++s->mdio_bit < 14) {
            break;
        }
        /* 14 bits: ST(2) OP(2) PHYAD(5) REGAD(5) */
        op = (s->mdio_frame >> 10) & 3;
        pa = (s->mdio_frame >> 5) & 0x1f;
        ra = s->mdio_frame & 0x1f;
        if ((s->mdio_frame >> 12) != 1 || (op != 1 && op != 2)) {
            qemu_log_mask(LOG_GUEST_ERROR, "rx-ether%u: bad MII management "
                          "frame header 0x%04x\n", s->channel,
                          s->mdio_frame);
            s->mdio_state = MDIO_IDLE;
            s->mdio_ones = 0;
            break;
        }
        s->mdio_frame = (pa << 5) | ra;
        if (op == 2) {
            phy = mdio_find_phy(s, pa);
            s->mdio_rdata = phy ? phy_read(phy, ra) : 0xffff;
            trace_rx_ether_mdio(s->channel, "read", pa, ra, s->mdio_rdata);
            s->mdio_state = MDIO_READ;
        } else {
            s->mdio_rdata = 0;
            s->mdio_state = MDIO_WRITE;
        }
        s->mdio_out = 1;        /* TA, first bit: Z */
        break;
    case MDIO_READ:
        /* edge of bit n (TA at 14..15, data at 16..31) */
        n = s->mdio_bit++;
        if (n + 1 >= 16 && n + 1 < 32) {
            s->mdio_out = (s->mdio_rdata >> (31 - (n + 1))) & 1;
        } else {
            s->mdio_out = n + 1 == 15 ? 0 : 1;
        }
        if (s->mdio_bit >= 32) {
            s->mdio_state = MDIO_IDLE;
            s->mdio_ones = 0;
            s->mdio_out = 1;
        }
        break;
    case MDIO_WRITE:
        n = s->mdio_bit++;
        if (n >= 16) {
            s->mdio_rdata = (s->mdio_rdata << 1) | mdo;
        }
        if (s->mdio_bit >= 32) {
            pa = s->mdio_frame >> 5;
            ra = s->mdio_frame & 0x1f;
            trace_rx_ether_mdio(s->channel, "write", pa, ra, s->mdio_rdata);
            phy = mdio_find_phy(s, pa);
            if (phy) {
                phy_write(phy, ra, s->mdio_rdata);
            }
            s->mdio_state = MDIO_IDLE;
            s->mdio_ones = 0;
        }
        break;
    }
}

/* descriptors */

static unsigned desc_len(RXEtherState *s)
{
    return 16u << ((s->edmr & EDMR_DL) >> 4);
}

static uint32_t desc_ld(RXEtherState *s, uint32_t addr)
{
    if (s->edmr & EDMR_DE) {
        return address_space_ldl_le(&s->dma_as, addr,
                                    MEMTXATTRS_UNSPECIFIED, NULL);
    }
    return address_space_ldl_be(&s->dma_as, addr, MEMTXATTRS_UNSPECIFIED,
                                NULL);
}

static void desc_st(RXEtherState *s, uint32_t addr, uint32_t val)
{
    if (s->edmr & EDMR_DE) {
        address_space_stl_le(&s->dma_as, addr, val, MEMTXATTRS_UNSPECIFIED,
                             NULL);
    } else {
        address_space_stl_be(&s->dma_as, addr, val, MEMTXATTRS_UNSPECIFIED,
                             NULL);
    }
}

/* transmit everything the driver has handed over (TACT descriptors) */
static void do_tx(RXEtherState *s)
{
    unsigned len = 0, i;

    if (!(s->edtrr & 1) || !(s->ecmr & ECMR_TE)) {
        return;
    }
    for (i = 0; i < 4096; i++) {
        uint32_t d = s->tx_cur;
        uint32_t td0 = desc_ld(s, d);
        uint32_t tbl, tba, n;

        s->tdfar = d;
        if (!(td0 & DESC_ACT)) {
            s->eesr |= EESR_TDE;
            break;
        }
        tbl = desc_ld(s, d + 4) >> 16;
        tba = desc_ld(s, d + 8);
        if (td0 & DESC_FP1) {
            len = 0;
        }
        n = MIN(tbl, RX_ETHER_MAX_FRAME - len);
        address_space_read(&s->dma_as, tba, MEMTXATTRS_UNSPECIFIED,
                           s->frame + len, n);
        len += n;
        s->tbrar = tba + n;
        if (td0 & DESC_FP0) {
            trace_rx_ether_tx(s->channel, len, s->linksta);
            if (s->linksta) {
                qemu_send_packet(qemu_get_queue(s->nic), s->frame, len);
            } else {
                s->cndcr++;     /* no carrier */
            }
            s->eesr |= EESR_TC;
            len = 0;
        }
        td0 &= ~(DESC_ACT | DESC_FE);
        desc_st(s, d, td0);
        if (td0 & TD_TWBI) {
            s->eesr |= EESR_TWB;
        }
        s->tx_cur = (td0 & DESC_DLE) ? s->tdlar : d + desc_len(s);
    }
    s->edtrr = 0;
    update_irq(s);
}

static bool rx_ether_can_receive(NetClientState *nc)
{
    RXEtherState *s = qemu_get_nic_opaque(nc);

    return (s->ecmr & ECMR_RE) && (s->edrrr & 1) && s->linksta;
}

static bool rx_filter(RXEtherState *s, const uint8_t *buf)
{
    static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
    uint8_t mac[6] = {
        s->mahr >> 24, s->mahr >> 16, s->mahr >> 8, s->mahr,
        s->malr >> 8, s->malr,
    };

    if (s->ecmr & ECMR_PRM) {
        return true;
    }
    if (!memcmp(buf, mac, 6) || !memcmp(buf, bcast, 6)) {
        return true;
    }
    return buf[0] & 1;          /* multicast */
}

static ssize_t rx_ether_receive(NetClientState *nc, const uint8_t *buf,
                                size_t size)
{
    RXEtherState *s = qemu_get_nic_opaque(nc);
    uint8_t padded[ETH_ZLEN];
    size_t done = 0;
    bool mcast;
    unsigned i;

    if (!rx_ether_can_receive(nc)) {
        return 0;               /* keep it queued */
    }
    if (size < ETH_HLEN || !rx_filter(s, buf)) {
        return size;
    }
    if (size < ETH_ZLEN) {
        memcpy(padded, buf, size);
        memset(padded + size, 0, ETH_ZLEN - size);
        buf = padded;
        size = ETH_ZLEN;
    }
    if (size > RX_ETHER_MAX_FRAME) {
        s->tlfrcr++;
        return size;
    }
    if (!(desc_ld(s, s->rx_cur) & DESC_ACT)) {
        /* no free descriptor: stop and retry when RR is set again */
        s->rdfar = s->rx_cur;
        s->eesr |= EESR_RDE;
        s->edrrr = 0;
        update_irq(s);
        return 0;
    }
    mcast = (buf[0] & 1) && !is_broadcast_ether_addr(buf);
    trace_rx_ether_rx(s->channel, size);

    for (i = 0; i < 4096 && done < size; i++) {
        uint32_t d = s->rx_cur;
        uint32_t rd0 = desc_ld(s, d);
        uint32_t rd1, rbl, rba, n;

        s->rdfar = d;
        if (!(rd0 & DESC_ACT)) {
            /* frame does not fit in the free descriptors: drop the rest */
            s->eesr |= EESR_RFOF | EESR_RDE;
            s->rfocr++;
            s->edrrr = 0;
            break;
        }
        rd1 = desc_ld(s, d + 4);
        rba = desc_ld(s, d + 8);
        rbl = rd1 >> 16;
        if (!rbl) {
            qemu_log_mask(LOG_GUEST_ERROR, "rx-ether%u: receive descriptor "
                          "0x%08x with a zero buffer length\n", s->channel,
                          d);
            s->edrrr = 0;
            break;
        }
        n = MIN(rbl, size - done);
        address_space_write(&s->dma_as, rba, MEMTXATTRS_UNSPECIFIED,
                            buf + done, n);
        s->rbwar = rba + n - 1;
        rd0 &= ~(DESC_ACT | DESC_FP1 | DESC_FP0 | DESC_FE | RD_RFS_MASK);
        if (done == 0) {
            rd0 |= DESC_FP1;
        }
        done += n;
        if (done == size) {
            rd0 |= DESC_FP0;
        }
        if (mcast) {
            rd0 |= RD_RFS7;
        }
        desc_st(s, d + 4, (rd1 & 0xffff0000u) | n);
        desc_st(s, d, rd0);
        s->rx_cur = (rd0 & DESC_DLE) ? s->rdlar : d + desc_len(s);
    }
    if (done == size) {
        s->eesr |= EESR_FR;
        if (mcast) {
            s->eesr |= EESR_RMAF;
            s->mafcr++;
        }
        if (!(s->rmcr & RMCR_RNC)) {
            s->edrrr = 0;
        }
    }
    update_irq(s);
    return size;
}

static void rx_ether_set_link(NetClientState *nc)
{
    RXEtherState *s = qemu_get_nic_opaque(nc);

    update_link(s);
    if (s->linksta) {
        qemu_flush_queued_packets(nc);
    }
}

static void rx_ether_kick_rx(RXEtherState *s)
{
    if (rx_ether_can_receive(qemu_get_queue(s->nic))) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

/* software reset (EDMR.SWR): EDMAC and ETHERC registers */
static void soft_reset(RXEtherState *s)
{
    s->edmr = 0;
    s->edtrr = 0;
    s->edrrr = 0;
    s->eesr = 0;
    s->eesipr = 0;
    s->trscer = 0;
    s->tftr = 0;
    s->fdr = 0;
    s->rmcr = 0;
    s->iosr = 0;
    s->fcftr = 0x00070007;
    s->rpadir = 0;
    s->trimd = 0;
    s->rbwar = s->rdfar = s->tbrar = s->tdfar = 0;
    s->tx_cur = s->tdlar;
    s->rx_cur = s->rdlar;

    s->ecmr = 0;
    s->rflr = 0;
    s->ecsr = 0;
    s->ecsipr = 0;
    s->pir = 0;
    s->rdmlr = 0;
    s->ipgr = 0x14;
    s->apr = 0;
    s->mpr = 0;
    s->rfcf = 0;
    s->tpauser = 0;
    s->tpausecr = 0;
    s->bcfrr = 0;
    s->mdio_state = MDIO_IDLE;
    s->mdio_ones = 0;
    s->mdio_out = 1;
    update_irq(s);
}

/*
 * Register access. All registers are 32 bits wide; narrower accesses use
 * big endian byte addresses within the register, as the other RX72N
 * peripheral models do.
 */
static uint32_t *edmac_reg(RXEtherState *s, hwaddr a)
{
    switch (a) {
    case A_EDMR: return &s->edmr;
    case A_EDTRR: return &s->edtrr;
    case A_EDRRR: return &s->edrrr;
    case A_TDLAR: return &s->tdlar;
    case A_RDLAR: return &s->rdlar;
    case A_EESR: return &s->eesr;
    case A_EESIPR: return &s->eesipr;
    case A_TRSCER: return &s->trscer;
    case A_RMFCR: return &s->rmfcr;
    case A_TFTR: return &s->tftr;
    case A_FDR: return &s->fdr;
    case A_RMCR: return &s->rmcr;
    case A_TFUCR: return &s->tfucr;
    case A_RFOCR: return &s->rfocr;
    case A_IOSR: return &s->iosr;
    case A_FCFTR: return &s->fcftr;
    case A_RPADIR: return &s->rpadir;
    case A_TRIMD: return &s->trimd;
    case A_RBWAR: return &s->rbwar;
    case A_RDFAR: return &s->rdfar;
    case A_TBRAR: return &s->tbrar;
    case A_TDFAR: return &s->tdfar;
    default: return NULL;
    }
}

static uint32_t *etherc_reg(RXEtherState *s, hwaddr a)
{
    switch (a) {
    case A_ECMR: return &s->ecmr;
    case A_RFLR: return &s->rflr;
    case A_ECSR: return &s->ecsr;
    case A_ECSIPR: return &s->ecsipr;
    case A_PIR: return &s->pir;
    case A_RDMLR: return &s->rdmlr;
    case A_IPGR: return &s->ipgr;
    case A_APR: return &s->apr;
    case A_MPR: return &s->mpr;
    case A_RFCF: return &s->rfcf;
    case A_TPAUSER: return &s->tpauser;
    case A_TPAUSECR: return &s->tpausecr;
    case A_BCFRR: return &s->bcfrr;
    case A_MAHR: return &s->mahr;
    case A_MALR: return &s->malr;
    case A_TROCR: return &s->trocr;
    case A_CDCR: return &s->cdcr;
    case A_LCCR: return &s->lccr;
    case A_CNDCR: return &s->cndcr;
    case A_CEFCR: return &s->cefcr;
    case A_FRECR: return &s->frecr;
    case A_TSFRCR: return &s->tsfrcr;
    case A_TLFRCR: return &s->tlfrcr;
    case A_RFCR: return &s->rfcr;
    case A_MAFCR: return &s->mafcr;
    default: return NULL;
    }
}

static uint32_t edmac_read32(RXEtherState *s, hwaddr a)
{
    uint32_t *r;

    switch (a) {
    case A_EESR:
        return eesr_value(s);
    case A_TDFAR:
        return s->tx_cur;
    case A_RDFAR:
        return s->rx_cur;
    }
    r = edmac_reg(s, a);
    if (!r) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx-ether%u: read of unknown EDMAC "
                      "register 0x%02" HWADDR_PRIx "\n", s->channel, a);
        return 0;
    }
    return *r;
}

static void edmac_write32(RXEtherState *s, hwaddr a, uint32_t val,
                          uint32_t mask)
{
    uint32_t *r;

    switch (a) {
    case A_EDMR:
        s->edmr = (s->edmr & ~mask) | (val & mask & (EDMR_DL | EDMR_DE));
        if (val & mask & EDMR_SWR) {
            soft_reset(s);
        }
        return;
    case A_EDTRR:
        if (val & mask & 1) {
            s->edtrr = 1;
            do_tx(s);
        }
        return;
    case A_EDRRR:
        s->edrrr = (s->edrrr & ~mask) | (val & mask & 1);
        rx_ether_kick_rx(s);
        return;
    case A_TDLAR:
        s->tdlar = (s->tdlar & ~mask) | (val & mask);
        s->tx_cur = s->tdlar;
        return;
    case A_RDLAR:
        s->rdlar = (s->rdlar & ~mask) | (val & mask);
        s->rx_cur = s->rdlar;
        return;
    case A_EESR:
        s->eesr &= ~(val & mask & EESR_MASK & ~EESR_ECI);
        update_irq(s);
        return;
    case A_EESIPR:
        s->eesipr = (s->eesipr & ~mask) | (val & mask & EESR_MASK);
        update_irq(s);
        return;
    case A_RMFCR:
    case A_TFUCR:
    case A_RFOCR:
        /* counters: cleared by any write */
        *edmac_reg(s, a) = 0;
        return;
    case A_RBWAR:
    case A_RDFAR:
    case A_TBRAR:
    case A_TDFAR:
        return;                 /* read only */
    }
    r = edmac_reg(s, a);
    if (!r) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx-ether%u: write of unknown EDMAC "
                      "register 0x%02" HWADDR_PRIx "\n", s->channel, a);
        return;
    }
    *r = (*r & ~mask) | (val & mask);
}

static uint32_t etherc_read32(RXEtherState *s, hwaddr a)
{
    uint32_t *r;

    switch (a) {
    case A_PIR:
        return (s->pir & (PIR_MDC | PIR_MMD | PIR_MDO)) |
               (((s->pir & PIR_MMD) ? (s->pir & PIR_MDO) != 0 :
                 s->mdio_out) ? PIR_MDI : 0);
    case A_PSR:
        return s->linksta != s->linksta_active_low ? PSR_LMON : 0;
    }
    r = etherc_reg(s, a);
    if (!r) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx-ether%u: read of unknown ETHERC "
                      "register 0x%02" HWADDR_PRIx "\n", s->channel, a);
        return 0;
    }
    return *r;
}

static void etherc_write32(RXEtherState *s, hwaddr a, uint32_t val,
                           uint32_t mask)
{
    uint32_t *r, old;

    switch (a) {
    case A_ECMR:
        old = s->ecmr;
        s->ecmr = (s->ecmr & ~mask) | (val & mask & ECMR_MASK);
        if ((s->ecmr & ~old) & ECMR_TE) {
            do_tx(s);
        }
        if ((s->ecmr & ~old) & ECMR_RE) {
            rx_ether_kick_rx(s);
        }
        return;
    case A_ECSR:
        s->ecsr &= ~(val & mask & ECSR_MASK);
        update_irq(s);
        return;
    case A_ECSIPR:
        s->ecsipr = (s->ecsipr & ~mask) | (val & mask & ECSR_MASK);
        update_irq(s);
        return;
    case A_PIR:
        old = s->pir;
        s->pir = ((s->pir & ~mask) | (val & mask)) &
                 (PIR_MDC | PIR_MMD | PIR_MDO);
        if (!(old & PIR_MDC) && (s->pir & PIR_MDC)) {
            mdio_clock(s, s->pir & PIR_MMD, (s->pir & PIR_MDO) != 0);
        }
        return;
    case A_PSR:
        return;                 /* read only */
    case A_TROCR:
    case A_CDCR:
    case A_LCCR:
    case A_CNDCR:
    case A_CEFCR:
    case A_FRECR:
    case A_TSFRCR:
    case A_TLFRCR:
    case A_RFCR:
    case A_MAFCR:
        *etherc_reg(s, a) = 0;  /* counters: cleared by any write */
        return;
    }
    r = etherc_reg(s, a);
    if (!r) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx-ether%u: write of unknown ETHERC "
                      "register 0x%02" HWADDR_PRIx "\n", s->channel, a);
        return;
    }
    *r = (*r & ~mask) | (val & mask);
}

static unsigned sub_shift(hwaddr addr, unsigned size)
{
    return (4 - (addr & 3) - size) * 8;
}

static uint64_t edmac_read(void *opaque, hwaddr addr, unsigned size)
{
    uint32_t v = edmac_read32(opaque, addr & ~3);

    return size == 4 ? v : extract32(v, sub_shift(addr, size), size * 8);
}

static void edmac_write(void *opaque, hwaddr addr, uint64_t val,
                        unsigned size)
{
    unsigned sh = size == 4 ? 0 : sub_shift(addr, size);
    uint32_t mask = size == 4 ? ~0u : MAKE_64BIT_MASK(sh, size * 8);

    edmac_write32(opaque, addr & ~3, (uint32_t)val << sh, mask);
}

static uint64_t etherc_read(void *opaque, hwaddr addr, unsigned size)
{
    uint32_t v = etherc_read32(opaque, addr & ~3);

    return size == 4 ? v : extract32(v, sub_shift(addr, size), size * 8);
}

static void etherc_write(void *opaque, hwaddr addr, uint64_t val,
                         unsigned size)
{
    unsigned sh = size == 4 ? 0 : sub_shift(addr, size);
    uint32_t mask = size == 4 ? ~0u : MAKE_64BIT_MASK(sh, size * 8);

    etherc_write32(opaque, addr & ~3, (uint32_t)val << sh, mask);
}

static const MemoryRegionOps edmac_ops = {
    .read = edmac_read,
    .write = edmac_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static const MemoryRegionOps etherc_ops = {
    .read = etherc_read,
    .write = etherc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void rx_ether_cleanup(NetClientState *nc)
{
    RXEtherState *s = qemu_get_nic_opaque(nc);

    s->nic = NULL;
}

static NetClientInfo net_rx_ether_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = rx_ether_can_receive,
    .receive = rx_ether_receive,
    .cleanup = rx_ether_cleanup,
    .link_status_changed = rx_ether_set_link,
};

static void rx_ether_reset_hold(Object *obj, ResetType type)
{
    RXEtherState *s = RX_ETHER(obj);

    s->tdlar = 0;
    s->rdlar = 0;
    s->rmfcr = s->tfucr = s->rfocr = 0;
    s->mahr = s->malr = 0;
    s->trocr = s->cdcr = s->lccr = s->cndcr = s->cefcr = 0;
    s->frecr = s->tsfrcr = s->tlfrcr = s->rfcr = s->mafcr = 0;
    soft_reset(s);
    phy_reset(s);
    /* power-on auto-negotiation */
    s->linksta = false;
    s->phy_an_done = false;
    timer_mod(s->an_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
              s->an_delay_ms);
    s->ecsr = 0;
    update_irq(s);
}

static void rx_ether_realize(DeviceState *dev, Error **errp)
{
    RXEtherState *s = RX_ETHER(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    g_autofree char *name = NULL;

    if (!s->dma_mr) {
        error_setg(errp, TYPE_RX_ETHER ": 'dma-memory' link not set");
        return;
    }
    name = g_strdup_printf(TYPE_RX_ETHER "%u-dma", s->channel);
    address_space_init(&s->dma_as, s->dma_mr, name);

    memory_region_init_io(&s->edmac_mmio, OBJECT(s), &edmac_ops, s,
                          "rx-edmac", RX_ETHER_EDMAC_SIZE);
    memory_region_init_io(&s->etherc_mmio, OBJECT(s), &etherc_ops, s,
                          "rx-etherc", RX_ETHER_ETHERC_SIZE);
    sysbus_init_mmio(sbd, &s->edmac_mmio);
    sysbus_init_mmio(sbd, &s->etherc_mmio);
    sysbus_init_irq(sbd, &s->irq);

    s->an_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, phy_an_timer, s);

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&net_rx_ether_info, &s->conf,
                          object_get_typename(OBJECT(dev)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static void rx_ether_unrealize(DeviceState *dev)
{
    RXEtherState *s = RX_ETHER(dev);

    timer_free(s->an_timer);
    qemu_del_nic(s->nic);
}

static const Property rx_ether_properties[] = {
    DEFINE_NIC_PROPERTIES(RXEtherState, conf),
    DEFINE_PROP_UINT8("channel", RXEtherState, channel, 0),
    DEFINE_PROP_UINT8("phy-addr", RXEtherState, phy_addr, 0),
    DEFINE_PROP_UINT32("an-delay-ms", RXEtherState, an_delay_ms, 100),
    DEFINE_PROP_BOOL("linksta-active-low", RXEtherState, linksta_active_low,
                     true),
    DEFINE_PROP_LINK("dma-memory", RXEtherState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("mdio-peer", RXEtherState, mdio_peer, TYPE_RX_ETHER,
                     RXEtherState *),
};

static void rx_ether_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = rx_ether_realize;
    dc->unrealize = rx_ether_unrealize;
    rc->phases.hold = rx_ether_reset_hold;
    dc->desc = "Renesas RX ETHERC + EDMAC";
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    /* reason: wired into the RX72N MCU (ICU group AL1, module stop) */
    dc->user_creatable = false;
    device_class_set_props(dc, rx_ether_properties);
}

static const TypeInfo rx_ether_info = {
    .name = TYPE_RX_ETHER,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RXEtherState),
    .class_init = rx_ether_class_init,
};

static void rx_ether_register_types(void)
{
    type_register_static(&rx_ether_info);
}

type_init(rx_ether_register_types)
