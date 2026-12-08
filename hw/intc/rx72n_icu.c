/*
 * RX72N Interrupt Control Unit (ICUC)
 *
 * - 256 interrupt vectors with IR / IER / IPR / DTCER
 * - fast interrupt (FIR)
 * - software interrupts SWINT (vector 27) and SWINT2 (vector 26)
 * - group interrupts BE0 (edge, GCRBE0 clear), BL0/BL1/BL2 (level sources,
 *   edge to the ICU), AL0/AL1 (level) and IE0
 * - selectable interrupts B (vectors 128..207) and A (vectors 208..255)
 * - external IRQ pins and NMI
 *
 * Interrupt arbitration: among the vectors with IR=1, IEN=1 and IPR>0 the
 * one with the highest priority wins, ties are broken by the lowest vector
 * number.  The winner is presented to the CPU as (IPR << 8) | vector, the
 * CPU acknowledges it through the "ack" input, which clears IR for edge
 * triggered vectors.
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/intc/rx72n_icu.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "trace.h"

#define A_IR        0x000
#define A_DTCER     0x100
#define A_IER       0x200
#define A_SWINTR    0x2e0
#define A_SWINT2R   0x2e1
#define A_FIR       0x2f0
#define A_IPR       0x300
#define A_DMRSR     0x400
#define A_IRQCR     0x500
#define A_IRQFLTE0  0x520
#define A_IRQFLTE1  0x521
#define A_IRQFLTC0  0x528
#define A_IRQFLTC1  0x52a
#define A_NMISR     0x580
#define A_NMIER     0x581
#define A_NMICLR    0x582
#define A_NMICR     0x583
#define A_EXNMISR   0x584
#define A_EXNMIER   0x585
#define A_EXNMICLR  0x586
#define A_NMIFLTE   0x590
#define A_NMIFLTC   0x594
#define A_GRPIE0    0x5b0
#define A_GENIE0    0x5b4
#define A_GCRIE0    0x5b8
#define A_GRPBE0    0x600
#define A_GRPBL0    0x630
#define A_GRPBL1    0x634
#define A_GRPBL2    0x638
#define A_GENBE0    0x640
#define A_GENBL0    0x670
#define A_GENBL1    0x674
#define A_GENBL2    0x678
#define A_GCRBE0    0x680
#define A_PIBR      0x700
#define A_SLIR      0x700   /* SLIBXR/SLIBR at 0x700 + vector, 128..207 */
#define A_SLIAR     0x900   /* SLIAR at 0x900 + vector, 208..255 */
#define A_GRPAL0    0x830
#define A_GRPAL1    0x834
#define A_GENAL0    0x870
#define A_GENAL1    0x874
#define A_PIAR      0x900
#define A_SLIPRCR   0xa00
#define A_SELEXDR   0xa01

#define FIR_FIEN    0x8000
#define FIR_FVCT    0x00ff

#define IRQMD_LOW       0
#define IRQMD_FALLING   1
#define IRQMD_RISING    2
#define IRQMD_BOTH      3

/*
 * Group interrupts (RX72N hardware manual, 15.2.x / 15.4.4):
 * - GRPBE0 / GRPIE0: ISj latches when the source requests while ENj = 1,
 *   cleared only by GCRxx.CLRj
 * - GRPBLn / GRPALn: ISj = source request & ENj
 * - the group vector itself is level detected: IR = OR(ISj & ENj)
 */
static const struct {
    int vector;
    bool edge_latch;    /* status bits latch (GCR clears) */
} grp_info[RX72N_NR_GROUPS] = {
    [RX72N_GRP_BE0] = { RX72N_VEC_GROUPBE0, true },
    [RX72N_GRP_BL0] = { RX72N_VEC_GROUPBL0, false },
    [RX72N_GRP_BL1] = { RX72N_VEC_GROUPBL1, false },
    [RX72N_GRP_BL2] = { RX72N_VEC_GROUPBL2, false },
    [RX72N_GRP_AL0] = { RX72N_VEC_GROUPAL0, false },
    [RX72N_GRP_AL1] = { RX72N_VEC_GROUPAL1, false },
    [RX72N_GRP_IE0] = { RX72N_VEC_GROUPIE0, true },
};

/*
 * Vectors 16..31 share the priority registers IPR000..IPR007, all other
 * vectors have their own IPR register with the same number.
 */
static int vec_ipr(int vec)
{
    static const int8_t low[32] = {
        [16] = 0, [17] = 0, [18] = 0, [19] = 0, [20] = 0,
        [21] = 1, [22] = 1, [23] = 2, [24] = 2, [25] = 2,
        [26] = 3, [27] = 3, [28] = 4, [29] = 5, [30] = 6, [31] = 7,
    };
    return vec < 32 ? low[vec] : vec;
}

static bool vec_enabled(RX72NICUState *s, int vec)
{
    return (s->ier[vec >> 3] >> (vec & 7)) & 1;
}

static bool vec_is_fast(RX72NICUState *s, int vec)
{
    return (s->fir & FIR_FIEN) && (s->fir & FIR_FVCT) == vec;
}

/* Re-evaluate the highest priority request and update the CPU lines. */
static void icu_update(RX72NICUState *s)
{
    int vec, best = -1, best_pri = 0, fast = -1;

    for (vec = 1; vec < RX72N_NR_VECTORS; vec++) {
        if (!s->ir[vec] || !vec_enabled(s, vec)) {
            continue;
        }
        if (vec_is_fast(s, vec)) {
            fast = vec;
            continue;
        }
        if (s->ipr[vec_ipr(vec)] > best_pri) {
            best = vec;
            best_pri = s->ipr[vec_ipr(vec)];
        }
    }

    if (fast != s->cur_fir) {
        s->cur_fir = fast;
        qemu_set_irq(s->cpu_fir, fast > 0 ? (15 << 8) | fast : 0);
    }
    if (best != s->cur_vec) {
        s->cur_vec = best;
        trace_rx72n_icu_request(best, best_pri);
        qemu_set_irq(s->cpu_irq, best > 0 ? (best_pri << 8) | best : 0);
    }
}

static void icu_raise(RX72NICUState *s, int vec)
{
    if (!s->ir[vec]) {
        s->ir[vec] = 1;
        icu_update(s);
    }
}

/* Input for a fixed vector. */
static void icu_set_vector_level(RX72NICUState *s, int vec, int level)
{
    int prev = s->level[vec];

    level = !!level;
    s->level[vec] = level;
    if (s->level_sense[vec]) {
        if (s->ir[vec] != level) {
            s->ir[vec] = level;
            icu_update(s);
        }
    } else if (level && !prev) {
        icu_raise(s, vec);
    }
}

static void icu_vector_in(void *opaque, int vec, int level)
{
    icu_set_vector_level(RX72N_ICU(opaque), vec, level);
}

/* selectable interrupts: find the vector(s) a source is mapped to */
static void icu_peri_in(RX72NICUState *s, int src, int level, bool is_b,
                        uint8_t *levels)
{
    int vec, lo = is_b ? 128 : 208, hi = is_b ? 207 : 255;
    int prev = levels[src];

    level = !!level;
    levels[src] = level;
    if (!level || prev || src == 0) {
        return;
    }
    for (vec = lo; vec <= hi; vec++) {
        if (s->sli[vec] == src) {
            s->ir[vec] = 1;
        }
    }
    icu_update(s);
}

static void icu_perib_in(void *opaque, int src, int level)
{
    RX72NICUState *s = RX72N_ICU(opaque);
    icu_peri_in(s, src, level, true, s->perib_level);
}

static void icu_peria_in(void *opaque, int src, int level)
{
    RX72NICUState *s = RX72N_ICU(opaque);
    icu_peri_in(s, src, level, false, s->peria_level);
}

/* group interrupts */

static void icu_group_update(RX72NICUState *s, int g)
{
    if (!grp_info[g].edge_latch) {
        s->grp[g] = s->grp_src[g] & s->gen[g];
    }
    icu_set_vector_level(s, grp_info[g].vector,
                         (s->grp[g] & s->gen[g]) != 0);
}

static void icu_group_in(RX72NICUState *s, int g, int bit, int level)
{
    uint32_t mask = 1u << bit;
    uint32_t prev = s->grp_src[g];

    if (level) {
        s->grp_src[g] |= mask;
    } else {
        s->grp_src[g] &= ~mask;
    }
    if (grp_info[g].edge_latch && level && !(prev & mask) &&
        (s->gen[g] & mask)) {
        s->grp[g] |= mask;
    }
    icu_group_update(s, g);
}

#define GROUP_HANDLER(name, g)                                  \
    static void icu_##name##_in(void *opaque, int n, int level) \
    {                                                           \
        icu_group_in(RX72N_ICU(opaque), g, n, level);           \
    }

GROUP_HANDLER(grpbe0, RX72N_GRP_BE0)
GROUP_HANDLER(grpbl0, RX72N_GRP_BL0)
GROUP_HANDLER(grpbl1, RX72N_GRP_BL1)
GROUP_HANDLER(grpbl2, RX72N_GRP_BL2)
GROUP_HANDLER(grpal0, RX72N_GRP_AL0)
GROUP_HANDLER(grpal1, RX72N_GRP_AL1)
GROUP_HANDLER(grpie0, RX72N_GRP_IE0)

/* external IRQ pins */
static void icu_irq_pin_eval(RX72NICUState *s, int n, int prev, int level)
{
    int vec = RX72N_VEC_IRQ0 + n;
    int md = (s->irqcr[n] >> 2) & 3;

    switch (md) {
    case IRQMD_LOW:
        s->level_sense[vec] = 1;
        icu_set_vector_level(s, vec, !level);
        break;
    case IRQMD_FALLING:
        s->level_sense[vec] = 0;
        if (prev && !level) {
            icu_raise(s, vec);
        }
        break;
    case IRQMD_RISING:
        s->level_sense[vec] = 0;
        if (!prev && level) {
            icu_raise(s, vec);
        }
        break;
    case IRQMD_BOTH:
        s->level_sense[vec] = 0;
        if (prev != level) {
            icu_raise(s, vec);
        }
        break;
    }
}

static void icu_irq_pin_in(void *opaque, int n, int level)
{
    RX72NICUState *s = RX72N_ICU(opaque);
    int prev = s->irq_pin[n];

    level = !!level;
    s->irq_pin[n] = level;
    icu_irq_pin_eval(s, n, prev, level);
}

/* NMI */
static void icu_nmi_update(RX72NICUState *s, uint8_t newly)
{
    if (newly & s->nmier) {
        qemu_irq_pulse(s->cpu_nmi);
    }
}

static void icu_nmi_in(void *opaque, int n, int level)
{
    RX72NICUState *s = RX72N_ICU(opaque);
    int prev = s->nmi_level[n];
    uint8_t old = s->nmisr;

    level = !!level;
    s->nmi_level[n] = level;
    if (n == RX72N_NMI_PIN) {
        /* NMIMD: 0 = falling edge, 1 = rising edge */
        bool rising = s->nmicr & 0x08;
        if ((rising && !prev && level) || (!rising && prev && !level)) {
            s->nmisr |= 1 << n;
        }
    } else if (level && !prev) {
        s->nmisr |= 1 << n;
    }
    icu_nmi_update(s, s->nmisr & ~old);
}

/* CPU acknowledge */
static void icu_ack(void *opaque, int n, int vec)
{
    RX72NICUState *s = RX72N_ICU(opaque);

    if (vec <= 0 || vec >= RX72N_NR_VECTORS) {
        return;
    }
    trace_rx72n_icu_ack(vec);
    if (!s->level_sense[vec]) {
        s->ir[vec] = 0;
    }
    /* force the lines to be re-evaluated */
    if (s->cur_vec == vec) {
        s->cur_vec = -1;
        qemu_set_irq(s->cpu_irq, 0);
    }
    if (s->cur_fir == vec) {
        s->cur_fir = -1;
        qemu_set_irq(s->cpu_fir, 0);
    }
    icu_update(s);
}

static uint32_t *grp_reg(RX72NICUState *s, hwaddr addr, bool *is_gen,
                         bool *is_gcr)
{
    static const struct { hwaddr grp, gen, gcr; int g; } map[] = {
        { A_GRPBE0, A_GENBE0, A_GCRBE0, RX72N_GRP_BE0 },
        { A_GRPBL0, A_GENBL0, 0, RX72N_GRP_BL0 },
        { A_GRPBL1, A_GENBL1, 0, RX72N_GRP_BL1 },
        { A_GRPBL2, A_GENBL2, 0, RX72N_GRP_BL2 },
        { A_GRPAL0, A_GENAL0, 0, RX72N_GRP_AL0 },
        { A_GRPAL1, A_GENAL1, 0, RX72N_GRP_AL1 },
        { A_GRPIE0, A_GENIE0, A_GCRIE0, RX72N_GRP_IE0 },
    };
    int i;

    *is_gen = *is_gcr = false;
    for (i = 0; i < ARRAY_SIZE(map); i++) {
        if (addr == map[i].grp) {
            return &s->grp[map[i].g];
        }
        if (addr == map[i].gen) {
            *is_gen = true;
            return &s->gen[map[i].g];
        }
        if (map[i].gcr && addr == map[i].gcr) {
            *is_gcr = true;
            return &s->grp[map[i].g];
        }
    }
    return NULL;
}

static int grp_index(RX72NICUState *s, uint32_t *reg)
{
    if (reg >= s->grp && reg < s->grp + RX72N_NR_GROUPS) {
        return reg - s->grp;
    }
    return reg - s->gen;
}

static uint64_t icu_read(void *opaque, hwaddr addr, unsigned size)
{
    RX72NICUState *s = RX72N_ICU(opaque);
    uint32_t *g;
    bool is_gen, is_gcr;
    uint64_t ret = 0;

    g = grp_reg(s, addr & ~3, &is_gen, &is_gcr);
    if (g) {
        if (is_gcr) {
            return 0;
        }
        /* big endian byte addresses within the 32-bit register */
        return extract32(*g, (4 - (addr & 3) - size) * 8, size * 8);
    }

    switch (addr) {
    case A_IR ... A_IR + 0xff:
        return s->ir[addr - A_IR];
    case A_DTCER ... A_DTCER + 0xff:
        return s->dtcer[addr - A_DTCER];
    case A_IER ... A_IER + 0x1f:
        return s->ier[addr - A_IER];
    case A_SWINTR:
    case A_SWINT2R:
        return 0;
    case A_FIR:
        return size == 1 ? (s->fir >> 8) : s->fir;
    case A_FIR + 1:
        return s->fir & 0xff;
    case A_IPR ... A_IPR + 0xff:
        return s->ipr[addr - A_IPR];
    case A_DMRSR ... A_DMRSR + 0x1f:
        return (addr & 3) ? 0 : s->dmrsr[(addr - A_DMRSR) >> 2];
    case A_IRQCR ... A_IRQCR + 0xf:
        return s->irqcr[addr - A_IRQCR];
    case A_IRQFLTE0:
    case A_IRQFLTE1:
        return s->irqflte[addr - A_IRQFLTE0];
    case A_IRQFLTC0:
    case A_IRQFLTC1:
        return s->irqfltc[(addr - A_IRQFLTC0) >> 1];
    case A_NMISR:
        return s->nmisr;
    case A_NMIER:
        return s->nmier;
    case A_NMICLR:
        return 0;
    case A_NMICR:
        return s->nmicr;
    case A_EXNMISR:
        return s->exnmisr;
    case A_EXNMIER:
        return s->exnmier;
    case A_EXNMICLR:
        return 0;
    case A_NMIFLTE:
        return s->nmiflte;
    case A_NMIFLTC:
        return s->nmifltc;
    case A_PIBR ... A_PIBR + 0xb: {
        /* pending status of B sources, 8 per register */
        int base = (addr - A_PIBR) * 8, i;
        for (i = 0; i < 8; i++) {
            ret |= (uint64_t)(s->perib_level[(base + i) % RX72N_NR_PERIB]
                              & 1) << i;
        }
        return ret;
    }
    case A_SLIR + 128 ... A_SLIR + 207:
        return s->sli[addr - A_SLIR];
    case A_SLIAR + 208 ... A_SLIAR + 255:
        return s->sli[addr - A_SLIAR];
    case A_PIAR ... A_PIAR + 0xc: {
        int base = (addr - A_PIAR) * 8, i;
        for (i = 0; i < 8; i++) {
            ret |= (uint64_t)(s->peria_level[(base + i) % RX72N_NR_PERIA]
                              & 1) << i;
        }
        return ret;
    }
    case A_SLIPRCR:
        return s->sliprcr;
    case A_SELEXDR:
        return s->selexdr;
    default:
        qemu_log_mask(LOG_UNIMP, "rx72n-icu: read of unimplemented register "
                      "0x%" HWADDR_PRIx "\n", addr);
        return 0;
    }
}

static void icu_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RX72NICUState *s = RX72N_ICU(opaque);
    uint32_t *g;
    bool is_gen, is_gcr;
    int vec;

    g = grp_reg(s, addr & ~3, &is_gen, &is_gcr);
    if (g) {
        int gi = grp_index(s, g);
        unsigned sh = (4 - (addr & 3) - size) * 8;
        uint32_t v = deposit32(0, sh, size * 8, val);
        uint32_t m = deposit32(0, sh, size * 8, ~0u);
        if (is_gen) {
            s->gen[gi] = (s->gen[gi] & ~m) | (v & m);
            icu_group_update(s, gi);
        } else if (is_gcr) {
            /* GCRBE0 / GCRIE0: writing 1 clears latched status */
            s->grp[gi] &= ~(v & m);
            icu_group_update(s, gi);
        }
        /* GRPxxx registers are read only */
        return;
    }

    switch (addr) {
    case A_IR ... A_IR + 0xff:
        vec = addr - A_IR;
        /* only writing 0 to an edge triggered IR has an effect */
        if (!s->level_sense[vec] && !(val & 1)) {
            s->ir[vec] = 0;
            icu_update(s);
        }
        break;
    case A_DTCER ... A_DTCER + 0xff:
        s->dtcer[addr - A_DTCER] = val & 1;
        break;
    case A_IER ... A_IER + 0x1f:
        s->ier[addr - A_IER] = val;
        icu_update(s);
        break;
    case A_SWINTR:
        if (val & 1) {
            icu_raise(s, RX72N_VEC_SWINT);
        }
        break;
    case A_SWINT2R:
        if (val & 1) {
            icu_raise(s, RX72N_VEC_SWINT2);
        }
        break;
    case A_FIR:
        if (size == 1) {        /* upper byte: FIEN */
            s->fir = (s->fir & 0x00ff) | ((val << 8) & FIR_FIEN);
        } else {
            s->fir = val & (FIR_FIEN | FIR_FVCT);
        }
        icu_update(s);
        break;
    case A_FIR + 1:             /* lower byte: FVCT */
        s->fir = (s->fir & 0xff00) | (val & 0xff);
        icu_update(s);
        break;
    case A_IPR ... A_IPR + 0xff:
        s->ipr[addr - A_IPR] = val & 0xf;
        icu_update(s);
        break;
    case A_DMRSR ... A_DMRSR + 0x1f:
        if (!(addr & 3)) {
            s->dmrsr[(addr - A_DMRSR) >> 2] = val;
        }
        break;
    case A_IRQCR ... A_IRQCR + 0xf: {
        int n = addr - A_IRQCR;
        s->irqcr[n] = val & 0x0c;
        icu_irq_pin_eval(s, n, s->irq_pin[n], s->irq_pin[n]);
        break;
    }
    case A_IRQFLTE0:
    case A_IRQFLTE1:
        s->irqflte[addr - A_IRQFLTE0] = val;
        break;
    case A_IRQFLTC0:
    case A_IRQFLTC1:
        s->irqfltc[(addr - A_IRQFLTC0) >> 1] = val;
        break;
    case A_NMISR:
        break;
    case A_NMIER: {
        /* write-once: bits can only be set */
        uint8_t newly = val & ~s->nmier & 0x7f;
        s->nmier |= newly;
        icu_nmi_update(s, s->nmisr & newly);
        break;
    }
    case A_NMICLR:
        s->nmisr &= ~(val & 0x3f);
        break;
    case A_NMICR:
        if (!(s->nmier & 1)) {
            s->nmicr = val & 0x08;
        }
        break;
    case A_EXNMISR:
        break;
    case A_EXNMIER:
        s->exnmier |= val & 0x03;
        break;
    case A_EXNMICLR:
        s->exnmisr &= ~(val & 0x03);
        break;
    case A_NMIFLTE:
        s->nmiflte = val & 1;
        break;
    case A_NMIFLTC:
        s->nmifltc = val & 3;
        break;
    case A_PIBR ... A_PIBR + 0xb:
    case A_PIAR ... A_PIAR + 0xc:
        break;
    case A_SLIR + 128 ... A_SLIR + 207:
    case A_SLIAR + 208 ... A_SLIAR + 255:
        vec = addr - (addr >= A_SLIAR ? A_SLIAR : A_SLIR);
        if (s->sliprcr & 1) {
            qemu_log_mask(LOG_GUEST_ERROR, "rx72n-icu: SLIxR%d write while "
                          "SLIPRCR.WPRC=1\n", vec);
            break;
        }
        s->sli[vec] = val;
        break;
    case A_SLIPRCR:
        s->sliprcr = val & 1;
        break;
    case A_SELEXDR:
        s->selexdr = val & 3;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "rx72n-icu: write of unimplemented register "
                      "0x%" HWADDR_PRIx " = 0x%" PRIx64 "\n", addr, val);
        break;
    }
}

static const MemoryRegionOps icu_ops = {
    .read = icu_read,
    .write = icu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
        .unaligned = false,
    },
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void icu_reset_hold(Object *obj, ResetType type)
{
    RX72NICUState *s = RX72N_ICU(obj);
    int g, vec;

    memset(s->ir, 0, sizeof(s->ir));
    memset(s->dtcer, 0, sizeof(s->dtcer));
    memset(s->ier, 0, sizeof(s->ier));
    memset(s->ipr, 0, sizeof(s->ipr));
    memset(s->level, 0, sizeof(s->level));
    memset(s->level_sense, 0, sizeof(s->level_sense));
    memset(s->dmrsr, 0, sizeof(s->dmrsr));
    memset(s->irqcr, 0, sizeof(s->irqcr));
    memset(s->sli, 0, sizeof(s->sli));
    memset(s->irqflte, 0, sizeof(s->irqflte));
    memset(s->irqfltc, 0, sizeof(s->irqfltc));
    s->fir = 0;
    s->nmisr = s->nmier = s->nmicr = s->nmiflte = s->nmifltc = 0;
    s->exnmisr = s->exnmier = 0;
    s->sliprcr = s->selexdr = 0;
    for (g = 0; g < RX72N_NR_GROUPS; g++) {
        s->grp[g] = 0;
        s->gen[g] = 0;
        s->level_sense[grp_info[g].vector] = 1;
    }
    /* IRQ pins default to low level detection */
    for (vec = 0; vec < RX72N_NR_IRQPIN; vec++) {
        s->level_sense[RX72N_VEC_IRQ0 + vec] = 1;
        s->ir[RX72N_VEC_IRQ0 + vec] = !s->irq_pin[vec];
    }
    s->cur_vec = -1;
    s->cur_fir = -1;
}

static void icu_reset_exit(Object *obj, ResetType type)
{
    RX72NICUState *s = RX72N_ICU(obj);

    qemu_set_irq(s->cpu_irq, 0);
    qemu_set_irq(s->cpu_fir, 0);
    icu_update(s);
}

static void icu_init(Object *obj)
{
    RX72NICUState *s = RX72N_ICU(obj);
    DeviceState *dev = DEVICE(obj);
    int i;

    memory_region_init_io(&s->mmio, obj, &icu_ops, s, "rx72n-icu", 0xb00);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);

    qdev_init_gpio_in_named(dev, icu_vector_in, "vector", RX72N_NR_VECTORS);
    qdev_init_gpio_in_named(dev, icu_perib_in, "perib", RX72N_NR_PERIB);
    qdev_init_gpio_in_named(dev, icu_peria_in, "peria", RX72N_NR_PERIA);
    qdev_init_gpio_in_named(dev, icu_grpbe0_in, "grpbe0", 32);
    qdev_init_gpio_in_named(dev, icu_grpbl0_in, "grpbl0", 32);
    qdev_init_gpio_in_named(dev, icu_grpbl1_in, "grpbl1", 32);
    qdev_init_gpio_in_named(dev, icu_grpbl2_in, "grpbl2", 32);
    qdev_init_gpio_in_named(dev, icu_grpal0_in, "grpal0", 32);
    qdev_init_gpio_in_named(dev, icu_grpal1_in, "grpal1", 32);
    qdev_init_gpio_in_named(dev, icu_grpie0_in, "grpie0", 32);
    qdev_init_gpio_in_named(dev, icu_irq_pin_in, "irq", RX72N_NR_IRQPIN);
    qdev_init_gpio_in_named(dev, icu_nmi_in, "nmi", 8);
    qdev_init_gpio_in_named(dev, icu_ack, "ack", 1);
    qdev_init_gpio_out_named(dev, &s->cpu_irq, "cpu-irq", 1);
    qdev_init_gpio_out_named(dev, &s->cpu_fir, "cpu-fir", 1);
    qdev_init_gpio_out_named(dev, &s->cpu_nmi, "cpu-nmi", 1);

    /* IRQ pins are pulled up (inactive) */
    for (i = 0; i < RX72N_NR_IRQPIN; i++) {
        s->irq_pin[i] = 1;
    }
    for (i = 0; i < ARRAY_SIZE(s->nmi_level); i++) {
        s->nmi_level[i] = 0;
    }
    s->nmi_level[RX72N_NMI_PIN] = 1;
}

/*
 * Host side pin drivers (qom-set /machine/mcu/icu ...), for external
 * interrupt sources that have no device model:
 *   irq-pins     level of IRQ0..15 as a bit mask (pins are high = inactive
 *                by default)
 *   nmi-pin      level of the NMI pin
 *   pulse-peria  pulse a selectable interrupt A source (by source number)
 *   pulse-perib  pulse a selectable interrupt B source
 */
static void prop_get_irq_pins(Object *obj, Visitor *v, const char *name,
                              void *opaque, Error **errp)
{
    RX72NICUState *s = RX72N_ICU(obj);
    uint32_t val = 0;
    int i;

    for (i = 0; i < RX72N_NR_IRQPIN; i++) {
        val |= (uint32_t)s->irq_pin[i] << i;
    }
    visit_type_uint32(v, name, &val, errp);
}

static void prop_set_irq_pins(Object *obj, Visitor *v, const char *name,
                              void *opaque, Error **errp)
{
    uint32_t val;
    int i;

    if (!visit_type_uint32(v, name, &val, errp)) {
        return;
    }
    for (i = 0; i < RX72N_NR_IRQPIN; i++) {
        icu_irq_pin_in(obj, i, (val >> i) & 1);
    }
}

static bool prop_get_nmi_pin(Object *obj, Error **errp)
{
    return RX72N_ICU(obj)->nmi_level[RX72N_NMI_PIN];
}

static void prop_set_nmi_pin(Object *obj, bool value, Error **errp)
{
    icu_nmi_in(obj, RX72N_NMI_PIN, value);
}

static void prop_pulse_peri(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    bool is_b = !strcmp(name, "pulse-perib");
    uint32_t src;

    if (!visit_type_uint32(v, name, &src, errp)) {
        return;
    }
    if (src == 0 || src >= (is_b ? RX72N_NR_PERIB : RX72N_NR_PERIA)) {
        error_setg(errp, "source number out of range");
        return;
    }
    if (is_b) {
        icu_perib_in(obj, src, 1);
        icu_perib_in(obj, src, 0);
    } else {
        icu_peria_in(obj, src, 1);
        icu_peria_in(obj, src, 0);
    }
}

static const VMStateDescription vmstate_rx72n_icu = {
    .name = "rx72n-icu",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(ir, RX72NICUState, RX72N_NR_VECTORS),
        VMSTATE_UINT8_ARRAY(dtcer, RX72NICUState, RX72N_NR_VECTORS),
        VMSTATE_UINT8_ARRAY(ier, RX72NICUState, RX72N_NR_VECTORS / 8),
        VMSTATE_UINT8_ARRAY(ipr, RX72NICUState, RX72N_NR_VECTORS),
        VMSTATE_UINT8_ARRAY(level, RX72NICUState, RX72N_NR_VECTORS),
        VMSTATE_UINT8_ARRAY(level_sense, RX72NICUState, RX72N_NR_VECTORS),
        VMSTATE_UINT16(fir, RX72NICUState),
        VMSTATE_UINT8_ARRAY(irqcr, RX72NICUState, RX72N_NR_IRQPIN),
        VMSTATE_UINT8_ARRAY(irq_pin, RX72NICUState, RX72N_NR_IRQPIN),
        VMSTATE_UINT8(nmisr, RX72NICUState),
        VMSTATE_UINT8(nmier, RX72NICUState),
        VMSTATE_UINT8(nmicr, RX72NICUState),
        VMSTATE_UINT32_ARRAY(grp, RX72NICUState, RX72N_NR_GROUPS),
        VMSTATE_UINT32_ARRAY(gen, RX72NICUState, RX72N_NR_GROUPS),
        VMSTATE_UINT32_ARRAY(grp_src, RX72NICUState, RX72N_NR_GROUPS),
        VMSTATE_UINT8_ARRAY(sli, RX72NICUState, RX72N_NR_VECTORS),
        VMSTATE_UINT8(sliprcr, RX72NICUState),
        VMSTATE_INT32(cur_vec, RX72NICUState),
        VMSTATE_INT32(cur_fir, RX72NICUState),
        VMSTATE_END_OF_LIST()
    }
};

static void icu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "RX72N interrupt controller";
    dc->vmsd = &vmstate_rx72n_icu;
    rc->phases.hold = icu_reset_hold;
    rc->phases.exit = icu_reset_exit;

    object_class_property_add(klass, "irq-pins", "uint32", prop_get_irq_pins,
                              prop_set_irq_pins, NULL, NULL);
    object_class_property_set_description(klass, "irq-pins",
        "Levels of the IRQ0..IRQ15 pins (bit mask, 1 = high)");
    object_class_property_add_bool(klass, "nmi-pin", prop_get_nmi_pin,
                                   prop_set_nmi_pin);
    object_class_property_set_description(klass, "nmi-pin",
        "Level of the NMI pin");
    object_class_property_add(klass, "pulse-peria", "uint32", NULL,
                              prop_pulse_peri, NULL, NULL);
    object_class_property_set_description(klass, "pulse-peria",
        "Pulse a selectable interrupt A source");
    object_class_property_add(klass, "pulse-perib", "uint32", NULL,
                              prop_pulse_peri, NULL, NULL);
    object_class_property_set_description(klass, "pulse-perib",
        "Pulse a selectable interrupt B source");
}

static const TypeInfo icu_info = {
    .name = TYPE_RX72N_ICU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RX72NICUState),
    .instance_init = icu_init,
    .class_init = icu_class_init,
};

static void icu_register_types(void)
{
    type_register_static(&icu_info);
}

type_init(icu_register_types)
