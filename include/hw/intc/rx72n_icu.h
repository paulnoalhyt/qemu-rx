/*
 * RX72N Interrupt Control Unit (ICUC)
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#ifndef HW_INTC_RX72N_ICU_H
#define HW_INTC_RX72N_ICU_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_RX72N_ICU "rx72n-icu"
OBJECT_DECLARE_SIMPLE_TYPE(RX72NICUState, RX72N_ICU)

#define RX72N_NR_VECTORS    256
#define RX72N_NR_PERIB      128     /* selectable interrupt B sources */
#define RX72N_NR_PERIA      128     /* selectable interrupt A sources */
#define RX72N_NR_IRQPIN     16

/* fixed vectors */
#define RX72N_VEC_SWINT2    26
#define RX72N_VEC_SWINT     27
#define RX72N_VEC_IRQ0      64
#define RX72N_VEC_GROUPBE0  106
#define RX72N_VEC_GROUPBL2  107
#define RX72N_VEC_GROUPBL0  110
#define RX72N_VEC_GROUPBL1  111
#define RX72N_VEC_GROUPAL0  112
#define RX72N_VEC_GROUPAL1  113
#define RX72N_VEC_GROUPIE0  17

/* group interrupt controllers */
enum {
    RX72N_GRP_BE0,
    RX72N_GRP_BL0,
    RX72N_GRP_BL1,
    RX72N_GRP_BL2,
    RX72N_GRP_AL0,
    RX72N_GRP_AL1,
    RX72N_GRP_IE0,
    RX72N_NR_GROUPS
};

/* NMI sources (NMISR bit numbers) */
#define RX72N_NMI_PIN       0
#define RX72N_NMI_OST       1
#define RX72N_NMI_WDT       2
#define RX72N_NMI_IWDT      3
#define RX72N_NMI_LVD1      4
#define RX72N_NMI_LVD2      5

/*
 * GPIO inputs (named):
 *   "vector"  [256] - fixed vector requests (edge, or level if configured)
 *   "perib"   [128] - selectable interrupt B sources (edge)
 *   "peria"   [128] - selectable interrupt A sources (edge)
 *   "grpbe0", "grpbl0", "grpbl1", "grpbl2", "grpal0", "grpal1", "grpie0"
 *             [32]  - group interrupt sources (level)
 *   "irq"     [16]  - external IRQ pins
 *   "nmi"     [8]   - NMI sources (NMISR bit number)
 *   "ack"     [1]   - interrupt acknowledge from the CPU
 * GPIO outputs: "cpu-irq", "cpu-fir", "cpu-nmi"
 */
struct RX72NICUState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    uint8_t ir[RX72N_NR_VECTORS];
    uint8_t dtcer[RX72N_NR_VECTORS];
    uint8_t ier[RX72N_NR_VECTORS / 8];
    uint8_t ipr[RX72N_NR_VECTORS];
    uint8_t level[RX72N_NR_VECTORS];       /* current input level */
    uint8_t level_sense[RX72N_NR_VECTORS]; /* 1: level sensitive vector */
    uint16_t fir;
    uint8_t dmrsr[8];
    uint8_t irqcr[RX72N_NR_IRQPIN];
    uint8_t irq_pin[RX72N_NR_IRQPIN];
    uint8_t irqflte[2];
    uint16_t irqfltc[2];
    uint8_t nmisr, nmier, nmicr, nmiflte, nmifltc;
    uint8_t exnmisr, exnmier;
    uint8_t nmi_level[8];
    uint32_t grp[RX72N_NR_GROUPS];      /* status */
    uint32_t gen[RX72N_NR_GROUPS];      /* enable */
    uint32_t grp_src[RX72N_NR_GROUPS];  /* source levels */
    uint8_t sli[RX72N_NR_VECTORS];      /* SLIBXR/SLIBR/SLIAR (128..255) */
    uint8_t sliprcr;
    uint8_t selexdr;
    uint8_t perib_level[RX72N_NR_PERIB];
    uint8_t peria_level[RX72N_NR_PERIA];

    int cur_vec;        /* vector currently presented to the CPU, or -1 */
    int cur_fir;        /* fast vector currently presented, or -1 */

    qemu_irq cpu_irq;
    qemu_irq cpu_fir;
    qemu_irq cpu_nmi;
};

#endif
