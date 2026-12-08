/*
 * RX72N system control
 *
 * - SYSTEM registers at 0x80000 and 0x8C280: clock control (SCKCR, SCKCR2,
 *   SCKCR3, PLLCR, PLLCR2, PPLLCR*, MOSCCR, SOSCCR, LOCOCR, ILOCOCR,
 *   HOCOCR*, ...), module stop (MSTPCRA..D), reset status (RSTSR0/1/2),
 *   software reset (SWRR), register write protection (PRCR).
 * - OSCOVFSR reflects the oscillator stop bits (an oscillator is "stable"
 *   as soon as it is enabled), so the startup code polling loops complete.
 * - The clock tree is evaluated whenever a clock register changes and the
 *   resulting ICLK / PCLKA..D / FCLK / BCLK are exported as QEMU clocks, so
 *   timers and serial ports use exactly the frequency the firmware set up.
 * - FLASH (ROMCE, MEMWAIT), BSC (bus error registers) and TEMPS are plain
 *   storage.  RTC: RCR2.RESET self clears, START / CNTMD read back; the
 *   other RTC registers are storage.
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bitops.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/rx72n_sysctl.h"
#include "migration/vmstate.h"
#include "system/runstate.h"
#include "trace.h"

/* SYSTEM (offsets from 0x80000) */
#define A_MDMONR    0x000
#define A_SYSCR0    0x006
#define A_SYSCR1    0x008
#define A_SBYCR     0x00c
#define A_MSTPCRA   0x010
#define A_MSTPCRB   0x014
#define A_MSTPCRC   0x018
#define A_MSTPCRD   0x01c
#define A_SCKCR     0x020
#define A_SCKCR2    0x024
#define A_SCKCR3    0x026
#define A_PLLCR     0x028
#define A_PLLCR2    0x02a
#define A_BCKCR     0x030
#define A_MOSCCR    0x032
#define A_SOSCCR    0x033
#define A_LOCOCR    0x034
#define A_ILOCOCR   0x035
#define A_HOCOCR    0x036
#define A_HOCOCR2   0x037
#define A_OSCOVFSR  0x03c
#define A_CKOCR     0x03e
#define A_OSTDCR    0x040
#define A_OSTDSR    0x041
#define A_PACKCR    0x044
#define A_PPLLCR    0x048
#define A_PPLLCR2   0x04a
#define A_PPLLCR3   0x04b
#define A_OPCCR     0x0a0
#define A_RSTCKCR   0x0a1
#define A_MOSCWTCR  0x0a2
#define A_SOSCWTCR  0x0a3
#define A_RSTSR2    0x0c0
#define A_SWRR      0x0c2
#define A_LVD1CR1   0x0e0
#define A_LVD1SR    0x0e1
#define A_LVD2CR1   0x0e2
#define A_LVD2SR    0x0e3
#define A_PRCR      0x3fe

/* FLASH block (offsets from 0x81000) */
#define A_MEMWAIT   0x01c

/* SYSEXT (offsets from 0x8C280) */
#define A_DPSBYCR   0x00
#define A_RSTSR0    0x10
#define A_RSTSR1    0x11
#define A_MOFCR     0x13
#define A_HOCOPCR   0x14
#define A_LVCMPCR   0x17
#define A_LVDLVLR   0x18
#define A_LVD1CR0   0x1a
#define A_LVD2CR0   0x1b

/* RTC (offsets from 0x8C400) */
#define A_RCR1      0x22
#define A_RCR2      0x24
#define A_RCR3      0x26
#define A_RCR4      0x28

#define PRCR_PRC0   0x01    /* clock generation */
#define PRCR_PRC1   0x02    /* operating modes, low power, software reset */
#define PRCR_PRC3   0x08    /* LVD */
#define PRCR_KEY    0xa5

#define LOCO_HZ     240000
#define ILOCO_HZ    120000
#define SOSC_HZ     32768

typedef struct RegDesc {
    uint16_t addr;
    uint8_t size;
    uint8_t prc;
    uint32_t reset;
    bool clock;     /* affects the clock tree */
} RegDesc;

static const RegDesc sys_regs[] = {
    { A_MDMONR,   2, 0,         0x0001 },
    { A_SYSCR0,   2, PRCR_PRC1, 0x0001 },
    { A_SYSCR1,   2, PRCR_PRC1, 0x0001 },
    { A_SBYCR,    2, PRCR_PRC1, 0x4000 },
    { A_MSTPCRA,  4, PRCR_PRC1, 0x4fffffff },
    { A_MSTPCRB,  4, PRCR_PRC1, 0xffffffff },
    { A_MSTPCRC,  4, PRCR_PRC1, 0xffff0000 },
    { A_MSTPCRD,  4, PRCR_PRC1, 0xffffffff },
    { A_SCKCR,    4, PRCR_PRC0, 0x44044444, true },
    { A_SCKCR2,   2, PRCR_PRC0, 0x0011, true },
    { A_SCKCR3,   2, PRCR_PRC0, 0x0000, true },
    { A_PLLCR,    2, PRCR_PRC0, 0x1d00, true },
    { A_PLLCR2,   1, PRCR_PRC0, 0x01, true },
    { A_BCKCR,    1, PRCR_PRC0, 0x00 },
    { A_MOSCCR,   1, PRCR_PRC0, 0x01, true },
    { A_SOSCCR,   1, PRCR_PRC0, 0x00, true },
    { A_LOCOCR,   1, PRCR_PRC0, 0x00, true },
    { A_ILOCOCR,  1, PRCR_PRC0, 0x00 },
    { A_HOCOCR,   1, PRCR_PRC0, 0x01, true },
    { A_HOCOCR2,  1, PRCR_PRC0, 0x00, true },
    { A_OSCOVFSR, 1, 0,         0x00 },
    { A_CKOCR,    2, PRCR_PRC0, 0x0001 },
    { A_OSTDCR,   1, PRCR_PRC0, 0x00 },
    { A_OSTDSR,   1, PRCR_PRC0, 0x00 },
    { A_PACKCR,   2, PRCR_PRC0, 0x0000 },
    { A_PPLLCR,   2, PRCR_PRC0, 0x1300 },
    { A_PPLLCR2,  1, PRCR_PRC0, 0x01 },
    { A_PPLLCR3,  1, PRCR_PRC0, 0x00 },
    { A_OPCCR,    1, PRCR_PRC1, 0x00 },
    { A_RSTCKCR,  1, PRCR_PRC1, 0x01 },
    { A_MOSCWTCR, 1, PRCR_PRC0, 0x53 },
    { A_SOSCWTCR, 1, PRCR_PRC0, 0x21 },
    { A_RSTSR2,   1, 0,         0x00 },
    { A_SWRR,     2, PRCR_PRC1, 0x0000 },
    { A_LVD1CR1,  1, PRCR_PRC3, 0x01 },
    { A_LVD1SR,   1, PRCR_PRC3, 0x02 },
    { A_LVD2CR1,  1, PRCR_PRC3, 0x01 },
    { A_LVD2SR,   1, PRCR_PRC3, 0x02 },
    { A_PRCR,     2, 0,         0x0000 },
};

static const RegDesc sysext_regs[] = {
    { A_DPSBYCR,  1, PRCR_PRC1, 0x01 },
    { 0x02,       4, PRCR_PRC1, 0x00 },    /* DPSIER0..3 */
    { 0x06,       4, PRCR_PRC1, 0x00 },    /* DPSIFR0..3 */
    { 0x0a,       4, PRCR_PRC1, 0x00 },    /* DPSIEGR0..3 */
    { A_RSTSR0,   1, 0,         0x00 },
    { A_RSTSR1,   1, 0,         0x00 },
    { A_MOFCR,    1, PRCR_PRC0, 0x00 },
    { A_HOCOPCR,  1, PRCR_PRC0, 0x00 },
    { A_LVCMPCR,  1, PRCR_PRC3, 0x00 },
    { A_LVDLVLR,  1, PRCR_PRC3, 0x07 },
    { A_LVD1CR0,  1, PRCR_PRC3, 0x80 },
    { A_LVD2CR0,  1, PRCR_PRC3, 0x80 },
};

static const RegDesc *find_reg(const RegDesc *tbl, int n, hwaddr addr)
{
    int i;

    for (i = 0; i < n; i++) {
        if (addr >= tbl[i].addr && addr < tbl[i].addr + tbl[i].size) {
            return &tbl[i];
        }
    }
    return NULL;
}

/*
 * RX I/O registers have fixed, big endian byte addresses whatever the CPU
 * data endianness (RX72N hardware manual 2.5.2: e.g. TDRH is at the lower
 * address than TDRL), while a 16 / 32 bit access returns the register
 * value.  Keeping the register images in big endian byte order gives
 * exactly that for every access width.
 */
static uint32_t rd(const uint8_t *mem, hwaddr addr, unsigned size)
{
    switch (size) {
    case 1:
        return mem[addr];
    case 2:
        return lduw_be_p(mem + addr);
    default:
        return ldl_be_p(mem + addr);
    }
}

static void wr(uint8_t *mem, hwaddr addr, unsigned size, uint32_t val)
{
    switch (size) {
    case 1:
        mem[addr] = val;
        break;
    case 2:
        stw_be_p(mem + addr, val);
        break;
    default:
        stl_be_p(mem + addr, val);
        break;
    }
}

static void load_reset(uint8_t *mem, const RegDesc *tbl, int n)
{
    int i;

    for (i = 0; i < n; i++) {
        wr(mem, tbl[i].addr, tbl[i].size, tbl[i].reset);
    }
}

/*
 * Clock tree
 */
static uint64_t pll_hz(RX72NSysCtlState *s)
{
    uint16_t pllcr = lduw_be_p(&s->sys[A_PLLCR]);
    uint64_t src, div, stc;

    if (s->sys[A_PLLCR2] & 1) {
        return 0;       /* PLL stopped */
    }
    if (pllcr & 0x10) {
        static const uint32_t hoco[] = { 16000000, 18000000, 20000000,
                                         20000000 };
        src = hoco[s->sys[A_HOCOCR2] & 3];
    } else {
        src = s->xtal_hz;
    }
    div = (pllcr & 3) + 1;
    stc = (pllcr >> 8) & 0x3f;
    /* multiplication factor = (STC + 1) / 2 */
    return src * (stc + 1) / (2 * div);
}

static uint64_t sysclk_hz(RX72NSysCtlState *s)
{
    static const uint32_t hoco[] = { 16000000, 18000000, 20000000,
                                     20000000 };
    uint16_t sckcr3 = lduw_be_p(&s->sys[A_SCKCR3]);

    switch ((sckcr3 >> 8) & 7) {
    case 0:
        return LOCO_HZ;
    case 1:
        return hoco[s->sys[A_HOCOCR2] & 3];
    case 2:
        return s->xtal_hz;
    case 3:
        return SOSC_HZ;
    case 4:
        return pll_hz(s);
    default:
        return 0;
    }
}

static void update_clocks(RX72NSysCtlState *s)
{
    uint64_t clk = sysclk_hz(s);
    uint32_t sckcr = ldl_be_p(&s->sys[A_SCKCR]);

#define DIV(shift) (clk >> extract32(sckcr, shift, 4))
    trace_rx72n_sysctl_clocks(clk, DIV(24), DIV(12), DIV(8));
    clock_update_hz(s->iclk, DIV(24));
    clock_update_hz(s->fclk, DIV(28));
    clock_update_hz(s->bclk, DIV(16));
    clock_update_hz(s->pclka, DIV(12));
    clock_update_hz(s->pclkb, DIV(8));
    clock_update_hz(s->pclkc, DIV(4));
    clock_update_hz(s->pclkd, DIV(0));
#undef DIV
}

/* OSCOVFSR: an enabled oscillator is immediately stable */
static uint8_t oscovfsr(RX72NSysCtlState *s)
{
    uint8_t v = 0;

    if (!(s->sys[A_MOSCCR] & 1)) {
        v |= 0x01;  /* MOOVF */
    }
    if (!(s->sys[A_SOSCCR] & 1)) {
        v |= 0x02;  /* SOOVF */
    }
    if (!(s->sys[A_PLLCR2] & 1)) {
        v |= 0x04;  /* PLOVF */
    }
    if (!(s->sys[A_HOCOCR] & 1)) {
        v |= 0x08;  /* HCOVF */
    }
    if (!(s->sys[A_ILOCOCR] & 1)) {
        v |= 0x10;  /* ILCOVF */
    }
    if (!(s->sys[A_PPLLCR2] & 1)) {
        v |= 0x20;  /* PPLOVF */
    }
    return v;
}

uint32_t rx72n_sysctl_mstpcr(RX72NSysCtlState *s, int reg)
{
    return ldl_be_p(&s->sys[A_MSTPCRA + reg * 4]);
}

static void mstp_notify(RX72NSysCtlState *s)
{
    if (s->mstp_notify) {
        s->mstp_notify(s->mstp_opaque);
    }
}

void rx72n_sysctl_reset_request(RX72NSysCtlState *s, uint8_t rstsr2_flag)
{
    s->rstsr2 |= rstsr2_flag;
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static bool protected(RX72NSysCtlState *s, const RegDesc *r)
{
    uint16_t prcr = lduw_be_p(&s->sys[A_PRCR]);

    return r && r->prc && !(prcr & r->prc);
}

static uint64_t sys_read(void *opaque, hwaddr addr, unsigned size)
{
    RX72NSysCtlState *s = opaque;

    if (addr == A_OSCOVFSR && size == 1) {
        return oscovfsr(s);
    }
    if (addr == A_SWRR) {
        return 0;
    }
    if (addr == A_RSTSR2) {
        return s->rstsr2;
    }
    if (addr == A_PRCR) {
        return lduw_be_p(&s->sys[A_PRCR]) & 0x0b;
    }
    return rd(s->sys, addr, size);
}

static void sys_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RX72NSysCtlState *s = opaque;
    const RegDesc *r = find_reg(sys_regs, ARRAY_SIZE(sys_regs), addr);

    if (addr == A_PRCR) {
        if (size != 2 || ((val >> 8) & 0xff) != PRCR_KEY) {
            qemu_log_mask(LOG_GUEST_ERROR, "rx72n-sysctl: PRCR written "
                          "without key\n");
            return;
        }
        stw_be_p(&s->sys[A_PRCR], val & 0x0b);
        return;
    }
    if (protected(s, r)) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx72n-sysctl: write to protected "
                      "register 0x%05" HWADDR_PRIx " ignored (PRCR=0x%04x)\n",
                      0x80000 + addr, lduw_be_p(&s->sys[A_PRCR]));
        return;
    }
    switch (addr) {
    case A_MDMONR:
    case A_MDMONR + 1:
    case A_OSCOVFSR:
        return;
    case A_SWRR:
        if (val == 0xa501) {
            qemu_log_mask(LOG_GUEST_ERROR, "rx72n-sysctl: software reset\n");
            rx72n_sysctl_reset_request(s, RX72N_RSTSR2_SWRF);
        }
        return;
    case A_RSTSR2:
        /* flags are cleared by writing 0 */
        s->rstsr2 &= val;
        return;
    }
    wr(s->sys, addr, size, val);
    if (r && r->clock) {
        update_clocks(s);
    }
    if (addr >= A_MSTPCRA && addr < A_MSTPCRD + 4) {
        mstp_notify(s);
    }
}

static uint64_t sysext_read(void *opaque, hwaddr addr, unsigned size)
{
    RX72NSysCtlState *s = opaque;

    if (addr == A_RSTSR0 && size == 1) {
        return s->rstsr0;
    }
    if (addr == A_RSTSR1 && size == 1) {
        return s->rstsr1;
    }
    return rd(s->sysext, addr, size);
}

static void sysext_write(void *opaque, hwaddr addr, uint64_t val,
                         unsigned size)
{
    RX72NSysCtlState *s = opaque;
    const RegDesc *r = find_reg(sysext_regs, ARRAY_SIZE(sysext_regs), addr);

    if (protected(s, r)) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx72n-sysctl: write to protected "
                      "register 0x%05" HWADDR_PRIx " ignored\n",
                      0x8c280 + addr);
        return;
    }
    if (addr == A_RSTSR0 && size == 1) {
        s->rstsr0 &= val;   /* write 0 to clear */
        return;
    }
    if (addr == A_RSTSR1 && size == 1) {
        s->rstsr1 = val & 1;    /* CWSF: written by software */
        return;
    }
    wr(s->sysext, addr, size, val);
}

#define STORE_OPS(name, field)                                              \
    static uint64_t name##_read(void *opaque, hwaddr addr, unsigned size)   \
    {                                                                       \
        RX72NSysCtlState *s = opaque;                                       \
        return rd(s->field, addr, size);                                    \
    }                                                                       \
    static void name##_write(void *opaque, hwaddr addr, uint64_t val,       \
                             unsigned size)                                 \
    {                                                                       \
        RX72NSysCtlState *s = opaque;                                       \
        wr(s->field, addr, size, val);                                      \
    }

STORE_OPS(bsc, bsc)
STORE_OPS(temps, temps)

static uint64_t flash_read(void *opaque, hwaddr addr, unsigned size)
{
    RX72NSysCtlState *s = opaque;
    return rd(s->flash, addr, size);
}

static void flash_write(void *opaque, hwaddr addr, uint64_t val,
                        unsigned size)
{
    RX72NSysCtlState *s = opaque;

    if (addr == A_MEMWAIT) {
        const RegDesc r = { A_MEMWAIT, 4, PRCR_PRC0, 0 };
        if (protected(s, &r)) {
            qemu_log_mask(LOG_GUEST_ERROR, "rx72n-sysctl: MEMWAIT write "
                          "ignored (PRCR.PRC0=0)\n");
            return;
        }
    }
    wr(s->flash, addr, size, val);
}

static uint64_t rtc_read(void *opaque, hwaddr addr, unsigned size)
{
    RX72NSysCtlState *s = opaque;
    return rd(s->rtc, addr, size);
}

static void rtc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RX72NSysCtlState *s = opaque;

    if (addr == A_RCR2 && size == 1) {
        /* RESET and ADJ30 complete immediately */
        val &= ~0x06;
    }
    wr(s->rtc, addr, size, val);
}

#define MMIO_OPS(name)                                  \
    static const MemoryRegionOps name##_ops = {         \
        .read = name##_read,                            \
        .write = name##_write,                          \
        .endianness = DEVICE_LITTLE_ENDIAN,             \
        .impl = { .min_access_size = 1,                 \
                  .max_access_size = 4 },               \
        .valid = { .min_access_size = 1,                \
                   .max_access_size = 4 },              \
    }

MMIO_OPS(sys);
MMIO_OPS(sysext);
MMIO_OPS(flash);
MMIO_OPS(bsc);
MMIO_OPS(rtc);
MMIO_OPS(temps);

static void sysctl_reset_hold(Object *obj, ResetType type)
{
    RX72NSysCtlState *s = RX72N_SYSCTL(obj);

    memset(s->sys, 0, sizeof(s->sys));
    memset(s->sysext, 0, sizeof(s->sysext));
    memset(s->flash, 0, sizeof(s->flash));
    memset(s->bsc, 0, sizeof(s->bsc));
    memset(s->rtc, 0, sizeof(s->rtc));
    memset(s->temps, 0, sizeof(s->temps));
    load_reset(s->sys, sys_regs, ARRAY_SIZE(sys_regs));
    load_reset(s->sysext, sysext_regs, ARRAY_SIZE(sysext_regs));
    /* RTC: RCR2 CNTMD/HR24 undefined, use calendar 24h */
    s->rtc[A_RCR2] = 0x40;

    if (s->cold) {
        /* power-on reset */
        s->rstsr0 = 0x01;   /* PORF */
        s->rstsr1 = 0x00;   /* cold start */
        s->rstsr2 = 0x00;
        s->cold = false;
    }
}

static void sysctl_reset_exit(Object *obj, ResetType type)
{
    update_clocks(RX72N_SYSCTL(obj));
    mstp_notify(RX72N_SYSCTL(obj));
}

static void sysctl_init(Object *obj)
{
    RX72NSysCtlState *s = RX72N_SYSCTL(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    static const struct {
        const MemoryRegionOps *ops;
        const char *name;
        uint64_t size;
    } regions[RX72N_SYSCTL_NR_MMIO] = {
        [RX72N_SYSCTL_MMIO_SYSTEM] = { &sys_ops, "rx72n-system", 0x400 },
        [RX72N_SYSCTL_MMIO_FLASH] = { &flash_ops, "rx72n-flash-ctl", 0x100 },
        [RX72N_SYSCTL_MMIO_BSC] = { &bsc_ops, "rx72n-bsc", 0x20 },
        [RX72N_SYSCTL_MMIO_SYSEXT] = { &sysext_ops, "rx72n-system-ext",
                                       0x80 },
        [RX72N_SYSCTL_MMIO_RTC] = { &rtc_ops, "rx72n-rtc", 0x80 },
        [RX72N_SYSCTL_MMIO_TEMPS] = { &temps_ops, "rx72n-temps", 0x10 },
    };
    int i;

    for (i = 0; i < RX72N_SYSCTL_NR_MMIO; i++) {
        memory_region_init_io(&s->mmio[i], obj, regions[i].ops, s,
                              regions[i].name, regions[i].size);
        sysbus_init_mmio(sbd, &s->mmio[i]);
    }
    s->iclk = qdev_init_clock_out(DEVICE(obj), "iclk");
    s->fclk = qdev_init_clock_out(DEVICE(obj), "fclk");
    s->bclk = qdev_init_clock_out(DEVICE(obj), "bclk");
    s->pclka = qdev_init_clock_out(DEVICE(obj), "pclka");
    s->pclkb = qdev_init_clock_out(DEVICE(obj), "pclkb");
    s->pclkc = qdev_init_clock_out(DEVICE(obj), "pclkc");
    s->pclkd = qdev_init_clock_out(DEVICE(obj), "pclkd");
    s->cold = true;
}

static int sysctl_post_load(void *opaque, int version_id)
{
    update_clocks(opaque);
    mstp_notify(opaque);
    return 0;
}

static const VMStateDescription vmstate_rx72n_sysctl = {
    .name = "rx72n-sysctl",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = sysctl_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(sys, RX72NSysCtlState, 0x400),
        VMSTATE_UINT8_ARRAY(flash, RX72NSysCtlState, 0x100),
        VMSTATE_UINT8_ARRAY(bsc, RX72NSysCtlState, 0x20),
        VMSTATE_UINT8_ARRAY(sysext, RX72NSysCtlState, 0x80),
        VMSTATE_UINT8_ARRAY(rtc, RX72NSysCtlState, 0x80),
        VMSTATE_UINT8_ARRAY(temps, RX72NSysCtlState, 0x10),
        VMSTATE_UINT8(rstsr0, RX72NSysCtlState),
        VMSTATE_UINT8(rstsr1, RX72NSysCtlState),
        VMSTATE_UINT8(rstsr2, RX72NSysCtlState),
        VMSTATE_BOOL(cold, RX72NSysCtlState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sysctl_properties[] = {
    DEFINE_PROP_UINT32("xtal-frequency-hz", RX72NSysCtlState, xtal_hz,
                       16000000),
};

static void sysctl_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "RX72N system control";
    dc->vmsd = &vmstate_rx72n_sysctl;
    rc->phases.hold = sysctl_reset_hold;
    rc->phases.exit = sysctl_reset_exit;
    device_class_set_props(dc, sysctl_properties);
}

static const TypeInfo sysctl_info = {
    .name = TYPE_RX72N_SYSCTL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RX72NSysCtlState),
    .instance_init = sysctl_init,
    .class_init = sysctl_class_init,
};

static void sysctl_register_types(void)
{
    type_register_static(&sysctl_info);
}

type_init(sysctl_register_types)
