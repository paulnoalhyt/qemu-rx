/*
 * Renesas RX watchdog timers: IWDT (independent, IWDTCLK = 120 kHz) and
 * WDT (PCLKB), as found on the RX72N.
 *
 * - Register start mode: counting starts with the first refresh
 *   (0x00, 0xFF written to RR); CR / RCR can be written once before that.
 * - Auto start mode: selected by the OFS0 option setting word (passed in
 *   through the "ofs0" property), counting starts after reset.
 * - On underflow (or a refresh error) SR.UNDFF / REFEF is set and, depending
 *   on RCR.RSTIRQS, either a reset is requested (RSTSR2.IWDTRF / WDTRF) or
 *   the "nmi" / "irq" outputs are pulsed.
 * - The "enabled" property can be cleared to make the watchdog accept
 *   refreshes but never expire.
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/host-utils.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "hw/core/clock.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/rx72n_sysctl.h"
#include "hw/core/loader.h"
#include "system/address-spaces.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_RX_WDT "rx-wdt"
OBJECT_DECLARE_SIMPLE_TYPE(RXWDTState, RX_WDT)

#define A_RR        0x0
#define A_CR        0x2
#define A_SR        0x4
#define A_RCR       0x6
#define A_CSTPR     0x8

#define SR_UNDFF    0x4000
#define SR_REFEF    0x8000
#define RCR_RSTIRQS 0x80

#define IWDTCLK_HZ  120000

struct RXWDTState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    QEMUTimer timer;
    Clock *pclk;
    qemu_irq nmi;
    qemu_irq irq;
    RX72NSysCtlState *sysctl;

    /* properties */
    bool independent;   /* IWDT */
    bool enabled;
    uint32_t ofs0;
    uint64_t ofs0_addr;
    bool big_endian;    /* OFSM byte order */

    uint8_t rr_last;
    uint16_t cr, sr;
    uint8_t rcr, cstpr;
    bool running;
    bool cr_locked;
    int64_t start_ns;   /* time the counter was (re)loaded */
};

static uint32_t timeout_counts(RXWDTState *s)
{
    static const uint32_t tops[] = { 1024, 4096, 8192, 16384 };
    return tops[s->cr & 3];
}

static uint32_t clock_div(RXWDTState *s)
{
    unsigned cks = (s->cr >> 4) & 0xf;

    if (s->independent) {
        switch (cks) {
        case 0x0: return 1;
        case 0x2: return 16;
        case 0x3: return 32;
        case 0x4: return 64;
        case 0xf: return 128;
        case 0x5: return 256;
        default: return 1;
        }
    }
    switch (cks) {
    case 0x1: return 4;
    case 0x4: return 64;
    case 0xf: return 128;
    case 0x6: return 512;
    case 0x7: return 2048;
    case 0x8: return 8192;
    default: return 4;
    }
}

static uint64_t count_ns(RXWDTState *s, uint64_t counts)
{
    uint64_t hz;

    if (s->independent) {
        hz = IWDTCLK_HZ;
    } else {
        hz = clock_has_source(s->pclk) ? clock_get_hz(s->pclk) : 0;
        if (hz == 0) {
            hz = 60000000;
        }
    }
    return muldiv64(counts * clock_div(s), NANOSECONDS_PER_SECOND, hz);
}

static uint16_t counter(RXWDTState *s)
{
    uint64_t elapsed, per, n, top = timeout_counts(s) - 1;

    if (!s->running) {
        return top;
    }
    per = count_ns(s, 1);
    elapsed = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->start_ns;
    n = per ? elapsed / per : 0;
    return n >= top ? 0 : top - n;
}

static void wdt_reload(RXWDTState *s)
{
    s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (s->running && s->enabled) {
        timer_mod(&s->timer, s->start_ns + count_ns(s, timeout_counts(s)));
    } else {
        timer_del(&s->timer);
    }
}

static void wdt_expire(RXWDTState *s, uint16_t flag)
{
    s->sr |= flag;
    trace_rx_wdt_expire(s->independent, flag);
    if (s->rcr & RCR_RSTIRQS) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: timeout, resetting\n",
                      s->independent ? "iwdt" : "wdt");
        if (s->sysctl) {
            rx72n_sysctl_reset_request(s->sysctl, s->independent ?
                                       RX72N_RSTSR2_IWDTRF :
                                       RX72N_RSTSR2_WDTRF);
        }
        return;
    }
    qemu_irq_pulse(s->nmi);
    qemu_irq_pulse(s->irq);
    /* the counter stops after an underflow in interrupt mode */
    s->running = false;
    timer_del(&s->timer);
}

static void wdt_timer_cb(void *opaque)
{
    wdt_expire(opaque, SR_UNDFF);
}

static uint64_t wdt_read(void *opaque, hwaddr addr, unsigned size)
{
    RXWDTState *s = opaque;

    if (size == 1 && addr >= A_CR && addr < A_RCR) {
        /* 16-bit CR / SR: big endian byte addresses */
        uint64_t v = wdt_read(opaque, addr & ~1, 2);
        return (addr & 1) ? (v & 0xff) : (v >> 8);
    }

    switch (addr) {
    case A_RR:
        return 0xff;
    case A_CR:
        return s->cr;
    case A_SR:
        return (s->sr & (SR_UNDFF | SR_REFEF)) | (counter(s) & 0x3fff);
    case A_RCR:
        return s->rcr;
    case A_CSTPR:
        return s->independent ? s->cstpr : 0;
    default:
        return 0;
    }
}

static void wdt_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RXWDTState *s = opaque;

    if (size == 1 && addr >= A_CR && addr < A_RCR) {
        uint64_t v = wdt_read(opaque, addr & ~1, 2);
        v = (addr & 1) ? ((v & 0xff00) | val) : ((v & 0x00ff) | (val << 8));
        if ((addr & ~1) == A_SR) {
            /* only the flags are writable; keep the others at 1 */
            v |= ~(uint64_t)0xc000 & 0xffff;
        }
        wdt_write(opaque, addr & ~1, v, 2);
        return;
    }

    switch (addr) {
    case A_RR:
        if (s->rr_last == 0x00 && val == 0xff) {
            trace_rx_wdt_refresh(s->independent);
            s->cr_locked = true;
            s->running = true;
            wdt_reload(s);
        }
        s->rr_last = val;
        break;
    case A_CR:
        if (s->cr_locked) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: CR is write-once\n",
                          s->independent ? "iwdt" : "wdt");
            break;
        }
        s->cr = val & 0x33f3;
        break;
    case A_SR:
        /* flags are cleared by writing 0 */
        s->sr &= val | ~(SR_UNDFF | SR_REFEF);
        break;
    case A_RCR:
        if (!s->cr_locked) {
            s->rcr = val & RCR_RSTIRQS;
        }
        break;
    case A_CSTPR:
        if (s->independent && !s->cr_locked) {
            s->cstpr = val & 0x80;
        }
        break;
    }
}

static const MemoryRegionOps wdt_ops = {
    .read = wdt_read,
    .write = wdt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 2 },
    .valid = { .min_access_size = 1, .max_access_size = 2 },
};

static void wdt_reset_hold(Object *obj, ResetType type)
{
    RXWDTState *s = RX_WDT(obj);
    uint32_t ofs0 = s->ofs0;

    if (s->ofs0_addr && ofs0 == 0xffffffff) {
        /*
         * option setting memory as loaded into the flash image, unless the
         * "ofs0" property overrides it
         */
        uint8_t *p = rom_ptr(s->ofs0_addr, 4);
        /* OFSM words are stored in the firmware's data endianness */
        if (p) {
            ofs0 = s->big_endian ? ldl_be_p(p) : ldl_le_p(p);
        } else if (s->big_endian) {
            ofs0 = address_space_ldl_be(&address_space_memory, s->ofs0_addr,
                                        MEMTXATTRS_UNSPECIFIED, NULL);
        } else {
            ofs0 = address_space_ldl_le(&address_space_memory, s->ofs0_addr,
                                        MEMTXATTRS_UNSPECIFIED, NULL);
        }
    }

    s->rr_last = 0xff;
    s->sr = 0;
    s->running = false;
    s->cr_locked = false;
    s->cstpr = 0x80;
    if (s->independent) {
        s->cr = 0x33f3;
        s->rcr = 0;
        if (!(ofs0 & (1u << 1))) {
            /* IWDT auto start mode */
            s->cr = ((ofs0 >> 2) & 3) | (((ofs0 >> 4) & 0xf) << 4) |
                    (((ofs0 >> 8) & 3) << 8) | (((ofs0 >> 10) & 3) << 12);
            s->rcr = (ofs0 & (1u << 12)) ? RCR_RSTIRQS : 0;
            s->cstpr = (ofs0 & (1u << 14)) ? 0x80 : 0;
            s->running = s->cr_locked = true;
        }
    } else {
        s->cr = 0x33f3;
        s->rcr = 0;
        if (!(ofs0 & (1u << 17))) {
            /* WDT auto start mode */
            s->cr = ((ofs0 >> 18) & 3) | (((ofs0 >> 20) & 0xf) << 4) |
                    (((ofs0 >> 24) & 3) << 8) | (((ofs0 >> 26) & 3) << 12);
            s->rcr = (ofs0 & (1u << 28)) ? RCR_RSTIRQS : 0;
            s->running = s->cr_locked = true;
        }
    }
    timer_del(&s->timer);
}

static void wdt_reset_exit(Object *obj, ResetType type)
{
    RXWDTState *s = RX_WDT(obj);

    if (s->running) {
        wdt_reload(s);
    }
}

static void wdt_init(Object *obj)
{
    RXWDTState *s = RX_WDT(obj);

    memory_region_init_io(&s->mmio, obj, &wdt_ops, s, "rx-wdt", 0x10);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), &s->nmi, "nmi", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, "irq", 1);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, wdt_timer_cb, s);
    s->pclk = qdev_init_clock_in(DEVICE(obj), "pclk", NULL, NULL, 0);
}

static const VMStateDescription vmstate_rx_wdt = {
    .name = "rx-wdt",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(rr_last, RXWDTState),
        VMSTATE_UINT16(cr, RXWDTState),
        VMSTATE_UINT16(sr, RXWDTState),
        VMSTATE_UINT8(rcr, RXWDTState),
        VMSTATE_UINT8(cstpr, RXWDTState),
        VMSTATE_BOOL(running, RXWDTState),
        VMSTATE_BOOL(cr_locked, RXWDTState),
        VMSTATE_INT64(start_ns, RXWDTState),
        VMSTATE_TIMER(timer, RXWDTState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property wdt_properties[] = {
    DEFINE_PROP_BOOL("independent", RXWDTState, independent, false),
    DEFINE_PROP_BOOL("enabled", RXWDTState, enabled, true),
    DEFINE_PROP_UINT32("ofs0", RXWDTState, ofs0, 0xffffffff),
    DEFINE_PROP_UINT64("ofs0-addr", RXWDTState, ofs0_addr, 0),
    DEFINE_PROP_BOOL("big-endian", RXWDTState, big_endian, false),
    DEFINE_PROP_LINK("sysctl", RXWDTState, sysctl, TYPE_RX72N_SYSCTL,
                     RX72NSysCtlState *),
};

static void wdt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Renesas RX watchdog timer (IWDT / WDT)";
    dc->vmsd = &vmstate_rx_wdt;
    rc->phases.hold = wdt_reset_hold;
    rc->phases.exit = wdt_reset_exit;
    device_class_set_props(dc, wdt_properties);
}

static const TypeInfo wdt_info = {
    .name = TYPE_RX_WDT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RXWDTState),
    .instance_init = wdt_init,
    .class_init = wdt_class_init,
};

static void wdt_register_types(void)
{
    type_register_static(&wdt_info);
}

type_init(wdt_register_types)
