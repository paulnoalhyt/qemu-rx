/*
 * Renesas 16bit Compare-match timer
 *
 * Datasheet: RX62N Group, RX621 Group User's Manual: Hardware
 *            (Rev.1.40 R01UH0033EJ0140)
 *
 * Copyright (c) 2019 Yoshinori Sato
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along with
 * this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/registerfields.h"
#include "hw/core/qdev-properties.h"
#include "hw/timer/renesas_cmt.h"
#include "hw/core/qdev-clock.h"
#include "qemu/host-utils.h"
#include "migration/vmstate.h"

/*
 *  +0 CMSTR - common control
 *  +2 CMCR  - ch0
 *  +4 CMCNT - ch0
 *  +6 CMCOR - ch0
 *  +8 CMCR  - ch1
 * +10 CMCNT - ch1
 * +12 CMCOR - ch1
 * If we think that the address of CH 0 has an offset of +2,
 * we can treat it with the same address as CH 1, so define it like that.
 */
REG16(CMSTR, 0)
  FIELD(CMSTR, STR0, 0, 1)
  FIELD(CMSTR, STR1, 1, 1)
  FIELD(CMSTR, STR,  0, 2)
REG16(CMCR, 0)
  FIELD(CMCR, CKS,  0, 2)
  FIELD(CMCR, CMIE, 6, 1)
REG16(CMCNT, 2)
REG16(CMCOR, 4)

/*
 * CMT: two 16-bit channels per unit.  CMCNT counts up at PCLK / (8, 32,
 * 128, 512); when it matches CMCOR it is cleared to 0 on the next count
 * and a compare match interrupt (CMI) is requested.  The period is
 * therefore (CMCOR + 1) counts.
 */

static uint64_t cmt_divider(RCMTState *cmt, int ch)
{
    return 1ULL << (3 + FIELD_EX16(cmt->cmcr[ch], CMCR, CKS) * 2);
}

static bool cmt_running(RCMTState *cmt, int ch)
{
    return cmt->cmstr & (1 << ch);
}

/* nanoseconds for n counts */
static uint64_t cmt_counts_to_ns(RCMTState *cmt, int ch, uint64_t n)
{
    uint64_t ticks = n * cmt_divider(cmt, ch);

    if (cmt->pclk && clock_has_source(cmt->pclk) && clock_get(cmt->pclk)) {
        return clock_ticks_to_ns(cmt->pclk, ticks);
    }
    if (cmt->input_freq == 0) {
        return 0;
    }
    return muldiv64(ticks, NANOSECONDS_PER_SECOND, cmt->input_freq);
}

/* number of whole counts elapsed in ns */
static uint64_t cmt_ns_to_counts(RCMTState *cmt, int ch, uint64_t ns)
{
    uint64_t one = cmt_counts_to_ns(cmt, ch, 1 << 16);

    if (one == 0) {
        return 0;
    }
    /* use the time of 65536 counts to keep precision */
    return muldiv64(ns, 1 << 16, one);
}

static bool cmt_clock_valid(RCMTState *cmt)
{
    if (cmt->pclk && clock_has_source(cmt->pclk)) {
        return clock_get(cmt->pclk) != 0;
    }
    return cmt->input_freq != 0;
}

/* bring cmcnt up to date, handling wrap around at CMCOR */
static void cmt_sync(RCMTState *cmt, int ch)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t counts, period, pos;

    if (!cmt_running(cmt, ch) || !cmt_clock_valid(cmt)) {
        cmt->tick[ch] = now;
        return;
    }
    counts = cmt_ns_to_counts(cmt, ch, now - cmt->tick[ch]);
    if (counts == 0) {
        return;
    }
    period = (uint64_t)cmt->cmcor[ch] + 1;
    if (cmt->cmcnt[ch] > cmt->cmcor[ch]) {
        /* counting up to 0xffff, then wraps to 0 */
        uint64_t to_wrap = 0x10000 - cmt->cmcnt[ch];
        if (counts < to_wrap) {
            pos = cmt->cmcnt[ch] + counts;
        } else {
            pos = (counts - to_wrap) % period;
        }
    } else {
        pos = (cmt->cmcnt[ch] + counts) % period;
    }
    cmt->cmcnt[ch] = pos;
    cmt->tick[ch] += cmt_counts_to_ns(cmt, ch, counts);
}

static void update_events(RCMTState *cmt, int ch)
{
    uint64_t remain;

    if (!cmt_running(cmt, ch) || !cmt_clock_valid(cmt)) {
        timer_del(&cmt->timer[ch]);
        return;
    }
    if (cmt->cmcnt[ch] <= cmt->cmcor[ch]) {
        remain = (uint64_t)cmt->cmcor[ch] - cmt->cmcnt[ch] + 1;
    } else {
        remain = 0x10000 - cmt->cmcnt[ch] + cmt->cmcor[ch] + 1;
    }
    cmt->next[ch] = cmt->tick[ch] + cmt_counts_to_ns(cmt, ch, remain);
    timer_mod(&cmt->timer[ch], cmt->next[ch]);
}

static uint64_t cmt_read(void *opaque, hwaddr offset, unsigned size)
{
    RCMTState *cmt = opaque;
    int ch = offset / 0x08;

    if (offset == A_CMSTR) {
        return FIELD_EX16(cmt->cmstr, CMSTR, STR);
    }
    offset &= 0x07;
    if (ch == 0) {
        offset -= 0x02;
    }
    switch (offset) {
    case A_CMCR:
        return cmt->cmcr[ch];
    case A_CMCNT:
        cmt_sync(cmt, ch);
        return cmt->cmcnt[ch];
    case A_CMCOR:
        return cmt->cmcor[ch];
    }
    qemu_log_mask(LOG_UNIMP, "renesas_cmt: Register 0x%" HWADDR_PRIX " "
                             "not implemented\n",
                  offset);
    return 0;
}

static void cmt_write(void *opaque, hwaddr offset, uint64_t val, unsigned size)
{
    RCMTState *cmt = opaque;
    int ch = offset / 0x08;

    if (offset == A_CMSTR) {
        int i;
        for (i = 0; i < CMT_CH; i++) {
            cmt_sync(cmt, i);
        }
        cmt->cmstr = FIELD_EX16(val, CMSTR, STR);
        for (i = 0; i < CMT_CH; i++) {
            cmt->tick[i] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            update_events(cmt, i);
        }
        return;
    }
    offset &= 0x07;
    if (ch == 0) {
        offset -= 0x02;
    }
    cmt_sync(cmt, ch);
    switch (offset) {
    case A_CMCR:
        cmt->cmcr[ch] = val & (R_CMCR_CKS_MASK | R_CMCR_CMIE_MASK | 0x80);
        break;
    case A_CMCNT:
        cmt->cmcnt[ch] = val;
        break;
    case A_CMCOR:
        cmt->cmcor[ch] = val;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "renesas_cmt: Register 0x%" HWADDR_PRIX " "
                                 "not implemented\n",
                      offset);
        return;
    }
    cmt->tick[ch] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    update_events(cmt, ch);
}

static const MemoryRegionOps cmt_ops = {
    .write = cmt_write,
    .read  = cmt_read,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 2,
        .max_access_size = 2,
    },
    .valid = {
        .min_access_size = 2,
        .max_access_size = 2,
    },
};

static void timer_events(RCMTState *cmt, int ch)
{
    /* compare match: counter wrapped to 0 at the timer deadline */
    cmt->cmcnt[ch] = 0;
    cmt->tick[ch] = cmt->next[ch];
    update_events(cmt, ch);
    if (FIELD_EX16(cmt->cmcr[ch], CMCR, CMIE)) {
        qemu_irq_pulse(cmt->cmi[ch]);
    }
}

static void timer_event0(void *opaque)
{
    RCMTState *cmt = opaque;

    timer_events(cmt, 0);
}

static void timer_event1(void *opaque)
{
    RCMTState *cmt = opaque;

    timer_events(cmt, 1);
}

static void rcmt_clock_update(void *opaque, ClockEvent event)
{
    RCMTState *cmt = opaque;
    int i;

    if (event == ClockPreUpdate) {
        for (i = 0; i < CMT_CH; i++) {
            cmt_sync(cmt, i);
        }
    } else {
        for (i = 0; i < CMT_CH; i++) {
            cmt->tick[i] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            update_events(cmt, i);
        }
    }
}

static void rcmt_reset(DeviceState *dev)
{
    RCMTState *cmt = RCMT(dev);
    cmt->cmstr = 0;
    cmt->cmcr[0] = cmt->cmcr[1] = 0;
    cmt->cmcnt[0] = cmt->cmcnt[1] = 0;
    cmt->cmcor[0] = cmt->cmcor[1] = 0xffff;
    timer_del(&cmt->timer[0]);
    timer_del(&cmt->timer[1]);
}

static void rcmt_init(Object *obj)
{
    SysBusDevice *d = SYS_BUS_DEVICE(obj);
    RCMTState *cmt = RCMT(obj);
    int i;

    memory_region_init_io(&cmt->memory, OBJECT(cmt), &cmt_ops,
                          cmt, "renesas-cmt", 0x10);
    sysbus_init_mmio(d, &cmt->memory);

    for (i = 0; i < ARRAY_SIZE(cmt->cmi); i++) {
        sysbus_init_irq(d, &cmt->cmi[i]);
    }
    timer_init_ns(&cmt->timer[0], QEMU_CLOCK_VIRTUAL, timer_event0, cmt);
    timer_init_ns(&cmt->timer[1], QEMU_CLOCK_VIRTUAL, timer_event1, cmt);
    cmt->pclk = qdev_init_clock_in(DEVICE(obj), "pclk", rcmt_clock_update,
                                   cmt, ClockPreUpdate | ClockUpdate);
}

static const VMStateDescription vmstate_rcmt = {
    .name = "rx-cmt",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(cmstr, RCMTState),
        VMSTATE_UINT16_ARRAY(cmcr, RCMTState, CMT_CH),
        VMSTATE_UINT16_ARRAY(cmcnt, RCMTState, CMT_CH),
        VMSTATE_UINT16_ARRAY(cmcor, RCMTState, CMT_CH),
        VMSTATE_INT64_ARRAY(tick, RCMTState, CMT_CH),
        VMSTATE_INT64_ARRAY(next, RCMTState, CMT_CH),
        VMSTATE_TIMER_ARRAY(timer, RCMTState, CMT_CH),
        VMSTATE_CLOCK(pclk, RCMTState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property rcmt_properties[] = {
    DEFINE_PROP_UINT64("input-freq", RCMTState, input_freq, 0),
};

static void rcmt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->vmsd = &vmstate_rcmt;
    device_class_set_legacy_reset(dc, rcmt_reset);
    device_class_set_props(dc, rcmt_properties);
}

static const TypeInfo rcmt_info = {
    .name = TYPE_RENESAS_CMT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCMTState),
    .instance_init = rcmt_init,
    .class_init = rcmt_class_init,
};

static void rcmt_register_types(void)
{
    type_register_static(&rcmt_info);
}

type_init(rcmt_register_types)
