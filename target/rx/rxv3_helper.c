/*
 * RX RXv2/RXv3 instruction helpers
 *
 * - 72-bit accumulators A0/A1 (DSP instructions)
 * - single precision extensions (FSQRT, FTOU, UTOF)
 * - MOVLI/MOVCO
 * - register save banks (SAVE/RSTR)
 * - double precision FPU (DFPU)
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "cpu.h"
#include "exec/helper-proto.h"
#include "accel/tcg/cpu-ldst.h"
#include "rx-ldst.h"
#include "fpu/softfloat.h"

/*
 * Accumulators: 72 bits, kept as bits 63:0 in acc[] and 71:64 in accg[].
 * Arithmetic is done on a sign-extended 128-bit value.
 */
typedef __int128 acc_t;

static acc_t acc_get(CPURXState *env, int a)
{
    return (acc_t)((unsigned __int128)(uint64_t)(int64_t)(int8_t)env->accg[a]
                   << 64) | env->acc[a];
}

static void acc_set(CPURXState *env, int a, acc_t v)
{
    env->acc[a] = (uint64_t)v;
    env->accg[a] = (uint8_t)(v >> 64);
}

/* sign extend from 72 bits */
static acc_t acc_sext72(acc_t v)
{
    return (acc_t)((unsigned __int128)v << 56) >> 56;
}

void helper_dspmul(CPURXState *env, uint32_t desc, uint32_t rs, uint32_t rs2)
{
    int a = desc & 1;
    int op = (desc >> 1) & 7;
    bool sub = desc & 0x10;
    acc_t prod;

    switch (op & 3) {
    case 0: /* hi * hi */
        prod = (acc_t)((int64_t)(int16_t)(rs >> 16) *
                       (int16_t)(rs2 >> 16)) << 16;
        break;
    case 1: /* lo * lo */
        prod = (acc_t)((int64_t)(int16_t)rs * (int16_t)rs2) << 16;
        break;
    case 2: /* lo * hi */
        prod = (acc_t)((int64_t)(int16_t)rs * (int16_t)(rs2 >> 16)) << 16;
        break;
    default: /* 32 x 32 */
        prod = (acc_t)((int64_t)(int32_t)rs * (int32_t)rs2);
        break;
    }
    if (op >= 4) {
        acc_t cur = acc_get(env, a);
        prod = sub ? cur - prod : cur + prod;
    }
    acc_set(env, a, acc_sext72(prod));
}

uint32_t helper_mvfac(CPURXState *env, uint32_t desc)
{
    int a = desc & 1;
    int op = (desc >> 1) & 3;
    int imm = (desc >> 3) & 3;
    acc_t v = acc_sext72(acc_get(env, a) << imm);

    switch (op) {
    case 0: /* MVFACHI */
        return (uint32_t)(v >> 32);
    case 1: /* MVFACLO */
        return (uint32_t)v;
    case 2: /* MVFACMI */
        return (uint32_t)(v >> 16);
    default: /* MVFACGU: sign extended guard bits */
        return (uint32_t)(int32_t)(int8_t)(v >> 64);
    }
}

void helper_mvtac(CPURXState *env, uint32_t desc, uint32_t val)
{
    int a = desc & 1;
    int op = (desc >> 1) & 3;

    switch (op) {
    case 0:
        /*
         * MVTACHI: Adest = (Adest & FF00000000FFFFFFFFh) |
         *                  ((signed 72bit) src << 32)
         * i.e. the sign extension is ORed into the guard bits.
         */
        env->acc[a] = deposit64(env->acc[a], 32, 32, val);
        if (val & 0x80000000) {
            env->accg[a] = 0xff;
        }
        break;
    case 1: /* MVTACLO */
        env->acc[a] = deposit64(env->acc[a], 0, 32, val);
        break;
    default: /* MVTACGU */
        env->accg[a] = val & 0xff;
        break;
    }
}

void helper_racx(CPURXState *env, uint32_t desc)
{
    int a = desc & 1;
    bool round_down = desc & 2;
    bool lng = desc & 4;
    int imm = (desc >> 3) & 3;
    acc_t v = acc_sext72(acc_get(env, a) << imm);
    acc_t max, min;

    if (!round_down) {
        v += 0x80000000LL;
    }
    if (lng) {
        max = (acc_t)0x7fffffffLL << 32;
        min = -((acc_t)0x80000000LL << 32);
    } else {
        max = (acc_t)0x7fffLL << 32;
        min = -((acc_t)0x8000LL << 32);
    }
    if (v > max) {
        v = max;
    } else if (v < min) {
        v = min;
    } else {
        v &= ~(acc_t)0xffffffffLL;
    }
    acc_set(env, a, v);
}

/* single precision extensions */
float32 helper_fsqrt(CPURXState *env, float32 t0)
{
    float32 ret = float32_sqrt(t0, &env->fp_status);
    rx_update_fpsw(env, ret, GETPC());
    return ret;
}

uint32_t helper_ftou(CPURXState *env, float32 t0)
{
    uint32_t ret = float32_to_uint32_round_to_zero(t0, &env->fp_status);
    rx_update_fpsw(env, ret, GETPC());
    return ret;
}

float32 helper_utof(CPURXState *env, uint32_t t0)
{
    float32 ret = uint32_to_float32(t0, &env->fp_status);
    rx_update_fpsw(env, ret, GETPC());
    return ret;
}

/* MOVCO: returns the new value of rs (0 = success, 1 = failure) */
uint32_t helper_movco(CPURXState *env, uint32_t addr, uint32_t val)
{
    if (env->lock_flag) {
        env->lock_flag = 0;
        rx_stl_data_ra(env, addr, val, GETPC());
        return 0;
    }
    return 1;
}

/* register save banks */
void helper_save(CPURXState *env, uint32_t bank)
{
    int i;

    if (bank >= RX_NUM_BANKS) {
        qemu_log_mask(LOG_GUEST_ERROR, "SAVE: bank %u out of range\n", bank);
        return;
    }
    for (i = 1; i < 16; i++) {
        env->bank[bank].regs[i] = env->regs[i];
    }
    env->bank[bank].usp = env->psw_u ? env->regs[0] : env->usp;
    env->bank[bank].fpsw = env->fpsw;
    for (i = 0; i < 2; i++) {
        env->bank[bank].acc[i] = env->acc[i];
        env->bank[bank].accg[i] = env->accg[i];
    }
}

void helper_rstr(CPURXState *env, uint32_t bank)
{
    int i;

    if (bank >= RX_NUM_BANKS) {
        qemu_log_mask(LOG_GUEST_ERROR, "RSTR: bank %u out of range\n", bank);
        return;
    }
    for (i = 1; i < 16; i++) {
        env->regs[i] = env->bank[bank].regs[i];
    }
    if (env->psw_u) {
        env->regs[0] = env->bank[bank].usp;
    } else {
        env->usp = env->bank[bank].usp;
    }
    helper_set_fpsw(env, env->bank[bank].fpsw);
    env->fpsw = env->bank[bank].fpsw;
    for (i = 0; i < 2; i++) {
        env->acc[i] = env->bank[bank].acc[i];
        env->accg[i] = env->bank[bank].accg[i];
    }
}

/*
 * Double precision FPU.  DPSW uses the same layout as FPSW.
 */
#define SET_DPSW(b)                                             \
    do {                                                        \
        env->dpsw = FIELD_DP32(env->dpsw, FPSW, C ## b, 1);     \
        if (!FIELD_EX32(env->dpsw, FPSW, E ## b)) {             \
            env->dpsw = FIELD_DP32(env->dpsw, FPSW, F ## b, 1); \
        }                                                       \
    } while (0)

static void update_dpsw(CPURXState *env, uintptr_t retaddr)
{
    int xcpt, cause, enable;

    xcpt = get_float_exception_flags(&env->dfp_status);
    set_float_exception_flags(0, &env->dfp_status);
    env->dpsw = FIELD_DP32(env->dpsw, FPSW, CAUSE, 0);
    if (likely(!xcpt)) {
        return;
    }
    if (xcpt & float_flag_invalid) {
        SET_DPSW(V);
    }
    if (xcpt & float_flag_divbyzero) {
        SET_DPSW(Z);
    }
    if (xcpt & float_flag_overflow) {
        SET_DPSW(O);
    }
    if (xcpt & float_flag_underflow) {
        SET_DPSW(U);
    }
    if (xcpt & float_flag_inexact) {
        SET_DPSW(X);
    }
    if (FIELD_EX32(env->dpsw, FPSW, FLAGS) != 0) {
        env->dpsw = FIELD_DP32(env->dpsw, FPSW, FS, 1);
    }
    cause = FIELD_EX32(env->dpsw, FPSW, CAUSE);
    enable = FIELD_EX32(env->dpsw, FPSW, ENABLE);
    if (cause & enable) {
        env->decnt = 1;
        env->depc = env->pc;
        rx_raise_exception(env, 25, retaddr);
    }
}

void rx_set_dpsw(CPURXState *env, uint32_t val)
{
    static const int roundmode[] = {
        float_round_nearest_even,
        float_round_to_zero,
        float_round_up,
        float_round_down,
    };
    uint32_t dpsw = val & 0x7c007dff;

    dpsw = FIELD_DP32(dpsw, FPSW, FS, FIELD_EX32(dpsw, FPSW, FLAGS) != 0);
    env->dpsw = dpsw;
    set_float_rounding_mode(roundmode[FIELD_EX32(dpsw, FPSW, RM)],
                            &env->dfp_status);
    set_flush_to_zero(FIELD_EX32(dpsw, FPSW, DN), &env->dfp_status);
    set_flush_inputs_to_zero(FIELD_EX32(dpsw, FPSW, DN), &env->dfp_status);
}

uint32_t helper_mvfdc(CPURXState *env, uint32_t cr)
{
    switch (cr) {
    case 0:
        return env->dpsw;
    case 1:
        return env->dcmr;
    case 2:
        return env->decnt;
    default:
        return env->depc;
    }
}

void helper_mvtdc(CPURXState *env, uint32_t cr, uint32_t val)
{
    switch (cr) {
    case 0:
        rx_set_dpsw(env, val);
        break;
    case 1:
        env->dcmr = val & 1;
        break;
    case 2:
        env->decnt = val & 1;
        break;
    default:
        env->depc = val;
        break;
    }
}

/* itod / ftod / utod rs, drd */
void helper_dconv_from_reg(CPURXState *env, uint32_t desc, uint32_t val)
{
    int rd = desc >> 4;
    float64 r;

    switch (desc & 0xf) {
    case 0x9:   /* itod */
        r = int32_to_float64(val, &env->dfp_status);
        break;
    case 0xa:   /* ftod */
        r = float32_to_float64(val, &env->dfp_status);
        break;
    default:    /* utod */
        r = uint32_to_float64(val, &env->dfp_status);
        break;
    }
    update_dpsw(env, GETPC());
    env->dr[rd] = r;
}

static void set_drl(CPURXState *env, int rd, uint32_t v)
{
    env->dr[rd] = deposit64(env->dr[rd], 0, 32, v);
}

/* 76 90 [rs2 op] [rd rs] */
void helper_dfop(CPURXState *env, uint32_t insn)
{
    int rs2 = (insn >> 12) & 15;
    int op = (insn >> 8) & 15;
    int rd = (insn >> 4) & 15;
    int rs = insn & 15;
    float_status *st = &env->dfp_status;
    float64 a = env->dr[rs2], b = env->dr[rs];
    float64 r = 0;
    uintptr_t ra = GETPC();

    switch (op) {
    case 0x0:   /* dadd drs, drs2, drd: drd = drs2 + drs */
        r = float64_add(a, b, st);
        break;
    case 0x1:   /* dsub: drd = drs2 - drs */
        r = float64_sub(a, b, st);
        break;
    case 0x2:   /* dmul */
        r = float64_mul(a, b, st);
        break;
    case 0x5:   /* ddiv: drd = drs2 / drs */
        r = float64_div(a, b, st);
        break;
    case 0x8: { /* dcmpcm drs, drs2: compare drs2 with drs */
        FloatRelation rel = float64_compare_quiet(a, b, st);
        bool res = false;
        switch (rd) {
        case 1: /* un */
            /*
             * RXv3 manual: RES = isNaN(src) || isNaN(src2); MVFDR then
             * copies RES to Z.  GCC's rx.md (GNURX 14.2) assumes the
             * opposite for DCMPUN, which the compat option reproduces.
             */
            res = rel == float_relation_unordered;
            if (env->gnurx_dfpu_compat) {
                res = !res;
            }
            break;
        case 2: /* eq */
            res = rel == float_relation_equal;
            break;
        case 4: /* lt */
            res = rel == float_relation_less;
            break;
        case 6: /* le */
            res = rel == float_relation_less || rel == float_relation_equal;
            break;
        }
        if (rd != 1 && rel == float_relation_unordered) {
            /* ordered comparisons signal invalid on NaN */
            float_raise(float_flag_invalid, st);
        }
        update_dpsw(env, ra);
        env->dcmr = res;
        return;
    }
    case 0xc:   /* dmov/dabs/dneg drs, drd (source in rs2 slot) */
        switch (rs) {
        case 1:
            r = float64_abs(a);
            break;
        case 2:
            r = float64_chs(a);
            break;
        default:
            r = a;
            break;
        }
        env->dr[rd] = r;
        return;
    case 0xd:
        switch (rs) {
        case 0x0:   /* dsqrt */
            r = float64_sqrt(a, st);
            break;
        case 0x8:   /* dtoi */
            set_drl(env, rd, float64_to_int32_round_to_zero(a, st));
            update_dpsw(env, ra);
            return;
        case 0x9:   /* dtou */
            set_drl(env, rd, float64_to_uint32_round_to_zero(a, st));
            update_dpsw(env, ra);
            return;
        case 0xc:   /* dtof */
            set_drl(env, rd, float64_to_float32(a, st));
            update_dpsw(env, ra);
            return;
        case 0xd:   /* dround */
            set_drl(env, rd, float64_to_int32(a, st));
            update_dpsw(env, ra);
            return;
        }
        break;
    }
    update_dpsw(env, ra);
    env->dr[rd] = r;
}
