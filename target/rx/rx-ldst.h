/*
 * RX data accesses from helpers, following the data endianness
 * selected at reset (OFSM.MDE / -M rx72n,endian=...).
 *
 * Instruction fetch and instruction-embedded immediates are always
 * little endian; only data accesses are affected.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RX_LDST_H
#define RX_LDST_H

#include "accel/tcg/cpu-ldst.h"

static inline uint32_t rx_lduw_data_ra(CPURXState *env, abi_ptr a,
                                       uintptr_t ra)
{
    return env->big_endian ? cpu_lduw_be_data_ra(env, a, ra)
                           : cpu_lduw_le_data_ra(env, a, ra);
}

static inline uint32_t rx_ldl_data_ra(CPURXState *env, abi_ptr a,
                                      uintptr_t ra)
{
    return env->big_endian ? cpu_ldl_be_data_ra(env, a, ra)
                           : cpu_ldl_le_data_ra(env, a, ra);
}

static inline void rx_stw_data_ra(CPURXState *env, abi_ptr a, uint32_t v,
                                  uintptr_t ra)
{
    if (env->big_endian) {
        cpu_stw_be_data_ra(env, a, v, ra);
    } else {
        cpu_stw_le_data_ra(env, a, v, ra);
    }
}

static inline void rx_stl_data_ra(CPURXState *env, abi_ptr a, uint32_t v,
                                  uintptr_t ra)
{
    if (env->big_endian) {
        cpu_stl_be_data_ra(env, a, v, ra);
    } else {
        cpu_stl_le_data_ra(env, a, v, ra);
    }
}

#endif
