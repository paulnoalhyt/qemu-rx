/*
 * RX gdb server stub
 *
 * Copyright (c) 2019 Yoshinori Sato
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
#include "cpu.h"
#include "gdbstub/helpers.h"
#include "exec/gdbstub.h"

/*
 * rx-elf-gdb takes its byte order from the ELF, so register packets
 * follow the data endianness selected at reset.
 */
static int rx_gdb_put32(CPURXState *env, GByteArray *buf, uint32_t val)
{
    return gdb_get_reg32(buf, env->big_endian ? bswap32(val) : val);
}

static int rx_gdb_put64(CPURXState *env, GByteArray *buf, uint64_t val)
{
    return gdb_get_reg64(buf, env->big_endian ? bswap64(val) : val);
}

static uint32_t rx_gdb_ld32(CPURXState *env, const uint8_t *p)
{
    return env->big_endian ? ldl_be_p(p) : ldl_le_p(p);
}

static uint64_t rx_gdb_ld64(CPURXState *env, const uint8_t *p)
{
    return env->big_endian ? ldq_be_p(p) : ldq_le_p(p);
}

int rx_cpu_gdb_read_register(CPUState *cs, GByteArray *mem_buf, int n)
{
    CPURXState *env = cpu_env(cs);

    switch (n) {
    case 0 ... 15:
        return rx_gdb_put32(env, mem_buf, env->regs[n]);
    case 16:
        return rx_gdb_put32(env, mem_buf, (env->psw_u) ? env->regs[0] : env->usp);
    case 17:
        return rx_gdb_put32(env, mem_buf, (!env->psw_u) ? env->regs[0] : env->isp);
    case 18:
        return rx_gdb_put32(env, mem_buf, rx_cpu_pack_psw(env));
    case 19:
        return rx_gdb_put32(env, mem_buf, env->pc);
    case 20:
        return rx_gdb_put32(env, mem_buf, env->intb);
    case 21:
        return rx_gdb_put32(env, mem_buf, env->bpsw);
    case 22:
        return rx_gdb_put32(env, mem_buf, env->bpc);
    case 23:
        return rx_gdb_put32(env, mem_buf, env->fintv);
    case 24:
        return rx_gdb_put32(env, mem_buf, env->fpsw);
    case 25:
        return rx_gdb_put64(env, mem_buf, env->acc[0]);
    }
    return 0;
}

/* org.qemu.gdb.rx.v3 */
static int rx_v3_gdb_get_reg(CPUState *cs, GByteArray *mem_buf, int n)
{
    CPURXState *env = cpu_env(cs);

    switch (n) {
    case 0:
        return rx_gdb_put64(env, mem_buf, env->acc[0]);
    case 1:
        return rx_gdb_put32(env, mem_buf, (int32_t)(int8_t)env->accg[0]);
    case 2:
        return rx_gdb_put64(env, mem_buf, env->acc[1]);
    case 3:
        return rx_gdb_put32(env, mem_buf, (int32_t)(int8_t)env->accg[1]);
    case 4:
        return rx_gdb_put32(env, mem_buf, env->extb);
    case 5 ... 20:
        return rx_gdb_put64(env, mem_buf, env->dr[n - 5]);
    case 21:
        return rx_gdb_put32(env, mem_buf, env->dpsw);
    case 22:
        return rx_gdb_put32(env, mem_buf, env->dcmr);
    case 23:
        return rx_gdb_put32(env, mem_buf, env->decnt);
    case 24:
        return rx_gdb_put32(env, mem_buf, env->depc);
    }
    return 0;
}

static int rx_v3_gdb_set_reg(CPUState *cs, uint8_t *mem_buf, int n)
{
    CPURXState *env = cpu_env(cs);

    switch (n) {
    case 0:
        env->acc[0] = rx_gdb_ld64(env, mem_buf);
        return 8;
    case 1:
        env->accg[0] = rx_gdb_ld32(env, mem_buf) & 0xff;
        return 4;
    case 2:
        env->acc[1] = rx_gdb_ld64(env, mem_buf);
        return 8;
    case 3:
        env->accg[1] = rx_gdb_ld32(env, mem_buf) & 0xff;
        return 4;
    case 4:
        env->extb = rx_gdb_ld32(env, mem_buf);
        return 4;
    case 5 ... 20:
        env->dr[n - 5] = rx_gdb_ld64(env, mem_buf);
        return 8;
    case 21:
        rx_set_dpsw(env, rx_gdb_ld32(env, mem_buf));
        return 4;
    case 22:
        env->dcmr = rx_gdb_ld32(env, mem_buf) & 1;
        return 4;
    case 23:
        env->decnt = rx_gdb_ld32(env, mem_buf) & 1;
        return 4;
    case 24:
        env->depc = rx_gdb_ld32(env, mem_buf);
        return 4;
    }
    return 0;
}

void rx_cpu_register_gdb_regs(CPUState *cs)
{
    gdb_register_coprocessor(cs, rx_v3_gdb_get_reg, rx_v3_gdb_set_reg,
                             gdb_find_static_feature("rx-v3.xml"));
}

int rx_cpu_gdb_write_register(CPUState *cs, uint8_t *mem_buf, int n)
{
    CPURXState *env = cpu_env(cs);
    uint32_t psw;
    switch (n) {
    case 0 ... 15:
        env->regs[n] = rx_gdb_ld32(env, mem_buf);
        if (n == 0) {
            if (env->psw_u) {
                env->usp = env->regs[0];
            } else {
                env->isp = env->regs[0];
            }
        }
        break;
    case 16:
        env->usp = rx_gdb_ld32(env, mem_buf);
        if (env->psw_u) {
            env->regs[0] = rx_gdb_ld32(env, mem_buf);
        }
        break;
    case 17:
        env->isp = rx_gdb_ld32(env, mem_buf);
        if (!env->psw_u) {
            env->regs[0] = rx_gdb_ld32(env, mem_buf);
        }
        break;
    case 18:
        psw = rx_gdb_ld32(env, mem_buf);
        rx_cpu_unpack_psw(env, psw, 1);
        break;
    case 19:
        env->pc = rx_gdb_ld32(env, mem_buf);
        break;
    case 20:
        env->intb = rx_gdb_ld32(env, mem_buf);
        break;
    case 21:
        env->bpsw = rx_gdb_ld32(env, mem_buf);
        break;
    case 22:
        env->bpc = rx_gdb_ld32(env, mem_buf);
        break;
    case 23:
        env->fintv = rx_gdb_ld32(env, mem_buf);
        break;
    case 24:
        env->fpsw = rx_gdb_ld32(env, mem_buf);
        break;
    case 25:
        env->acc[0] = rx_gdb_ld64(env, mem_buf);
        return 8;
    default:
        return 0;
    }

    return 4;
}
