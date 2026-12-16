/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Each translation block is one bundle. Helpers see the pre-bundle state. */
#include "qemu/osdep.h"
#include "cpu.h"
#include "tcg/tcg-op.h"
#include "exec/helper-proto.h"
#include "exec/helper-gen.h"
#include "exec/translator.h"
#include "exec/translation-block.h"

#define HELPER_H "helper.h"
#include "exec/helper-info.c.inc"
#undef HELPER_H

static void start(DisasContextBase *db, CPUState *cs)
{
}

static void instruction(DisasContextBase *db, CPUState *cs)
{
    tcg_gen_insn_start(db->pc_next, 0, 0);
}

static void translate(DisasContextBase *db, CPUState *cs)
{
    CPUTM5State *env = cpu_env(cs);
    vaddr pc = db->pc_next;

    if (env->sony) {
        db->pc_next += 8;
        gen_helper_run_sony(tcg_env);
        db->is_jmp = DISAS_TOO_MANY;
        return;
    }
    uint32_t a = translator_ldl_end(env, db, pc, MO_LE);
    uint32_t b = translator_ldl_end(env, db, pc + 4, MO_LE);
    uint32_t c = 0, d = 0;

    db->pc_next += 8;
    if (!(b & 0x60000000) && pc + 16 <= env->end) {
        c = translator_ldl_end(env, db, pc + 8, MO_LE);
        d = translator_ldl_end(env, db, pc + 12, MO_LE);
        db->pc_next += 8;
    }
    gen_helper_bundle(tcg_env, tcg_constant_i32(a), tcg_constant_i32(b),
                      tcg_constant_i32(c), tcg_constant_i32(d));
    db->is_jmp = DISAS_TOO_MANY;
}

static void end(DisasContextBase *db, CPUState *cs)
{
    tcg_gen_exit_tb(NULL, 0);
}

static const TranslatorOps translator_ops = {
    .init_disas_context = start,
    .tb_start = start,
    .insn_start = instruction,
    .translate_insn = translate,
    .tb_stop = end,
};

void tm5_translate_code(CPUState *cs, TranslationBlock *tb,
                        int *max_insns, vaddr pc, void *host_pc)
{
    DisasContextBase db;

    translator_loop(cs, tb, max_insns, pc, host_pc, &translator_ops, &db,
                    TCG_TYPE_VA);
}
