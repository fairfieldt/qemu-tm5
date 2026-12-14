/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef TM5_CPU_H
#define TM5_CPU_H

#include "hw/core/cpu.h"
#include "exec/cpu-common.h"

#define TYPE_TM5_CPU "tm5-cpu"
#define CPU_RESOLVING_TYPE TYPE_TM5_CPU
OBJECT_DECLARE_CPU_TYPE(TM5CPU, TM5CPUClass, TM5_CPU)

#define TM5_LIMIT 0x200000
#define TM5_STORES 64

typedef struct CPUArchState {
    uint32_t pc, r[64], flags, steps, commits;
    uint64_t initialized;
    uint32_t link;
    bool link_valid;
    uint32_t pending, addr[TM5_STORES], value[TM5_STORES];
    uint32_t start, end, stop, budget;
    uint32_t rom_base, rom_len, data_base, data_len;
    uint8_t *data, *rom;
} CPUTM5State;

struct ArchCPU {
    CPUState parent_obj;
    CPUTM5State env;
};

struct TM5CPUClass {
    CPUClass parent_class;
    DeviceRealize parent_realize;
};

void tm5_translate_code(CPUState *cs, TranslationBlock *tb, int *max_insns,
                        vaddr pc, void *host_pc);
#endif
