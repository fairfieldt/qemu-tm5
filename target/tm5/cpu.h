/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef TM5_CPU_H
#define TM5_CPU_H

#include "hw/core/cpu.h"
#include "exec/cpu-common.h"

#define TYPE_TM5_CPU "tm5-cpu"
#define CPU_RESOLVING_TYPE TYPE_TM5_CPU
OBJECT_DECLARE_CPU_TYPE(TM5CPU, TM5CPUClass, TM5_CPU)

#define TM5_LIMIT 0x200000
#define TM5_STORES 256
#define SONY_IRAM 0x1c0000
#define SONY_CMS 0x8e000
#define SONY_OEM 0xeff000
#define SONY_LENGTH 0x11c821
#define SONY_WARM_BASE 0x2a4000U
#define SONY_POOL_PAGES 64U
#define SONY_POOL_END 0x304000U
#define SONY_POOL_BASE (SONY_POOL_END - SONY_POOL_PAGES * 4096U)
#define SONY_GUEST_RAM_SIZE (112U << 20)
#define SONY_GUEST_BACKING_SIZE (SONY_GUEST_RAM_SIZE + 8192U)

static inline uint32_t sony_guest_offset(uint32_t key)
{
    uint32_t addr = key & 0x7fffffffU;
    if (likely(addr < SONY_GUEST_RAM_SIZE)) {
        return addr;
    }
    if ((addr & ~4095U) == (256U << 20)) {
        return SONY_GUEST_RAM_SIZE + (addr & 4095U);
    }
    if ((addr & ~4095U) == (512U << 20)) {
        return SONY_GUEST_RAM_SIZE + 4096U + (addr & 4095U);
    }
    g_assert_not_reached();
}

typedef struct SonyTM5 {
    uint8_t *code;
    bool published[(SONY_OEM - SONY_WARM_BASE) / 32];
    uint32_t pool_base, pool_end;
    uint64_t clock_origin;
    uint32_t cache_queries, clock_offset;
    uint64_t idle;
    uint32_t s48, s56;
    uint32_t bounds[2];
    bool arena, arena_setup;
    uint32_t iram_base, iram_length, iram_cursor;
    uint8_t *remap;
    uint32_t remap_reads, remap_writes;
    bool config_override;
    GHashTable *tags;
    uint8_t *guest_ram;
    uint8_t *guest_present;
    bool trace;
    bool digest;
    bool strict;
    uint8_t pmu[256], isa[256];
    uint8_t pm[256], eeprom[256];
    bool pmu_valid[256], isa_valid[256];
    uint32_t dispatch;
    uint32_t ext[64];
    uint64_t descriptor;
    uint32_t descriptor_address;
    uint32_t special[64], extra[64];
    bool special_valid[64], extra_valid[64];
    /* Snapshot for the speculative interval at IRAM+8b8. */
    struct {
        uint32_t r[64], flags, link, count;
        uint64_t initialized;
        bool valid, link_valid;
    } lookup;
    bool dispatch_valid;
    uint32_t csr[64], local[2048], irlo, irhi, control, installed;
    uint32_t dynamic, mode, cfg[256], access[2], s49;
    uint32_t config[6]; /* 045c, 047c, 049c, 04bc, then identity 043c and 041c. */
    bool cfg_valid[256];
    uint32_t scratch[256];
    uint64_t wide[64];
    uint16_t wide_high[64];
    uint32_t s53;
    bool wide_valid[64];
    bool scratch_valid[256];
    uint64_t invalidate[2];
    uint32_t rtc_index;
    uint8_t cmos[128];
    uint8_t speaker, refresh, pit_mode[3], pit_low[3];
    uint32_t pit_reload[3];
    bool rtc_valid;
    bool csr_valid[64], local_valid[2048], irlo_valid, irhi_valid;
    bool seeded;
    GChecksum *path;
    bool intr;
    bool smi;
    uint8_t smi_command;
    bool send_f1;
    bool f1_down;
    PCIBus *pci;
    AddressSpace *pci_mem;
    uint16_t fp_control;
    uint32_t fp_status;
    struct {
        uint32_t r[64], flags, link, ip, eflags, from, local84, local85;
        uint64_t initialized;
        bool link_valid, valid84, valid85;
    } output;
    bool saved_wide_valid[2];
    uint64_t pit_start;
    uint16_t pit_latch;
    uint8_t pit_latched;
    char *save_mbr;
    bool mbr_saved;
    bool mbr_post_reset;
    bool reset_mode;
    bool reset_flash_banked;
    bool reset_entered_cms;
    uint32_t reset_selector;
    uint32_t reset_iram_image;
    uint64_t reset_ticks;
    uint32_t reset_cfg814;
    uint32_t reset_cfg834;
    uint32_t reset_cfg894;
    uint32_t reset_ctrl74b;
    uint32_t reset_pc_520c0, reset_pc_520c8;
    uint32_t reset_pc_55c58, reset_pc_55c60;
    uint32_t reset_pc_52120, reset_pc_52150;
    uint32_t reset_pc_57000, reset_pc_57020;
    uint32_t reset_pc_51840;
} SonyTM5;

typedef struct CPUArchState {
    uint32_t pc, r[64], flags;
    uint64_t steps, commits;
    uint64_t initialized;
    uint32_t link;
    bool link_valid;
    uint32_t pending, addr[TM5_STORES], value[TM5_STORES];
    uint8_t missing[TM5_STORES], pending_mmio[TM5_STORES];
    uint32_t start, end, stop;
    uint64_t budget;
    uint32_t rom_base, rom_len, data_base, data_len;
    uint8_t *data, *rom;
    SonyTM5 *sony;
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
int tm5_daemon_exec(CPUTM5State *s, const uint8_t *code);
void tm5_save_vmstate(QEMUFile *f, CPUTM5State *s);
int tm5_load_vmstate(QEMUFile *f, CPUTM5State *s);
#endif
