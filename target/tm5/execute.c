/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Recovered TM5 integer bundles. Evaluate against old state before publication. */
#include "qemu/osdep.h"
#include "migration/qemu-file-types.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "fpu/softfloat.h"
#include "cpu.h"
#include "exec/helper-proto.h"
#include "exec/icount.h"
#include "accel/tcg/cpu-loop.h"
#include "system/runstate.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/ioport.h"
#include "hw/intc/i8259.h"
#include <setjmp.h>

#define NOP 0x14b00000
#define VALID 16
#define Z 1
#define S 2
#define C 4
#define O 8

typedef struct Delta {
    /* Hot zeroed header: cleared on every bundle via memset(tp, 0, offsetof(Delta, addr)). */
    uint64_t writes;
    uint32_t flags, pc;
    uint32_t addr2;
    uint32_t guest;
    uint32_t iram_base, iram_length;
    uint16_t wide_high, wide_high2;
    uint8_t missing[2];
    bool store, store64, mmio;
    bool link_valid;
    bool trap, trap_user, force_supervisor;
    bool reset_tag_hi_write;
    /* All flags/fields checked by sony_publish (40 bytes = 5 x uint64_t). */
    union {
        struct {
            uint32_t publish;
            uint32_t idle;
            uint8_t pci_enable;
            bool guest_store, tag_write, tag_clear, pci_write, from;
            bool csr_write, local_write, fetch, divide, parallel_flags;
            bool wide_out, config_read, config_write, dram_read, dram_write;
            bool descriptor_read, descriptor_load, wide_write, wide_write2;
            bool out8, in8, out16, in16, out32, in32;
            bool reset_iram_write, reset_ticks_write, reset_local_clear;
            bool reset_ctrl74b_write, reset_cfg_write, reset_tag_read;
        };
        uint64_t ev_words[5];
    };
    /* Cold payload fields: written before read when their header flag is set. */
    uint32_t addr, value;
    uint32_t high;
    uint32_t tag_address, tag_value;
    uint32_t pci_address, pci_value;
    uint32_t link;
    unsigned csr, local;
    uint32_t parallel_flags_value;
    uint32_t descriptor_low;
    uint64_t dram_value;
    uint32_t iram_index;
    uint32_t csr_value, width, fetched, mem_k, mem_atom;
    uint64_t local_value;
    unsigned wide_index, wide_index2;
    uint64_t wide_value, wide_value2;
    uint32_t port_dword;
    uint16_t port_word;
    uint8_t rtc;
    uint8_t port_reg;
    uint16_t port;
    uint32_t trap_vec;
    uint32_t trap_addr;
    uint32_t reset_iram_img;
    uint32_t reset_local_clear_addr;
    uint32_t reset_ctrl74b_val;
    uint32_t reset_cfg_addr, reset_cfg_val;
    uint32_t reset_tag_lo, reset_tag_hi;
    uint32_t r[64];
} Delta;

#define SONY_TRACE(v, ...) do { if ((v)->trace) { fprintf(stderr, __VA_ARGS__); } } while (0)

typedef struct {
    bool valid;
    uint32_t pc;
    uint32_t r[64];
    uint64_t initialized;
    uint32_t flags, link, eflags, from;
    bool link_valid;
    uint32_t local84, local85;
    bool valid84, valid85;
    uint32_t csr33;
    uint32_t seg_sel[6];
    uint32_t seg_lim[6];
    uint32_t seg_ext[6];
} TM5CommitSnap;

static TM5CommitSnap tm5_commit_snap;
static uint64_t tm5_commit_dirty;
static bool tm5_seg_dirty;

static uint32_t tm5_last_pc[16];
static unsigned tm5_last_pc_idx;
uint32_t tm5_alias_addr[8];
uint32_t tm5_alias_end[8];
uint8_t tm5_alias_valid;
uint64_t tm5_alias_hits;
static bool tm5_daemon_active;
static sigjmp_buf tm5_daemon_jmp;
static int tm5_daemon_status;

typedef struct { uint16_t port; uint16_t val; } TM5SpecIn16;
static TM5SpecIn16 tm5_spec_in16[16];
static unsigned tm5_spec_in16_len;
static unsigned tm5_spec_in16_replay;
uint16_t tm5_spec_in16_cnt;

static G_NORETURN void finish(CPUTM5State *s, const char *reason, int status)
{
    if (tm5_daemon_active) {
        tm5_daemon_status = status;
        siglongjmp(tm5_daemon_jmp, 1);
    }
    CPUState *cs = env_cpu(s);
    bool first = true;
    int i;

    if (status && s->sony && !s->sony->trace) {
        uint8_t *code = s->sony->code;
        uint32_t a = 0, b = 0, c = 0, d = 0;
        if (s->pc >= s->start && s->pc + 8 <= s->end) {
            a = ldl_le_p(code + s->pc);
            b = ldl_le_p(code + s->pc + 4);
            if (!(b & 0x60000000U) && s->pc + 16 <= s->end) {
                c = ldl_le_p(code + s->pc + 8);
                d = ldl_le_p(code + s->pc + 12);
            }
        }
        fprintf(stderr, "STOP %s pc=%08x words=%08x %08x %08x %08x bundles=%" PRIu64
                " gcs=%04x gip=%08x glin=%08x cr0=%08x eflags=%08x csr33=%08x s49=%x intr=%d\n",
                reason, s->pc, a, b, c, d, s->steps,
                s->sony->csr[17], s->r[8], s->r[11] + s->r[8], s->sony->local[0x23],
                s->sony->csr[0], s->sony->csr[33], s->sony->s49, qatomic_read(&s->sony->intr));
        fprintf(stderr, "LAST_PCS:");
        for (unsigned k = 0; k < 16; k++) {
            fprintf(stderr, " %06x", tm5_last_pc[(tm5_last_pc_idx + k) & 15]);
        }
        fprintf(stderr, "\n");
        if (s->pc >= s->start + 32 && s->pc + 32 <= s->end) {
            fprintf(stderr, "CODE_DUMP around %08x:\n", s->pc);
            for (uint32_t pa = s->pc - 48; pa < s->pc + 48; pa += 8) {
                fprintf(stderr, "  %08x: %08x %08x\n", pa,
                        ldl_le_p(code + pa), ldl_le_p(code + pa + 4));
            }
            fprintf(stderr, "R32..39: %08x %08x %08x %08x %08x %08x %08x %08x\n",
                    s->r[32], s->r[33], s->r[34], s->r[35],
                    s->r[36], s->r[37], s->r[38], s->r[39]);
            fprintf(stderr, "R40..47: %08x %08x %08x %08x %08x %08x %08x %08x\n",
                    s->r[40], s->r[41], s->r[42], s->r[43],
                    s->r[44], s->r[45], s->r[46], s->r[47]);
        }
    }

    printf("{\"stop\":\"%s\",\"pc\":%u,\"bundles\":%" PRIu64 ",\"commits\":%" PRIu64 ","
           "\"pending\":%u,\"flags\":%u,\"regs\":{",
           reason, s->pc, s->steps, s->commits, s->pending, s->flags);
    for (i = 0; i < 62; i++) {
        if (s->initialized & (1ULL << i)) {
            printf("%s\"%d\":%u", first ? "" : ",", i, s->r[i]);
            first = false;
        }
    }
    printf("},\"link\":");
    if (s->link_valid) {
        printf("%u", s->link);
    } else {
        printf("null");
    }
    if (s->sony) {
        SonyTM5 *v = s->sony;

        printf(",\"cpuid_tm\":\"");
        for (i = 0; i < 32; i++) {
            printf("%02x", s->data[0x183a40 + i]);
        }
        printf("\",\"arena\":\"");
        for (i = 0; i < 16; i++) {
            printf("%02x", s->data[0x256318 + i]);
        }
        printf("\"");
        printf(",\"segment_limits\":[%u,%u,%u,%u,%u,%u]",
               v->csr[24], v->csr[25], v->csr[26], v->csr[27], v->csr[28], v->csr[29]);
        printf(",\"profile_remaining\":%u,\"cache_state\":[%u,%u,%u,%u]",
               v->local[0x65], v->s49, v->control, v->cfg[0x92], v->cache_queries);
        printf(",\"pit\":[%u,%u,%u],\"attributes\":[%u,%u],\"host\":\"",
               v->pit_reload[0], v->pit_reload[1], v->pit_reload[2],
               v->cfg[0x31], v->cfg[0x39]);
        for (i = 0; i < 8; i++) {
            printf("%02x", s->data[0x221df8 + i]);
        }
        printf("\",\"page_flags\":\"");
        for (i = 0; i < 128; i++) {
            uint32_t base = v->local[0x5f] == 0x258b80 ? 0x258b80 : 0x27c000;
            printf("%02x", s->data[base + 0x80 + i]);
        }
        printf("\"");
        printf(",\"saved\":[");
        for (i = 0; i < 8; i++) {
            printf("%s%u", i ? "," : "", v->local[i]);
        }
        printf("],\"saved_flags\":%u,\"records\":\"", v->local[0x21]);
        for (i = 0; i < 36; i++) {
            printf("%02x", s->data[0x1bd078 + i]);
        }
        for (i = 0; i < 296; i++) {
            printf("%02x", s->data[0x1bd348 + i]);
        }
        printf("\",\"longrun\":\"");
        for (i = 0; i < 5 * 0xd0; i++) {
            printf("%02x", s->data[0x222260 + i]);
        }
        printf("\",\"pool\":\"");
        for (i = 0; i < 80; i++) {
            printf("%02x", s->data[0x25641c + i]);
        }
        for (i = 0; i < 52; i++) {
            printf("%02x", s->data[0x303000 + i]);
        }
        for (i = 0; i < 16; i++) {
            printf("%02x", s->data[0x303ff0 + i]);
        }
        printf("\",\"ir\":\"");
        for (i = 0; i < 6 * 76; i++) {
            printf("%02x", s->data[0x2101c0 + i]);
        }
        printf("\",\"compiled\":\"");
        for (i = 0; i < 32; i++) {
            printf("%02x", v->code[0x302000 + i]);
        }
        printf("\",\"compiled2\":\"");
        for (i = 0; i < 40; i++) {
            printf("%02x", v->code[0x302020 + i]);
        }
        printf("\",\"compiled3\":\"");
        for (i = 0; i < 208; i++) {
            printf("%02x", v->code[0x302048 + i]);
        }
        printf("\",\"page\":\"");
        for (i = 0; i < 4; i++) {
            printf("%02x", s->data[0x2603cc + i]);
        }
        printf("\",\"cache\":\"");
        for (i = 0; i < 32; i++) {
            printf("%02x", s->data[0x161a0 + i]);
        }
        printf("\"");
        printf(",\"path\":\"%s\",\"pairs\":%u,\"seeded\":%s,"
               "\"cs\":%u,\"eflags\":%u,\"cr0\":%u,\"ram\":\"",
               v->path ? g_checksum_get_string(v->path) : "", v->installed,
               v->seeded ? "true" : "false", v->csr[17], v->csr[0],
               v->local[0x23]);
        printf("%02x", s->data[0x2537b1 - s->data_base]);
    } else {
        printf(",\"ram\":\"");
    }
    for (i = 0; !s->sony && i < s->data_len; i++) {
        printf("%02x", s->data[i]);
    }
    printf("\"}\n");
    fflush(stdout);
    cs->halted = true;
    cs->exception_index = EXCP_HLT;
    qemu_system_shutdown_request_with_code(SHUTDOWN_CAUSE_GUEST_SHUTDOWN,
                                            status);
    cpu_loop_exit(cs);
}

static inline __attribute__((always_inline)) uint32_t reg(CPUTM5State *s, unsigned r)
{
    if (r == 63) {
        return 0;
    }
    if (unlikely(!(s->initialized & (1ULL << r)))) {
        finish(s, "uninitialized-register", 2);
    }
    return s->r[r];
}

static inline __attribute__((always_inline)) void put(CPUTM5State *s, Delta *t, unsigned r, uint32_t v)
{
    if (r == 62) {
        if (s->sony && s->sony->reset_mode && s->pc == 0x03ff00a8) {
            t->writes |= 1ULL << r;
            t->r[r] = v;
        }
        return;
    }
    if (unlikely(r == 63 || (t->writes & (1ULL << r)))) {
        finish(s, "destination", 2);
    }
    t->writes |= 1ULL << r;
    t->r[r] = v;
}

static inline bool sony_pc_in_reset_rom(CPUTM5State *s, uint32_t pc)
{
    return s->sony && s->sony->reset_mode &&
           ((pc >= 0x03ff0000U && pc < 0x03ff1b2cU) ||
            (pc >= 0x03ffe000U && pc < 0x03ffe010U));
}

static inline bool sony_pc_in_reset_ram(CPUTM5State *s, uint32_t pc)
{
    return s->sony && s->sony->reset_mode &&
           ((pc >= 0x50000U && pc < 0x57400U) ||
            (pc >= 0x46000U && pc < 0x4d340U) ||
            (pc >= 0x8e000U && pc < 0x1b0d80U));
}

static inline uint32_t sony_fetch_word(CPUTM5State *s, uint32_t addr)
{
    SonyTM5 *v = s->sony;
    if (unlikely(v->reset_mode)) {
        if (addr >= 0x03ff0000U && addr < 0x03ff1b2cU) {
            return ldl_le_p(s->rom + 0x70000U + (addr - 0x03ff0000U));
        }
        if (addr >= 0x03ffe000U && addr < 0x03ffe010U) {
            return ldl_le_p(s->rom + 0x7e000U + (addr - 0x03ffe000U));
        }
        if ((addr >= 0x50000U && addr < 0x57400U) ||
            (addr >= 0x46000U && addr < 0x4d340U) ||
            (addr >= 0x8e000U && addr < 0x1b0d80U)) {
            if (addr < 0x57400U) {
                for (unsigned i = s->pending; i; i--) {
                    if (s->addr[i - 1] == addr) {
                        return s->value[i - 1];
                    }
                }
            }
            return ldl_le_p(s->data + addr);
        }
    }
    return ldl_le_p(v->code + addr);
}

static inline uint32_t read_link(CPUTM5State *s)
{
    if (unlikely(!s->link_valid)) {
        finish(s, "uninitialized-link", 2);
    }
    return s->link;
}

static inline void write_link(CPUTM5State *s, Delta *t, uint32_t value)
{
    if (unlikely(t->link_valid)) {
        finish(s, "link-collision", 2);
    }
    t->link_valid = true;
    t->link = value;
}

static inline void compare(CPUTM5State *s, Delta *t, uint32_t a, uint32_t b)
{
    uint32_t v = a - b;

    if (unlikely(t->flags)) {
        finish(s, "flags-collision", 2);
    }
    t->flags = VALID | (!v ? Z : 0) | (v >> 31 ? S : 0) | (a < b ? C : 0)
               | (((a ^ b) & (a ^ v)) >> 31 ? O : 0);
}

#include "sony.c.inc"

static void alu(CPUTM5State *s, Delta *t, uint32_t w, bool slot1,
                bool *has_literal, uint32_t literal)
{
    unsigned op = w >> 20;
    unsigned d = (w >> 14) & 63;
    unsigned x = (w >> 8) & 63;
    unsigned y = (w >> 2) & 63;
    uint32_t a, b, v;
    uint32_t imm = (int8_t)w;

    if (w == NOP || w == 0x14800003 || w == 0x118fffff ||
        (s->sony && !s->sony->strict && (op >> 3) == 0x29)) {
        return;
    }
    if (slot1 && (w & 0xfff03fff) == 0x46003a03) {
        put(s, t, d, read_link(s));
        return;
    }
    if (slot1 && (w & ~0xfcU) == 0x46803a03) {
        write_link(s, t, reg(s, y) & (s->sony ? ~7U : ~0U));
        return;
    }
    /* Fast path: common 32-bit integer ops that never overlap sony_alu. */
    switch (op) {
    case 0x100:
    case 0x110:
    case 0x118:
    case 0x120:
    case 0x130:
    case 0x138:
    case 0x170:
        if ((w & 3) == 3) {
            if (op == 0x118 && x == y) {
                put(s, t, d, 0);
                return;
            }
            a = reg(s, x);
            b = reg(s, y);
            if (op == 0x170) {
                compare(s, t, a, b);
            }
            v = op == 0x110 ? a & ~b : op == 0x118 ? a ^ b :
                op == 0x100 ? a + b : op == 0x120 ? a & b :
                op == 0x138 ? a | b : a - b;
            put(s, t, d, v);
            return;
        }
        break;
    case 0x103:
        put(s, t, d, reg(s, x) + imm);
        return;
    case 0x123:
        put(s, t, d, reg(s, x) & imm);
        return;
    case 0x163:
        v = reg(s, x) & imm;
        compare(s, t, v, 0);
        put(s, t, d, v);
        return;
    case 0x13b:
        put(s, t, d, reg(s, x) | imm);
        return;
    case 0x133:
        if (s->sony) {
            put(s, t, d, reg(s, x) - imm);
            return;
        }
        break;
    case 0x113:
        if (s->sony) {
            put(s, t, d, reg(s, x) & ~imm);
            return;
        }
        break;
    case 0x153:
        if (s->sony) {
            a = reg(s, x) & ~imm;
            compare(s, t, a, 0);
            put(s, t, d, a);
            return;
        }
        break;
    case 0x150:
        if (s->sony && (w & 3) == 3) {
            a = reg(s, x) & ~reg(s, y);
            compare(s, t, a, 0);
            put(s, t, d, a);
            return;
        }
        break;
    case 0x17b:
        if (s->sony) {
            a = reg(s, x) | imm;
            compare(s, t, a, 0);
            put(s, t, d, a);
            return;
        }
        break;
    case 0x160:
    case 0x178:
        if (s->sony && (w & 3) == 3) {
            a = op == 0x160 ? (reg(s, x) & reg(s, y)) : (reg(s, x) | reg(s, y));
            compare(s, t, a, 0);
            put(s, t, d, a);
            return;
        }
        break;
    case 0x173:
        a = reg(s, x);
        compare(s, t, a, imm);
        put(s, t, d, a - imm);
        return;
    case 0x093:
    case 0x09b:
    case 0x0a3:
        if (imm <= 31) {
            a = reg(s, x);
            v = op == 0x0a3 ? (a << imm) | (a >> ((32 - imm) & 31)) :
                op == 0x093 ? a << imm : a >> imm;
            put(s, t, d, v);
            return;
        }
        break;
    case 0x183:
    case 0x1a3:
    case 0x1e3:
    case 0x1bb:
    case 0x1f3:
        if (*has_literal && !slot1 && !(w & 255)) {
            *has_literal = false;
            a = reg(s, x);
            if (op == 0x1e3) {
                v = a & literal;
                compare(s, t, v, 0);
            } else if (op == 0x1f3) {
                compare(s, t, a, literal);
                v = a - literal;
            } else if (op == 0x1a3) {
                v = a & literal;
            } else if (op == 0x1bb) {
                v = a | literal;
            } else {
                v = a + literal;
            }
            put(s, t, d, v);
            return;
        }
        break;
    default:
        break;
    }
    if (s->sony && sony_alu(s, t, w, slot1, has_literal, literal)) {
        return;
    }
    if (slot1 && (op == 0x4e0 || op == 0x560 || op == 0x5e0 ||
                  op == 0x4e8 || op == 0x568 || op == 0x5e8)) {
        finish(s, "unmodeled-csr", 2);
    }
    switch (op) {
    case 0x100:
    case 0x110:
    case 0x118:
    case 0x120:
    case 0x130:
    case 0x138:
    case 0x170:
        if ((w & 3) != 3) {
            finish(s, "unknown-alu", 2);
        }
        if (op == 0x118 && x == y) {
            v = 0;
            break;
        }
        a = reg(s, x);
        b = reg(s, y);
        if (op == 0x170) {
            compare(s, t, a, b);
        }
        v = op == 0x110 ? a & ~b : op == 0x118 ? a ^ b :
            op == 0x100 ? a + b : op == 0x120 ? a & b :
            op == 0x138 ? a | b : a - b;
        break;
    case 0x103:
        v = reg(s, x) + imm;
        break;
    case 0x123:
    case 0x163:
        v = reg(s, x) & imm;
        if (op == 0x163) {
            compare(s, t, v, 0);
        }
        break;
    case 0x13b:
        v = reg(s, x) | imm;
        break;
    case 0x137:
        if (d != 62) {
            finish(s, "unknown-alu", 2);
        }
        imm = w & 255;
        /* fall through */
    case 0x173:
        a = reg(s, x);
        compare(s, t, a, imm);
        v = a - imm;
        break;
    case 0x093:
    case 0x09b:
    case 0x0a3:
        if (imm > 31) {
            finish(s, "unknown-alu", 2);
        }
        a = reg(s, x);
        v = op == 0x0a3 ? (a << imm) | (a >> ((32 - imm) & 31)) :
            op == 0x093 ? a << imm : a >> imm;
        break;
    case 0x183:
    case 0x1a3:
    case 0x1e3:
    case 0x1bb:
    case 0x1f3:
        if (!*has_literal || slot1 || (w & 255)) {
            finish(s, "unknown-alu", 2);
        }
        *has_literal = false;
        a = reg(s, x);
        if (op == 0x1e3) {
            v = a & literal;
            compare(s, t, v, 0);
            break;
        }
        if (op == 0x1f3) {
            compare(s, t, a, literal);
        }
        v = op == 0x183 ? a + literal : op == 0x1a3 ? a & literal :
            op == 0x1bb ? a | literal : a - literal;
        break;
    case 0x139:
        if ((w & 0x3fff) != 0x3fff) {
            finish(s, "unknown-alu", 2);
        }
        v = UINT32_MAX;
        break;
    default:
        finish(s, "unknown-alu", 2);
    }
    put(s, t, d, v);
}

static void lsu(CPUTM5State *s, Delta *t, uint32_t w)
{
    unsigned op = w >> 20;
    unsigned d = (w >> 14) & 63;
    unsigned x = (w >> 8) & 63;
    unsigned y = (w >> 2) & 63;
    uint32_t addr, off, v;
    int i;

    if (w == 0x03b00600) {
        return;
    }
    if (s->sony && sony_lsu(s, t, w)) {
        return;
    }
    if ((op != 0x40 && op != 0x50 && op != 0x44) || (w & 3) != 3) {
        finish(s, "unknown-lsu", 2);
    }
    addr = reg(s, y);
    if (addr & 3) {
        finish(s, "alignment", 2);
    }
    if (op == 0x40 && (x == 1 || x == 17)) {
        off = addr - s->rom_base;
        if (s->sony && addr >= 0xfff80000U && (x == 17 || s->sony->reset_mode)) {
            if (s->sony->reset_mode && s->sony->reset_flash_banked) {
                unsigned bank = (s->sony->special[54] >> 1) & 3U;
                off = (addr - 0xfff80000U) + (bank << 19);
                if (bank == 3 || off + 4 > 0x180000U) {
                    finish(s, "flash-window", 2);
                }
            } else {
                off = addr - 0xfff80000U;
            }
        }
        if (off >= s->rom_len) {
            finish(s, "unmapped", 2);
        }
        put(s, t, d, ldl_le_p(s->rom + off));
        return;
    }
    if (!((op == 0x50 && (x == 4 || x == 20)) ||
          (op == 0x44 && (d == 12 || d == 28)))) {
        finish(s, "memory-space", 2);
    }
    off = addr - s->data_base;
    if (off >= s->data_len) {
        finish(s, "unmapped", 2);
    }
    if (op == 0x44) {
        if (s->pending == TM5_STORES) {
            finish(s, "store-limit", 2);
        }
        t->store = true;
        t->addr = off;
        t->value = reg(s, x);
    } else {
        v = ldl_le_p(s->data + off);
        for (i = s->pending; i > 0; i--) {
            if (s->addr[i - 1] == off) {
                v = s->value[i - 1];
                break;
            }
        }
        put(s, t, d, v);
    }
}

static void branch(CPUTM5State *s, Delta *t, uint32_t w)
{
    uint32_t target = (w & 0x7fffff) << 3;
    unsigned cc = (w >> 25) & 15;
    bool take, lt;

    unsigned type = w >> 24;

    if (s->sony && ((w >> 23) == 0x102 || (w >> 23) == 0x106 ||
                    w == 0x81800104 || w == 0x01000000)) {
        if (t->csr_write && t->csr == 59) {
            finish(s, "from-collision", 2);
        }
        t->from = true;
    }

    if (s->sony && s->sony->reset_mode && s->sony->reset_iram_image == 5 &&
        (w == 0x80fffc00U || w == 0x8080a002U)) {
        if (s->pc == 0x03ff1850U && target == 0x03ffe000U) {
            t->pc = target;
            return;
        }
        if (s->pc == 0x03ffe000U && target == 0x03ffe000U &&
            t->reset_ctrl74b_write && t->reset_ctrl74b_val == 0xcc &&
            t->local_write && t->local == 256 + 0x59 && t->local_value == 0xcc) {
            t->pc = SONY_IRAM;
            return;
        }
        if (s->pc == SONY_IRAM && target == 0x50010U) {
            t->pc = SONY_IRAM + 16;
            return;
        }
        if (s->pc == SONY_IRAM + 16 && target == 0x50010U &&
            t->reset_ctrl74b_write && t->reset_ctrl74b_val == 0x8c &&
            t->local_write && t->local == 256 + 0x59 && t->local_value == 0x8c) {
            t->pc = target;
            return;
        }
        finish(s, "reset-overlay", 2);
    }

    if (s->sony && (w & 0x800000) &&
        (type == 0x80 || type == 0x82 || w == 0x81800104 || type == 0xa4 || type == 0xa8 ||
         type == 0xaa || type == 0xae || type == 0xb2 || type == 0xb8 || type == 0xba ||
         type == 0xbc || type == 0xbe || type == 0xe6 || type == 0xe8 || type == 0xea || type == 0xec ||
         type == 0xee || type == 0xf8 || type == 0xfc || type == 0xfe ||
         (!s->sony->strict && (type == 0x81 || type == 0x83 || (w >> 29) == 5 || (w >> 29) == 7)))) {
        bool reset_ov6 = s->sony->reset_mode && s->sony->reset_iram_image == 6 &&
                         (target & ~0x1fffU) == 0;
        if (s->sony->iram_cursor || (!reset_ov6 && (target & ~0x1fffU) != s->sony->iram_base)) {
            finish(s, "missing-overlay", 2);
        }
        target &= 0x1fff;
        if (target >= s->sony->iram_length || s->sony->installed <= (target >> 3)) {
            finish(s, "uninstalled-code", 2);
        }
        if (w >> 29 == 5) {
            if (!(s->flags & VALID)) {
                finish(s, "uninitialized-flags", 2);
            }
            lt = !!(s->flags & S) != !!(s->flags & O);
            switch (cc & ~1) {
            case 0: take = s->flags & O; break;
            case 2: take = s->flags & C; break;
            case 4: take = s->flags & Z; break;
            case 6: take = s->flags & (C | Z); break;
            case 8: take = s->flags & S; break;
            case 12: take = lt; break;
            case 14: take = lt || (s->flags & Z); break;
            default: finish(s, "condition", 2);
            }
            if (take == !!(cc & 1)) {
                return;
            }
        }
        if (w >> 29 == 7 && !sony_condition(s, cc)) {
            return;
        }
        if (!s->sony->strict && (type & 1)) {
            t->from = true;
        }
        if (type == 0x82 || (!s->sony->strict && type == 0x83)) {
            write_link(s, t, t->pc);
        }
        t->pc = target + SONY_IRAM;
        return;
    } else if (s->sony && w >> 29 == 7 && !(w & 0x1800000)) {
        if (sony_condition(s, cc)) {
            t->pc = target;
        }
        return;
    } else if (s->sony && !(w & 0x1ffffff) &&
               ((w >= 0x64000000 && w <= 0x6e000000) ||
                (w >= 0x78000000 && w <= 0x7e000000))) {
        if (sony_condition(s, cc)) {
            t->pc = read_link(s);
        }
        return;
    } else if (s->sony && !(w & 0x1ffffff) && w >= 0x38000000 && w <= 0x3e000000) {
        if (!(s->flags & VALID)) {
            finish(s, "uninitialized-flags", 2);
        }
        lt = !!(s->flags & S) != !!(s->flags & O);
        if (!!(lt || ((cc & 2) && (s->flags & Z))) != (cc & 1)) {
            t->pc = read_link(s);
        }
        return;
    } else if (s->sony && (w == 0x24000000 || w == 0x26000000 ||
                           w == 0x28000000 || w == 0x29000000 ||
                           w == 0x2a000000 || w == 0x2c000000 || w == 0x2e000000)) {
        if (!(s->flags & VALID)) {
            finish(s, "uninitialized-flags", 2);
        }
        if (!!(s->flags & (cc < 4 ? C : (cc & 2) ? (Z | C) : Z)) == (cc & 1)) {
            return;
        }
        if (!s->sony->strict && (w & 0x01000000)) {
            t->from = true;
        }
        t->pc = read_link(s);
        return;
    } else if (s->sony && s->pc == 0xb5148 && w == 0x88016a2bU) {
        t->pc = target;
        return;
    } else if (s->sony && (w >> 23 == 0x112 || w >> 23 == 0x110) && s->pc >= s->sony->pool_base &&
               s->pc < s->sony->pool_end) {
        if (!s->sony->csr[32]) {
            finish(s, "call-return", 2);
        }
        t->from = w >> 23 == 0x112;
        t->pc = target;
        return;
    } else if (s->sony && w == 0x08c00000 && s->pc >= s->sony->pool_base &&
               s->pc < s->sony->pool_end) {
        SonyTM5 *v = s->sony;
        if (v->csr[35] != reg(s, 8) || v->csr[37] != 0x040008b0 || v->iram_base) {
            finish(s, "return-tag", 2);
        }
        t->from = true;
        t->pc = SONY_IRAM + 0x850;
        return;
    } else if (s->sony && w == 0x04800000 && s->pc == 0x11aca8) {
        SonyTM5 *v = s->sony;
        if (v->s49 != 0x403 || v->ext[59] != 0x124bf0 || v->s48 || v->s56 ||
            s->pending || !v->csr_valid[1] || ldl_le_p(s->data + 0x24e210)) {
            finish(s, "timer-return", 2);
        }
        t->pc = v->ext[59];
        t->flags = v->csr[1];
        t->csr_write = true;
        t->csr = 64 + 49;
        t->csr_value = 3;
        SONY_TRACE(v, "longrun-resume %08x %08x\n", s->pc, t->pc);
        return;
    } else if (s->sony && w == 0x00400000) {
        if (!s->sony->dispatch_valid) {
            finish(s, "uninitialized-dispatch", 2);
        }
        t->pc = s->sony->dispatch;
        return;
    } else if (w == 0 || w == 0x02000000 || (s->sony && w == 0x01000000)) {
        target = read_link(s);
        if (target & 7) {
            finish(s, "pc-alignment", 2);
        }
    } else if (s->sony && !s->sony->strict && (w >> 29) == 6 && !(w & 0x00800000U)) {
        /* FBRCC: branch on x87 FP condition codes (C0=CF, C2=PF, C3=ZF) in fp_status[31:16]. */
        uint32_t fps = s->sony->fp_status;
        bool c0 = !!(fps & 0x01000000U);
        bool c2 = !!(fps & 0x04000000U);
        bool c3 = !!(fps & 0x40000000U);
        switch (cc & ~1) {
        case 2: take = c0; break;        /* #flt / #fge */
        case 4: take = c3; break;        /* #feq / #fne */
        case 6: take = c0 || c3; break;  /* #fle / #fgt */
        case 10: take = c2; break;       /* #fun / #or */
        default: finish(s, "fbrcc-condition", 2);
        }
        if (w & 0x01000000U) {
            t->from = true;
        }
        if (take != !!(cc & 1)) {
            t->pc = target;
        }
        return;
    } else if (s->sony && s->pc >= s->sony->pool_base && s->pc < s->sony->pool_end &&
               ((!s->sony->strict && (w & 0xe1800000) == 0xe1000000) ||
                (w & 0xfd800000) == 0xe9000000 ||
                (w & 0xfd800000) == 0xed000000 ||
                (w & 0xfd800000) == 0xf9000000 ||
                (w & 0xfd800000) == 0xfd000000 ||
                (w & 0xfd800000) == 0xf1000000 ||
                (w & 0xfd800000) == 0xe5000000)) {
        if (sony_condition(s, cc)) {
            t->from = true;
            t->pc = target;
        }
        return;
    } else if (s->sony && s->pc >= s->sony->pool_base && s->pc < s->sony->pool_end &&
               ((!s->sony->strict && (w & 0xe1800000) == 0xa1000000) ||
                (w & 0xfd800000) == 0xa9000000)) {
        if (!(s->flags & VALID)) {
            finish(s, "uninitialized-flags", 2);
        }
        lt = !!(s->flags & O) != !!(s->flags & S);
        switch (cc & ~1) {
        case 0: take = s->flags & O; break;
        case 2: take = s->flags & C; break;
        case 4: take = s->flags & Z; break;
        case 6: take = s->flags & (C | Z); break;
        case 8: take = s->flags & S; break;
        case 12: take = lt; break;
        case 14: take = lt || (s->flags & Z); break;
        default: finish(s, "condition", 2);
        }
        t->from = true;
        if (take != !!(cc & 1)) {
            t->pc = target;
        }
        return;
    } else if (((w >> 29) == 5 || (w >> 23) == 0x1d8) &&
               !(w & 0x01800000)) {
        if (!(s->flags & VALID)) {
            finish(s, "uninitialized-flags", 2);
        }
        lt = !!(s->flags & O) != !!(s->flags & S);
        switch (cc & ~1) {
        case 0:
            take = s->flags & O;
            break;
        case 2:
            take = s->flags & C;
            break;
        case 4:
            take = s->flags & Z;
            break;
        case 6:
            take = s->flags & (C | Z);
            break;
        case 8:
            take = s->flags & S;
            break;
        case 12:
            take = lt;
            break;
        case 14:
            take = lt || (s->flags & Z);
            break;
        default:
            finish(s, "condition", 2);
        }
        if (take != !!(cc & 1)) {
            t->pc = target;
        }
        return;
    } else if ((w >> 23) != 0x100 && (w >> 23) != 0x104 &&
               !(s->sony && ((w >> 23) == 0x102 || (w >> 23) == 0x106))) {
        finish(s, "unknown-branch", 2);
    }
    if (w & 0x02000000) {
        write_link(s, t, t->pc);
    }
    t->pc = target;
}

static bool bundle_exec(CPUTM5State *s, Delta *tp, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
    int form = (b >> 29) & 3;
    bool commit = (form == 0 ? d : b) >> 31;
    bool literal = (form == 0 && !(b >> 31)) ||
                   (form == 2 && (((b >> 20) & 0x183) == 0x183 ||
                                  ((b >> 20) & 0x1ff) == 0x182 ||
                                  ((b >> 20) & 0x1ff) == 0x186 ||
                                  ((b >> 20) & 0x1ff) == 0x19e ||
                                  ((b >> 20) & 0x1ff) == 0x1a2 ||
                                  ((b >> 20) & 0x1ff) == 0x1a6 ||
                                  ((b >> 20) & 0x1ff) == 0x1b2 ||
                                  ((b >> 20) & 0x1ff) == 0x1b6 ||
                                  ((b >> 20) & 0x1ff) == 0x1ba ||
                                  ((b >> 20) & 0x1ff) == 0x1be ||
                                  ((b >> 20) & 0x1ff) == 0x1e2 ||
                                  ((b >> 20) & 0x1ff) == 0x1f2));
    bool second = form != 3 && !(form == 2 && literal);
    memset(tp, 0, offsetof(Delta, r));
    tp->pc = s->pc + (form == 0 ? 16 : 8);
    tp->mem_k = form <= 1 ? ((form ? b : d) & 3) : 0;
    tp->mem_atom = form <= 1 ? (form ? b : d) : 0;
    int i;

    if (s->sony && s->sony->save_mbr && !s->sony->mbr_saved &&
        s->pc == 0x10b5b0 && !s->pending && (s->r[8] + s->r[11]) == 0x7c00) {
        SonyTM5 *v = s->sony;
        v->mbr_saved = true;
        FILE *fp = fopen(v->save_mbr, "wb");
        if (fp) {
            uint32_t ntags = v->tags ? g_hash_table_size(v->tags) : 0;
            fwrite("TM5S0001", 1, 8, fp);
            fwrite(s, sizeof(*s), 1, fp);
            fwrite(v, sizeof(*v), 1, fp);
            fwrite(&ntags, sizeof(ntags), 1, fp);
            if (v->tags) {
                GHashTableIter iter;
                gpointer k, val;
                g_hash_table_iter_init(&iter, v->tags);
                while (g_hash_table_iter_next(&iter, &k, &val)) {
                    uint32_t kv[2] = { GPOINTER_TO_UINT(k), GPOINTER_TO_UINT(val) };
                    fwrite(kv, sizeof(kv), 1, fp);
                }
            }
            fwrite(s->data, 1, s->data_len, fp);
            fwrite(v->code, 1, s->end, fp);
            fwrite(v->guest_ram, 1, SONY_GUEST_BACKING_SIZE, fp);
            fwrite(v->guest_present, 1, SONY_GUEST_BACKING_SIZE >> 2, fp);
            fclose(fp);
            fprintf(stderr, "Saved TM5 MBR snapshot %s (bundles=%" PRIu64 ")\n",
                    v->save_mbr, s->steps);
        }
    }
    if (!sony_pc_in_reset_rom(s, s->pc) && (s->pc < s->start || tp->pc > s->end)) {
        finish(s, "unmapped", 2);
    }
    if (s->sony && !sony_pc_in_reset_rom(s, s->pc) && !sony_pc_in_reset_ram(s, s->pc) &&
        tp->pc > SONY_IRAM + 0x2000 &&
        (s->pc < s->sony->pool_base || tp->pc > s->sony->pool_end ||
         !s->sony->published[(s->pc - SONY_WARM_BASE) / 32] ||
         !s->sony->published[(tp->pc - 1 - SONY_WARM_BASE) / 32])) {
        finish(s, "uninstalled-code", 2);
    }
    if (s->sony && s->pc >= SONY_IRAM && s->pc < SONY_IRAM + 0x2000 &&
        (s->sony->iram_cursor || tp->pc > SONY_IRAM + s->sony->iram_length)) {
        finish(s, "missing-overlay", 2);
    }
    if (s->sony && s->sony->iram_base == 0x2000 && s->pc == SONY_IRAM + 0x68 &&
        (s->sony->remap || s->pending || reg(s, 25) != 0x8000000 ||
         reg(s, 26) != 0x1000000 || reg(s, 31) != 0x1100000 ||
         reg(s, 32) != 0x100008 || reg(s, 33) != 0x8100000 ||
         reg(s, 34) != 0x100000 || reg(s, 49) != 0x100010)) {
        finish(s, "dram-profile", 2);
    }
    /* In this generated block the two stores have been forwarded into
     * later compares. Retry non-RAM access under the CMS interpreter.
     * The exact hardware event number is inferred from the output path. */
    bool unassigned = s->sony && a == 0x134f8003 && b == 0x34400073 &&
                      reg(s, 28) == (VAIO_TOM << 16) &&
                      sony_unassigned_probe(s, reg(s, 28), 4);
    bool constraint = s->sony && a == 0x0233d400 && b == 0x4233d601 &&
                      s->pc >= s->sony->pool_base && s->pc < s->sony->pool_end &&
                      (reg(s, 20) != 0 || reg(s, 22) != 1);
    if (constraint || unassigned || (s->sony && s->pc == 0xa2760 && a == 0x45000000 &&
                       b == 0x4207a4ff && reg(s, 36))) {
        SonyTM5 *v = s->sony;
        if (!v->strict && tm5_commit_snap.valid) {
            v->output.ip = tm5_commit_snap.pc;
            memcpy(v->output.r, tm5_commit_snap.r, sizeof(v->output.r));
            v->output.initialized = tm5_commit_snap.initialized;
            v->output.flags = tm5_commit_snap.flags;
            v->output.link = tm5_commit_snap.link;
            v->output.link_valid = tm5_commit_snap.link_valid;
            v->output.local84 = tm5_commit_snap.local84;
            v->output.local85 = tm5_commit_snap.local85;
            v->output.valid84 = tm5_commit_snap.valid84;
            v->output.valid85 = tm5_commit_snap.valid85;
            v->output.eflags = tm5_commit_snap.eflags;
            v->output.from = tm5_commit_snap.from;
        }
        uint32_t from = unassigned || constraint ? s->pc : reg(s, 36);
        if (unassigned && (v->output.ip + 8 != from ||
                           reg(s, 7) != reg(s, 28) || reg(s, 10) ||
                           reg(s, 26) != reg(s, 28) + 4 || reg(s, 11) != 0x70d90 ||
                           reg(s, 8) != 0x566a || v->output.from != v->csr[59])) {
            finish(s, "memory-probe-context", 2);
        }
        if (!v->strict) {
            s->pending = 0;
            tm5_alias_valid = 0;
            if (tm5_spec_in16_len) {
                tm5_spec_in16_replay = 0;
            }
        }
        if (s->pending || v->mode != 0x1ffd || v->local[0xa4] != v->ext[48] ||
            from < v->pool_base || from >= v->pool_end ||
            (v->strict && (!unassigned && !constraint && from != v->csr[59])) ||
            (v->strict && (v->output.ip > from || from - v->output.ip > 256))) {
            finish(s, "output-context", 2);
        }
        memcpy(s->r, v->output.r, sizeof(s->r));
        tm5_commit_dirty = ~0ULL;
        s->initialized = v->output.initialized;
        s->flags = v->output.flags;
        s->link = v->output.link;
        s->link_valid = v->output.link_valid;
        v->local[0x84] = v->output.local84;
        v->local[0x85] = v->output.local85;
        v->local_valid[0x84] = v->output.valid84;
        v->local_valid[0x85] = v->output.valid85;
        v->csr[0] = v->output.eflags;
        v->csr[59] = v->output.from;
        v->ext[59] = v->output.ip;
        v->ext[56] = s->pc;
        put(s, tp, 48, constraint ? 15 : 30);
        tp->pc = 0x11a8a0;
        SONY_TRACE(v, "trap %08x %08x %08x %d\n", s->pc, v->output.ip, tp->pc,
                   constraint ? 15 : 30);
        goto publish;
    }
    if (s->sony && s->pc == SONY_IRAM + 0x940 && a == 0xaa80012e &&
        b == 0x8235dd00 && c == 0x4680248b && d == 0x03b00600 && reg(s, 29) == 1) {
        /* Roll back to the preceding commit. This exact interval writes
         * registers, flags, link and local[65] only. Enter the CMS handler. */
        SonyTM5 *v = s->sony;
        if (!v->lookup.valid || s->pending || (v->mode != 0x1078 && v->mode != 0x1ffd) ||
            !v->csr[59] || v->local[0xa4] != v->ext[48]) {
            finish(s, "profile-context", 2);
        }
        memcpy(s->r, v->lookup.r, sizeof(s->r));
        tm5_commit_dirty = ~0ULL;
        tm5_spec_in16_replay = 0;
        s->initialized = v->lookup.initialized;
        s->flags = v->lookup.flags;
        s->link = v->lookup.link;
        s->link_valid = v->lookup.link_valid;
        v->local[0x65] = v->lookup.count;
        v->ext[59] = 0x040008b8;
        v->ext[56] = 0x04000940;
        v->lookup.valid = false;
        put(s, tp, 48, 23);
        tp->pc = 0x11a8a0;
        SONY_TRACE(v, "trap %08x %08x %08x 23\n", s->pc, SONY_IRAM + 0x8b8, tp->pc);
        goto publish;
    }
    if (form != 1) {
        alu(s, tp, b & 0x1fffffff, false, &literal, a);
    }
    if (second) {
        alu(s, tp, form ? a : c, true, &literal, 0);
    }
    if (literal && a != NOP && (!s->sony || a) &&
        !(s->sony && s->pc >= s->sony->pool_base && s->pc < s->sony->pool_end && a == 0xdeadbabe)) {
        finish(s, "unconsumed-literal", 2);
    }
    if (form == 0 || form == 1) {
        lsu(s, tp, form ? b & 0x1fffffff : d & 0x7fffffff);
        if (!tp->trap) {
            if ((tp->dram_read || tp->dram_write) && !commit) {
                finish(s, "dram-access", 2);
            }
            if (tp->publish && !commit) {
                finish(s, "sync-pending", 2);
            }
        }
    }
    if (!tp->trap && (form == 3 || (form == 0 && (b >> 31)))) {
        branch(s, tp, a);
    }
    if (unlikely(tp->trap && s->sony && !s->sony->strict)) {
        SonyTM5 *v = s->sony;
        uint32_t vec = tp->trap_vec;
        uint32_t addr = tp->trap_addr;
        uint32_t fault_pc = s->pc;
        memset(tp, 0, offsetof(Delta, r));
        s->pending = 0;
        tm5_alias_valid = 0;
        if (tm5_spec_in16_len) {
            tm5_spec_in16_replay = 0;
        }
        if (tm5_commit_snap.valid) {
            /* TM5800 shadows r0..r31; r32..r63 are unshadowed (trap entry
             * 0x11a8bc reads r40 to recover the faulting segment selector).
             * csr[59] (`from`) is also unshadowed: CMS helpers (e.g. IRET at
             * 0x099248/0x099250) commit and then clear csr[59]=0 via WRCSR 59
             * so a subsequent trap delivers the x86 exception instead of
             * rolling back to the already-committed JIT translation. */
            memcpy(s->r, tm5_commit_snap.r, 32 * sizeof(uint32_t));
            tm5_commit_dirty &= ~0xffffffffULL;
            s->initialized = (s->initialized & ~0xffffffffULL) |
                             (tm5_commit_snap.initialized & 0xffffffffULL);
            s->flags = tm5_commit_snap.flags;
            s->link = tm5_commit_snap.link;
            s->link_valid = tm5_commit_snap.link_valid;
            v->local[0x84] = tm5_commit_snap.local84;
            v->local[0x85] = tm5_commit_snap.local85;
            v->local_valid[0x84] = tm5_commit_snap.valid84;
            v->local_valid[0x85] = tm5_commit_snap.valid85;
            v->csr[0] = tm5_commit_snap.eflags;
            v->csr[33] = tm5_commit_snap.csr33;
            memcpy(&v->csr[16], tm5_commit_snap.seg_sel, sizeof(tm5_commit_snap.seg_sel));
            memcpy(&v->csr[24], tm5_commit_snap.seg_lim, sizeof(tm5_commit_snap.seg_lim));
            memcpy(&v->ext[16], tm5_commit_snap.seg_ext, sizeof(tm5_commit_snap.seg_ext));
            tm5_seg_dirty = false;
        }
        uint32_t hw_fault_pc = (fault_pc >= SONY_IRAM && fault_pc < SONY_IRAM + 0x2000) ?
            (0x04000000U + (fault_pc - SONY_IRAM)) : fault_pc;
        uint32_t commit_pc = tm5_commit_snap.valid ? tm5_commit_snap.pc : fault_pc;
        uint32_t hw_commit_pc = (commit_pc >= SONY_IRAM && commit_pc < SONY_IRAM + 0x2000) ?
            (0x04000000U + (commit_pc - SONY_IRAM)) : commit_pc;
        v->ext[3] = vec;
        v->ext[59] = hw_commit_pc;
        v->ext[56] = (vec == 14 || vec == 0x84) ? (hw_fault_pc >> 3) : hw_fault_pc;
        v->csr[1] = s->flags;
        v->csr_valid[1] = true;
        v->cfg[0x08] = addr;
        v->cfg_valid[0x08] = true;
        put(s, tp, 48, vec);
        put(s, tp, 49, 4);
        tp->pc = 0x11a8a0;
        commit = false;
    }

publish:
    /* No effect is published before all slots have succeeded. */
    if (s->sony) {
        sony_publish(s, tp, a, b, c, d, form ? 8 : 16, commit);
    }
    uint64_t writes = tp->writes;
    tm5_commit_dirty |= writes;
    while (writes) {
        int r = ctz64(writes);
        writes &= writes - 1;
        s->r[r] = tp->r[r];
    }
    s->initialized |= tp->writes;
    if (tp->link_valid) {
        s->link = tp->link;
        s->link_valid = true;
    }
    if (s->sony) {
        tm5_last_pc[tm5_last_pc_idx++ & 15] = s->pc;
    }
    s->pc = tp->pc;
    if (s->sony && !s->sony->strict && !s->sony->iram_base &&
        s->pc >= 0x04000000U && s->pc < 0x04002000U) {
        s->pc = SONY_IRAM + (s->pc - 0x04000000U);
    }
    s->steps++;
    if (tp->flags) {
        s->flags = tp->flags;
    }
    if (tp->store) {
        s->addr[s->pending] = tp->addr;
        s->missing[s->pending] = tp->missing[0];
        s->pending_mmio[s->pending] = tp->mmio ? 1 : 0;
        s->value[s->pending++] = tp->value;
        if (tp->store64) {
            s->addr[s->pending] = tp->addr2 ? tp->addr2 : tp->addr + 4;
            s->missing[s->pending] = tp->missing[1];
            s->pending_mmio[s->pending] = tp->mmio ? 1 : 0;
            s->value[s->pending++] = tp->high;
        }
    }
    if (commit) {
        for (i = 0; i < s->pending; i++) {
            if (s->sony && (s->pending_mmio[i] || (s->addr[i] & 0x40000000U))) {
                /* VGA / PCI MMIO writes are delivered in order only at commit. */
                MemTxResult tx;
                uint8_t bytes[4];
                uint32_t pa = s->pending_mmio[i] ? s->addr[i] : (s->addr[i] & 0x3fffffffU);
                stl_le_p(bytes, s->value[i]);
                {
                    BQL_LOCK_GUARD();
                    tx = address_space_write(s->sony->pci_mem, pa,
                                             MEMTXATTRS_UNSPECIFIED, bytes, s->missing[i]);
                }
                if (tx != MEMTX_OK && s->sony->strict) {
                    finish(s, "vga-store", 2);
                }
            } else if (s->sony && (s->addr[i] & 0x80000000U)) {
                SonyTM5 *v = s->sony;
                uint32_t off = sony_guest_offset(s->addr[i]);
                stl_le_p(v->guest_ram + off, s->value[i]);
                qatomic_set(&v->guest_present[off >> 2], (~s->missing[i]) & 15);
            } else {
                stl_le_p(s->data + s->addr[i], s->value[i]);
            }
        }
        s->pending = 0;
        s->commits++;
        tm5_alias_valid = 0;
        tm5_spec_in16_len = 0;
        tm5_spec_in16_replay = 0;
        if (s->sony && !s->sony->strict) {
            SonyTM5 *v = s->sony;
            bool first_snap = !tm5_commit_snap.valid;
            if (unlikely(first_snap)) {
                memcpy(tm5_commit_snap.r, s->r, sizeof(s->r));
                tm5_commit_snap.valid = true;
            } else {
                uint64_t dirty = tm5_commit_dirty;
                while (dirty) {
                    int r = ctz64(dirty);
                    dirty &= dirty - 1;
                    tm5_commit_snap.r[r] = s->r[r];
                }
            }
            tm5_commit_dirty = 0;
            if (unlikely(first_snap || tm5_seg_dirty)) {
                tm5_commit_snap.csr33 = v->csr[33];
                memcpy(tm5_commit_snap.seg_sel, &v->csr[16], sizeof(tm5_commit_snap.seg_sel));
                memcpy(tm5_commit_snap.seg_lim, &v->csr[24], sizeof(tm5_commit_snap.seg_lim));
                memcpy(tm5_commit_snap.seg_ext, &v->ext[16], sizeof(tm5_commit_snap.seg_ext));
                tm5_seg_dirty = false;
            }
            tm5_commit_snap.pc = s->pc;
            tm5_commit_snap.initialized = s->initialized;
            tm5_commit_snap.flags = s->flags;
            tm5_commit_snap.link = s->link;
            tm5_commit_snap.link_valid = s->link_valid;
            tm5_commit_snap.local84 = v->local[0x84];
            tm5_commit_snap.local85 = v->local[0x85];
            tm5_commit_snap.valid84 = v->local_valid[0x84];
            tm5_commit_snap.valid85 = v->local_valid[0x85];
            tm5_commit_snap.eflags = v->csr[0];
            tm5_commit_snap.from = v->csr[59];
        }
        if (s->sony && s->sony->strict &&
            s->pc >= s->sony->pool_base && s->pc < s->sony->pool_end) {
            SonyTM5 *v = s->sony;
            v->output.ip = s->pc;
            memcpy(v->output.r, s->r, sizeof(s->r));
            v->output.initialized = s->initialized;
            v->output.flags = s->flags;
            v->output.link = s->link;
            v->output.link_valid = s->link_valid;
            v->output.local84 = v->local[0x84];
            v->output.local85 = v->local[0x85];
            v->output.valid84 = v->local_valid[0x84];
            v->output.valid85 = v->local_valid[0x85];
            v->output.eflags = v->csr[0];
            v->output.from = v->csr[59];
        }
        if (s->sony && s->pc == SONY_IRAM + 0x8b8) {
            SonyTM5 *v = s->sony;
            memcpy(v->lookup.r, s->r, sizeof(s->r));
            v->lookup.initialized = s->initialized;
            v->lookup.flags = s->flags;
            v->lookup.link = s->link;
            v->lookup.link_valid = s->link_valid;
            v->lookup.count = v->local[0x65];
            v->lookup.valid = true;
        }
    }
    if (s->sony && !s->sony->strict && !s->sony->iram_base && s->sony->s49 == 3 &&
        s->pc >= s->sony->pool_base && s->pc < s->sony->pool_end) {
        SonyTM5 *v = s->sony;
        uint32_t prev_pc = tm5_last_pc[(tm5_last_pc_idx - 1) & 15];
        static uint64_t pool_intr_wait = 0;
        bool irq_ready = v->smi || (qatomic_read(&v->intr) && (v->csr[0] & 0x200) &&
                                    !(v->csr[33] & 12));
        if (!v->smi && !qatomic_read(&v->intr)) {
            pool_intr_wait = 0;
        } else if (irq_ready) {
            pool_intr_wait++;
            bool take_irq = false;
            bool safe_irq_point = commit && !s->pending && !tp->csr_write &&
                !tp->in8 && !tp->in16 && !tp->in32 &&
                !tp->out8 && !tp->out16 && !tp->out32;
            if (safe_irq_point &&
                ((tp->from && s->pc != prev_pc + (form ? 8 : 16)) ||
                 (!(v->local[0x23] & 1) &&
                  prev_pc >= SONY_IRAM + 0x800 && prev_pc < SONY_IRAM + 0x900))) {
                take_irq = true;
            } else if (safe_irq_point && pool_intr_wait >= 2) {
                take_irq = true;
            }
            if (take_irq) {
                v->s49 |= v->smi ? 0x40 : 8;
                v->ext[59] = s->pc;
                v->ext[56] = prev_pc;
                v->csr[1] = s->flags;
                v->csr_valid[1] = true;
                s->pc = SONY_IRAM + 0x38;
                v->smi = false;
                pool_intr_wait = 0;
            }
        }
    }
    if (s->sony && s->sony->reset_mode) {
        SonyTM5 *v = s->sony;
        if (s->pc == 0x52550U) {
            v->reset_flash_banked = true;
        }
        if (s->pc == 0x52728U) {
            v->reset_entered_cms = true;
            memcpy(v->code + SONY_CMS, s->data + SONY_CMS, SONY_LENGTH);
        }
        if (s->pc == 0x109b20U && !v->seeded) {
            v->seeded = true;
            v->reset_mode = false;
            tm5_commit_snap.valid = false;
            tm5_commit_dirty = ~0ULL;
            v->clock_origin = s->steps;
            if (!v->fp_control) {
                v->fp_control = 0x37f;
            }
            memcpy(v->code + 0x1aa800, s->data + 0x1aa800, 0x6580);
            if (!v->strict) {
                v->local[0x1e] &= ~0x1000U;
                /* Post-calibration LongRun inputs (CMS-FRONTEND.md, N 125350 / N 1253c0). */
                stl_le_p(s->data + 0x210110, ldl_le_p(s->data + 0x2225ec) & 31);
                for (unsigned i = 0; i < 32; i++) {
                    stw_le_p(s->data + 0x219b54 + 2 * i, 45);
                }
                if (v->local[0x5f] == 0x258b80 &&
                    !memcmp(s->data + 0x258c60, (uint8_t[32]){ [0 ... 31] = 0x20 }, 32)) {
                    memset(s->data + 0x258c60, 0x28, 32);
                }
            }
        }
    }
    if (s->sony && !s->sony->seeded && !s->sony->reset_mode &&
        (s->pc == 0x11ae10 || s->pc == 0x1167e0 ||
         s->pc == 0xb3c48 || s->pc == 0xed940 || s->pc == 0xb3d30 ||
         s->pc == 0x1258c0)) {
        sony_bootstrap(s);
        tm5_commit_snap.valid = false;
        tm5_commit_dirty = ~0ULL;
    }
    if (s->pc == s->stop) {
        finish(s, "boundary", 0);
    }
    if (s->steps >= s->budget) {
        finish(s, "budget", 2);
    }
    if (!sony_pc_in_reset_rom(s, s->pc) && (s->pc < s->start || s->pc >= s->end)) {
        finish(s, "unmapped", 2);
    }
    if (s->sony && !s->sony->strict && tp->config_write && tp->guest == 0x47c &&
        (tp->fetched & 0x20) && !qatomic_read(&s->sony->intr) && !s->sony->smi) {
        g_usleep(100);
        return true;
    }
    return tp->out8 || tp->out16 || tp->out32 || tp->in8 || tp->in16 || tp->in32 || tp->pci_write;
}

void HELPER(bundle)(CPUTM5State *s, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
    Delta t;
    bundle_exec(s, &t, a, b, c, d);
}

int tm5_daemon_exec(CPUTM5State *s, const uint8_t *code)
{
    Delta t;

    tm5_daemon_active = true;
    tm5_daemon_status = 0;
    if (sigsetjmp(tm5_daemon_jmp, 0) != 0) {
        tm5_daemon_active = false;
        return tm5_daemon_status;
    }
    for (;;) {
        uint32_t pc = s->pc;
        if (unlikely(pc < s->start || pc + 8 > s->end)) {
            finish(s, "unmapped", 2);
        }
        uint32_t a = ldl_le_p(code + pc);
        uint32_t b = ldl_le_p(code + pc + 4);
        uint32_t c = 0, d = 0;
        if (!(b & 0x60000000U) && pc + 16 <= s->end) {
            c = ldl_le_p(code + pc + 8);
            d = ldl_le_p(code + pc + 12);
        }
        bundle_exec(s, &t, a, b, c, d);
    }
}

void HELPER(run_sony)(CPUTM5State *s)
{
    CPUState *cs = env_cpu(s);
    uint8_t *code = s->sony->code;
    Delta t;

    if (unlikely(s->sony->mbr_post_reset)) {
        SonyTM5 *v = s->sony;
        v->mbr_post_reset = false;
        BQL_LOCK_GUARD();
        cpu_outb(0x20, 0x11); cpu_outb(0x21, 0x08); cpu_outb(0x21, 0x04); cpu_outb(0x21, 0x01);
        cpu_outb(0xa0, 0x11); cpu_outb(0xa1, 0x70); cpu_outb(0xa1, 0x02); cpu_outb(0xa1, 0x01);
        cpu_outb(0x21, 0xb8);
        cpu_outb(0xa1, 0xbf);
        PCIDevice *ide = pci_find_device(v->pci, 0, PCI_DEVFN(0x10, 0));
        if (ide) {
            pci_default_write_config(ide, 0x40, 0x80008000, 4);
            pci_default_write_config(ide, 0x20, 0x1401, 4);
            pci_default_write_config(ide, 0x04, 0x0005, 2);
        }
    }

    if (unlikely(qemu_shutdown_requested_get())) {
        cs->halted = true;
        cs->exception_index = EXCP_HLT;
        cpu_loop_exit(cs);
    }
    unsigned max_burst = 32768;
    bool ic_on = icount_enabled();
    if (ic_on) {
        cs->neg.can_do_io = true;
        max_burst = MIN(max_burst, (uint32_t)cs->neg.icount_decr.u16.low + 1U);
    }
    unsigned executed = 0;
    bool hit_hlt = false;
    for (unsigned burst = 0; burst < max_burst; burst++) {
        uint32_t pc = s->pc;
        bool in_reset_rom = unlikely(s->sony->reset_mode) && sony_pc_in_reset_rom(s, pc);
        if (unlikely(!in_reset_rom && (pc < s->start || pc + 8 > s->end))) {
            finish(s, "unmapped", 2);
        }
        uint32_t a, b, c = 0, d = 0;
        if (unlikely(s->sony->reset_mode)) {
            a = sony_fetch_word(s, pc);
            b = sony_fetch_word(s, pc + 4);
            if (!(b & 0x60000000U)) {
                c = sony_fetch_word(s, pc + 8);
                d = sony_fetch_word(s, pc + 12);
            }
        } else {
            a = ldl_le_p(code + pc);
            b = ldl_le_p(code + pc + 4);
            if (!(b & 0x60000000U) && pc + 16 <= s->end) {
                c = ldl_le_p(code + pc + 8);
                d = ldl_le_p(code + pc + 12);
            }
        }
        bool io = bundle_exec(s, &t, a, b, c, d);
        executed++;
        if (unlikely(ic_on && !s->sony->strict && s->pc == 0x1c0678 &&
                     (s->sony->csr[0] & 0x200) && !qatomic_read(&s->sony->intr) &&
                     !s->sony->smi)) {
            hit_hlt = true;
            break;
        }
        if (unlikely(io || ((burst & 1023) == 1023 && qatomic_read(&cs->exit_request)))) {
            if (qemu_shutdown_requested_get()) {
                cs->halted = true;
                cs->exception_index = EXCP_HLT;
                cpu_loop_exit(cs);
            }
            break;
        }
    }
    if (ic_on) {
        if (executed > 1) {
            cs->neg.icount_decr.u16.low -= (executed - 1);
        }
        if (hit_hlt) {
            cs->halted = true;
            cs->exception_index = EXCP_HLT;
            cpu_loop_exit(cs);
        }
    }
}

void tm5_save_vmstate(QEMUFile *f, CPUTM5State *s)
{
    SonyTM5 *v = s->sony;
    uint32_t ntags = v->tags ? g_hash_table_size(v->tags) : 0;

    qemu_put_buffer(f, (const uint8_t *)"TM5M0001", 8);
    qemu_put_buffer(f, (const uint8_t *)s, sizeof(*s));
    qemu_put_buffer(f, (const uint8_t *)v, sizeof(*v));
    qemu_put_be32(f, ntags);
    if (v->tags) {
        GHashTableIter iter;
        gpointer k, val;
        g_hash_table_iter_init(&iter, v->tags);
        while (g_hash_table_iter_next(&iter, &k, &val)) {
            qemu_put_be32(f, GPOINTER_TO_UINT(k));
            qemu_put_be32(f, GPOINTER_TO_UINT(val));
        }
    }
    qemu_put_buffer(f, s->data, s->data_len);
    qemu_put_buffer(f, v->code, s->end);
    qemu_put_buffer(f, v->guest_ram, SONY_GUEST_BACKING_SIZE);
    qemu_put_buffer(f, v->guest_present, SONY_GUEST_BACKING_SIZE >> 2);
    qemu_put_buffer(f, (const uint8_t *)&tm5_commit_snap, sizeof(tm5_commit_snap));
    qemu_put_be64(f, tm5_commit_dirty);
    qemu_put_byte(f, tm5_seg_dirty ? 1 : 0);
    qemu_put_buffer(f, (const uint8_t *)tm5_alias_addr, sizeof(tm5_alias_addr));
    qemu_put_buffer(f, (const uint8_t *)tm5_alias_end, sizeof(tm5_alias_end));
    qemu_put_byte(f, tm5_alias_valid);
    qemu_put_buffer(f, (const uint8_t *)tm5_spec_in16, sizeof(tm5_spec_in16));
    qemu_put_be32(f, tm5_spec_in16_len);
    qemu_put_be32(f, tm5_spec_in16_replay);
}

int tm5_load_vmstate(QEMUFile *f, CPUTM5State *s)
{
    SonyTM5 *v = s->sony;
    uint8_t magic[8];
    if (qemu_get_buffer(f, magic, 8) != 8 || memcmp(magic, "TM5M0001", 8) != 0) {
        return -EINVAL;
    }
    uint8_t *saved_data = s->data;
    uint8_t *saved_rom = s->rom;
    SonyTM5 *saved_sony = s->sony;
    uint8_t *saved_code = v->code;
    uint8_t *saved_gram = v->guest_ram;
    uint8_t *saved_gpres = v->guest_present;
    GHashTable *saved_tags = v->tags;
    GChecksum *saved_path = v->path;
    PCIBus *saved_pci = v->pci;
    AddressSpace *saved_pcimem = v->pci_mem;
    char *saved_save_mbr = v->save_mbr;
    bool saved_trace = v->trace, saved_digest = v->digest, saved_strict = v->strict;

    if (qemu_get_buffer(f, (uint8_t *)s, sizeof(*s)) != sizeof(*s)) {
        return -EIO;
    }
    s->data = saved_data;
    s->rom = saved_rom;
    s->sony = saved_sony;
    if (qemu_get_buffer(f, (uint8_t *)v, sizeof(*v)) != sizeof(*v)) {
        return -EIO;
    }
    v->code = saved_code;
    v->guest_ram = saved_gram;
    v->guest_present = saved_gpres;
    v->remap = NULL;
    v->tags = saved_tags ? saved_tags : g_hash_table_new(g_direct_hash, g_direct_equal);
    g_hash_table_remove_all(v->tags);
    v->path = saved_path;
    v->pci = saved_pci;
    v->pci_mem = saved_pcimem;
    v->save_mbr = saved_save_mbr;
    v->trace = saved_trace;
    v->digest = saved_digest;
    v->strict = saved_strict;

    uint32_t ntags = qemu_get_be32(f);
    for (uint32_t i = 0; i < ntags; i++) {
        uint32_t k = qemu_get_be32(f);
        uint32_t val = qemu_get_be32(f);
        g_hash_table_insert(v->tags, GUINT_TO_POINTER(k), GUINT_TO_POINTER(val));
    }
    if (qemu_get_buffer(f, s->data, s->data_len) != s->data_len ||
        qemu_get_buffer(f, v->code, s->end) != s->end ||
        qemu_get_buffer(f, v->guest_ram, SONY_GUEST_BACKING_SIZE) != SONY_GUEST_BACKING_SIZE ||
        qemu_get_buffer(f, v->guest_present, SONY_GUEST_BACKING_SIZE >> 2) != (SONY_GUEST_BACKING_SIZE >> 2)) {
        return -EIO;
    }
    if (qemu_get_buffer(f, (uint8_t *)&tm5_commit_snap, sizeof(tm5_commit_snap)) != sizeof(tm5_commit_snap)) {
        return -EIO;
    }
    tm5_commit_dirty = qemu_get_be64(f);
    tm5_seg_dirty = qemu_get_byte(f) != 0;
    if (qemu_get_buffer(f, (uint8_t *)tm5_alias_addr, sizeof(tm5_alias_addr)) != sizeof(tm5_alias_addr) ||
        qemu_get_buffer(f, (uint8_t *)tm5_alias_end, sizeof(tm5_alias_end)) != sizeof(tm5_alias_end)) {
        return -EIO;
    }
    tm5_alias_valid = qemu_get_byte(f);
    if (qemu_get_buffer(f, (uint8_t *)tm5_spec_in16, sizeof(tm5_spec_in16)) != sizeof(tm5_spec_in16)) {
        return -EIO;
    }
    tm5_spec_in16_len = qemu_get_be32(f);
    tm5_spec_in16_replay = qemu_get_be32(f);
    fprintf(stderr, "Loaded TM5 VMState snapshot (pc=%08x bundles=%" PRIu64 ")\n",
            s->pc, s->steps);
    return 0;
}
