/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Recovered TM5 integer bundles. Evaluate against old state before publication. */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "fpu/softfloat.h"
#include "cpu.h"
#include "exec/helper-proto.h"
#include "accel/tcg/cpu-loop.h"
#include "system/runstate.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/ioport.h"
#include "hw/intc/i8259.h"

#define NOP 0x14b00000
#define VALID 16
#define Z 1
#define S 2
#define C 4
#define O 8

typedef struct Delta {
    uint32_t r[64], flags, pc, addr, value;
    uint64_t writes;
    bool store, store64;
    bool guest_store;
    uint8_t missing[2];
    uint32_t high;
    uint32_t publish;
    uint32_t tag_address, tag_value;
    bool tag_write, tag_clear;
    uint32_t pci_address, pci_value;
    uint8_t pci_enable;
    bool pci_write;
    bool link_valid;
    bool from;
    uint32_t link;
    unsigned csr, local;
    bool csr_write, local_write, fetch, divide;
    bool parallel_flags;
    uint32_t parallel_flags_value;
    bool wide_out, config_read, config_write;
    bool dram_read, dram_write;
    bool descriptor_read, descriptor_load;
    uint32_t descriptor_low;
    uint64_t dram_value;
    uint32_t idle, iram_index, iram_base, iram_length;
    uint32_t csr_value, guest, width, fetched, mem_k, mem_atom;
    uint64_t local_value;
    bool wide_write;
    unsigned wide_index;
    uint64_t wide_value;
    uint16_t wide_high;
    bool out8, in8;
    bool out16, in16, out32, in32;
    uint32_t port_dword;
    uint16_t port_word;
    uint8_t rtc;
    uint16_t port;
} Delta;

static G_NORETURN void finish(CPUTM5State *s, const char *reason, int status)
{
    CPUState *cs = env_cpu(s);
    bool first = true;
    int i;

    printf("{\"stop\":\"%s\",\"pc\":%u,\"bundles\":%u,\"commits\":%u,"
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
               g_checksum_get_string(v->path), v->installed,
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

static uint32_t reg(CPUTM5State *s, unsigned r)
{
    if (r == 63) {
        return 0;
    }
    if (!(s->initialized & (1ULL << r))) {
        finish(s, "uninitialized-register", 2);
    }
    return s->r[r];
}

static void put(CPUTM5State *s, Delta *t, unsigned r, uint32_t v)
{
    if (r == 62) {
        return;
    }
    if (r == 63 || (t->writes & (1ULL << r))) {
        finish(s, "destination", 2);
    }
    t->writes |= 1ULL << r;
    t->r[r] = v;
}

static uint32_t read_link(CPUTM5State *s)
{
    if (!s->link_valid) {
        finish(s, "uninitialized-link", 2);
    }
    return s->link;
}

static void write_link(CPUTM5State *s, Delta *t, uint32_t value)
{
    if (t->link_valid) {
        finish(s, "link-collision", 2);
    }
    t->link_valid = true;
    t->link = value;
}

static void compare(CPUTM5State *s, Delta *t, uint32_t a, uint32_t b)
{
    uint32_t v = a - b;

    if (t->flags) {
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

    if (w == NOP || w == 0x14800003 || w == 0x118fffff) {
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
        if (s->sony && x == 17 && addr >= 0xfff80000) {
            /* N ab608 reads the selected CMS bank's footer through the
             * native X-Bus alias. The x86 top alias selects Phoenix. */
            off = addr - 0xfff80000;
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

    if (s->sony && (w & 0x800000) &&
        (type == 0x80 || type == 0x82 || w == 0x81800104 || type == 0xa4 || type == 0xa8 ||
         type == 0xaa || type == 0xae || type == 0xb2 || type == 0xb8 || type == 0xba ||
         type == 0xbc || type == 0xbe || type == 0xe6 || type == 0xe8 || type == 0xea || type == 0xec ||
         type == 0xee || type == 0xf8 || type == 0xfc || type == 0xfe)) {
        if (s->sony->iram_cursor || (target & ~0x1fffU) != s->sony->iram_base) {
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
            take = cc == 2 ? (s->flags & C) : cc < 8 ? (s->flags & (cc == 7 ? C | Z : Z)) :
                   cc == 9 ? (s->flags & S) : lt || ((cc & 2) && (s->flags & Z));
            if (take == !!(cc & 1)) {
                return;
            }
        }
        if (w >> 29 == 7 && !sony_condition(s, cc)) {
            return;
        }
        if (w >> 24 == 0x82) {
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
        t->pc = read_link(s);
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
        fprintf(stderr, "longrun-resume %08x %08x\n", s->pc, t->pc);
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
    } else if (s->sony && s->pc >= s->sony->pool_base && s->pc < s->sony->pool_end &&
               ((w & 0xfd800000) == 0xe9000000 ||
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
               (w & 0xfd800000) == 0xa9000000) {
        if (!(s->flags & VALID)) {
            finish(s, "uninitialized-flags", 2);
        }
        t->from = true;
        if (!!(s->flags & Z) != (cc & 1)) {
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

void HELPER(bundle)(CPUTM5State *s, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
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
    Delta t = { .pc = s->pc + (form == 0 ? 16 : 8),
                .mem_k = form <= 1 ? ((form ? b : d) & 3) : 0,
                .mem_atom = form <= 1 ? (form ? b : d) : 0 };
    int i;

    if (s->pc < s->start || t.pc > s->end) {
        finish(s, "unmapped", 2);
    }
    if (s->sony && t.pc > SONY_IRAM + 0x2000 &&
        (s->pc < s->sony->pool_base || t.pc > s->sony->pool_end ||
         !s->sony->published[(s->pc - SONY_WARM_BASE) / 32] ||
         !s->sony->published[(t.pc - 1 - SONY_WARM_BASE) / 32])) {
        finish(s, "uninstalled-code", 2);
    }
    if (s->sony && s->pc >= SONY_IRAM && s->pc < SONY_IRAM + 0x2000 &&
        (s->sony->iram_cursor || t.pc > SONY_IRAM + s->sony->iram_length)) {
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
        uint32_t from = unassigned || constraint ? s->pc : reg(s, 36);
        if (unassigned && (v->output.ip + 8 != from ||
                           reg(s, 7) != reg(s, 28) || reg(s, 10) ||
                           reg(s, 26) != reg(s, 28) + 4 || reg(s, 11) != 0x70d90 ||
                           reg(s, 8) != 0x566a || v->output.from != v->csr[59])) {
            finish(s, "memory-probe-context", 2);
        }
        if (s->pending || v->mode != 0x1ffd || v->local[0xa4] != v->ext[48] ||
            from < v->pool_base || from >= v->pool_end ||
            (!unassigned && !constraint && from != v->csr[59]) ||
            v->output.ip > from || from - v->output.ip > 256) {
            finish(s, "output-context", 2);
        }
        memcpy(s->r, v->output.r, sizeof(s->r));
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
        put(s, &t, 48, constraint ? 15 : 30);
        t.pc = 0x11a8a0;
        fprintf(stderr, "trap %08x %08x %08x %d\n", s->pc, v->output.ip, t.pc,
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
        s->initialized = v->lookup.initialized;
        s->flags = v->lookup.flags;
        s->link = v->lookup.link;
        s->link_valid = v->lookup.link_valid;
        v->local[0x65] = v->lookup.count;
        v->ext[59] = 0x040008b8;
        v->ext[56] = 0x04000940;
        v->lookup.valid = false;
        put(s, &t, 48, 23);
        t.pc = 0x11a8a0;
        fprintf(stderr, "trap %08x %08x %08x 23\n", s->pc, SONY_IRAM + 0x8b8, t.pc);
        goto publish;
    }
    if (form != 1) {
        alu(s, &t, b & 0x1fffffff, false, &literal, a);
    }
    if (second) {
        alu(s, &t, form ? a : c, true, &literal, 0);
    }
    if (literal && a != NOP && (!s->sony || a) &&
        !(s->sony && s->pc >= s->sony->pool_base && s->pc < s->sony->pool_end && a == 0xdeadbabe)) {
        finish(s, "unconsumed-literal", 2);
    }
    if (form == 0 || form == 1) {
        lsu(s, &t, form ? b & 0x1fffffff : d & 0x7fffffff);
        if ((t.dram_read || t.dram_write) && !commit) {
            finish(s, "dram-access", 2);
        }
        if (t.publish && !commit) {
            finish(s, "sync-pending", 2);
        }
    }
    if (form == 3 || (form == 0 && (b >> 31))) {
        branch(s, &t, a);
    }

publish:
    /* No effect is published before all slots have succeeded. */
    if (s->sony) {
        sony_publish(s, &t, a, b, c, d, form ? 8 : 16);
    }
    for (i = 0; i < 62; i++) {
        if (t.writes & (1ULL << i)) {
            s->r[i] = t.r[i];
        }
    }
    s->initialized |= t.writes;
    if (t.link_valid) {
        s->link = t.link;
        s->link_valid = true;
    }
    s->pc = t.pc;
    s->steps++;
    if (t.flags) {
        s->flags = t.flags;
    }
    if (t.store) {
        s->addr[s->pending] = t.addr;
        s->missing[s->pending] = t.missing[0];
        s->value[s->pending++] = t.value;
        if (t.store64) {
            s->addr[s->pending] = t.addr + 4;
            s->missing[s->pending] = t.missing[1];
            s->value[s->pending++] = t.high;
        }
    }
    if (commit) {
        for (i = 0; i < s->pending; i++) {
            if (s->sony && (s->addr[i] & 0x40000000U)) {
                /* VGA writes are MMIO, delivered in order only at commit. */
                MemTxResult tx;
                uint8_t bytes[4];
                stl_le_p(bytes, s->value[i]);
                {
                    BQL_LOCK_GUARD();
                    tx = address_space_write(s->sony->pci_mem, s->addr[i] & 0x3fffffff,
                                             MEMTXATTRS_UNSPECIFIED, bytes, s->missing[i]);
                }
                if (tx != MEMTX_OK) {
                    finish(s, "vga-store", 2);
                }
            } else if (s->sony && (s->addr[i] & 0x80000000U)) {
                QEMU_LOCK_GUARD(&s->sony->guest_lock);
                g_hash_table_insert(s->sony->guest_words, GUINT_TO_POINTER(s->addr[i]),
                                    GUINT_TO_POINTER(s->value[i]));
                gpointer mask = GUINT_TO_POINTER(s->addr[i] + 1);
                if (s->missing[i]) {
                    g_hash_table_insert(s->sony->guest_words, mask, GUINT_TO_POINTER(s->missing[i]));
                } else {
                    g_hash_table_remove(s->sony->guest_words, mask);
                }
            } else {
                stl_le_p(s->data + s->addr[i], s->value[i]);
            }
        }
        s->pending = 0;
        s->commits++;
        if (s->sony && s->pc >= s->sony->pool_base && s->pc < s->sony->pool_end) {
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
    if (s->sony && !s->sony->seeded && (s->pc == 0x11ae10 || s->pc == 0x1167e0 ||
         s->pc == 0xb3c48 || s->pc == 0xed940 || s->pc == 0xb3d30 ||
         s->pc == 0x1258c0)) {
        sony_bootstrap(s);
    }
    if (s->pc == s->stop) {
        finish(s, "boundary", 0);
    }
    if (s->steps >= s->budget) {
        finish(s, "budget", 2);
    }
    if (s->pc < s->start || s->pc >= s->end) {
        finish(s, "unmapped", 2);
    }
}
