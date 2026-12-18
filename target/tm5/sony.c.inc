/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Sony CMS integer, local instruction store and identity-mapped guest ROM. */
#include "hw/vaio.h"
#include "hw/pci/pci_host.h"
#include "qemu/main-loop.h"
#include "ui/input.h"
static bool sony_condition(CPUTM5State *s, unsigned cc)
{
    uint32_t f = s->sony->csr[0];
    bool take;

    if (!s->sony->csr_valid[0]) {
        finish(s, "unmodeled-csr", 2);
    }
    switch (cc & ~1) {
    case 0:
        take = (f & 2048) != 0;
        break;
    case 2:
        take = f & 1;
        break;
    case 4:
        take = f & 64;
        break;
    case 6:
        take = f & 65;
        break;
    case 8:
        take = (f & 128) != 0;
        break;
    case 10:
        take = f & 4;
        break;
    case 12:
    case 14:
        take = (!!(f & 128) != !!(f & 2048)) || ((cc & 2) && (f & 64));
        break;
    default:
        finish(s, "condition", 2);
    }
    return take != (cc & 1);
}

static uint32_t sony_page_address(CPUTM5State *s, Delta *t, uint32_t addr);

static inline void sony_trap(Delta *t, uint32_t vec, uint32_t addr)
{
    if (!t->trap) {
        t->trap = true;
        t->trap_vec = vec;
        t->trap_addr = addr;
    }
}

static inline void sony_put_wide(Delta *t, unsigned idx, uint64_t val, uint16_t high)
{
    if (t->wide_write) {
        t->wide_write2 = true;
        t->wide_index2 = idx;
        t->wide_value2 = val;
        t->wide_high2 = high;
    } else {
        t->wide_write = true;
        t->wide_index = idx;
        t->wide_value = val;
        t->wide_high = high;
    }
}

static inline uint32_t sony_keep(CPUTM5State *s, unsigned d, uint32_t mask)
{
    if (!s->sony->strict && d < 62 && (s->initialized & (1ULL << d))) {
        return s->r[d] & ~mask;
    }
    return d < 8 ? reg(s, d) & ~mask : 0;
}

static inline uint64_t sony_clock_base(CPUTM5State *s)
{
    SonyTM5 *v = s->sony;
    if (!v->strict) {
        return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                        867000000ULL, NANOSECONDS_PER_SECOND);
    }
    return s->steps - v->clock_origin;
}

static uint32_t sony_ext62_temp = 0;

static inline uint64_t sony_clock_pair(CPUTM5State *s, unsigned chan, unsigned half, bool with_off)
{
    SonyTM5 *v = s->sony;
    if (v->strict) {
        return sony_clock_base(s) + (with_off ? v->clock_offset : 0);
    }
    static uint64_t latch_val[3];
    static uint64_t latch_step[3];
    static uint8_t latch_mask[3];
    uint8_t bit = 1U << half;
    if ((latch_mask[chan] & bit) || s->steps - latch_step[chan] > 64) {
        uint64_t now = sony_clock_base(s);
        if (now < latch_val[chan]) {
            now = latch_val[chan];
        }
        latch_val[chan] = now;
        latch_step[chan] = s->steps;
        latch_mask[chan] = bit;
    } else {
        latch_mask[chan] |= bit;
    }
    return latch_val[chan];
}

static bool sony_alu(CPUTM5State *s, Delta *t, uint32_t w, bool slot1,
                     bool *has_literal, uint32_t literal)
{
    SonyTM5 *v = s->sony;
    unsigned op = w >> 20, d = (w >> 14) & 63;
    unsigned x = (w >> 8) & 63, y = (w >> 2) & 63;
    unsigned k = w & 3;
    uint32_t a, b;
    bool test;
    bool generated = s->pc >= v->pool_base && s->pc < v->pool_end;

    if (generated && op == 0x06b) {
        if ((reg(s, 32) >> 12) != (w & 0xfffff)) {
            if (!v->strict) {
                sony_trap(t, 31, 0);
                return true;
            }
            finish(s, "page-check", 2);
        }
        return true;
    }
    if ((op == 0x043 || op == 0x083) && d < 6 &&
        (!v->strict || (w & 255) < (generated ? 64 : 32))) {
        uint64_t off = reg(s, x);
        uint32_t lim = v->csr[24 + d];
        bool expand_down = !v->strict && ((v->ext[16 + d] & 0x000cU) == 0x0004U);
        bool bad = !v->csr_valid[24 + d] ||
            (expand_down ? (off <= lim || off + (w & 255) > ((v->ext[16 + d] & 0x4000U) ? UINT32_MAX : 0xffffU))
                         : (off + (w & 255) > lim));
        if (bad) {
            if (!v->strict) {
                sony_trap(t, d == 2 ? 12 : 13, 0);
                return true;
            }
            finish(s, "guest-limit", 2);
        }
        return true;
    }
    if (generated && k == 2 && ((op == 0x030 && (d == 13 || d == 25)) ||
                                (op == 0x038 && d == 13))) {
        if ((reg(s, y) & 65535) + (op == 0x038) > (reg(s, x) & 65535)) {
            if (!v->strict) {
                sony_trap(t, d, 0);
                return true;
            }
            finish(s, "guest-limit", 2);
        }
        return true;
    }
    if (generated && ((d < 8 && (w & ~0x1c000U) == 0x0da03f01) ||
                      (!v->strict && (op == 0x0da || op == 0x0db) && x == 63 && (w & 255) == 1))) {
        /* G 56c55 and ECC3C load DI/BX with 8000h; 0db loads 80000000h from r63. */
        if (op == 0x0db) {
            put(s, t, d, 0x80000000U);
        } else {
            put(s, t, d, sony_keep(s, d, 65535U) | 0x8000U);
        }
        return true;
    }
    if (generated && op >= 0x0e1 && op <= 0x0e3 && !(w & 255)) {
        uint32_t mask = op == 0x0e1 ? 255 : op == 0x0e2 ? 65535 : UINT32_MAX;
        put(s, t, d, (~reg(s, x) & mask) | (op < 0x0e3 ? sony_keep(s, d, mask) : 0));
        return true;
    }
    if (generated && op == 0x1f3 && d == 62 && !slot1 &&
        *has_literal && (w & 1) && (w & 255) <= 31) {
        *has_literal = false;
        compare(s, t, reg(s, x), literal);
        return true;
    }

    if (op < 0x200) {
        if (op == 0x068 || op == 0x038 || op == 0x095 ||
            (op & ~15U) == 0x0d0 || op == 0x097) {
            goto div_shift_ops;
        }
        if (op == 0x1c0 && !k) {
            goto dynamic_ops;
        }
        goto low_ops;
    }

    if (slot1 && ((s->pc == 0xb3b10 && w == 0x743b4002) ||
                  (s->pc == 0xb4e30 && w == 0x7439c002) ||
                  (s->pc == 0xb3b40 && w == 0x74300003))) {
        uint64_t ticks = sony_clock_pair(s, 0, k == 2 ? 0 : 1, true);
        put(s, t, d, k == 2 ? ticks % 1000000000 : ticks / 1000000000);
        return true;
    }
    if (slot1 && ((s->pc == 0xb3b58 && w == 0x74b0010f) ||
                  (s->pc == 0xb3b60 && w == 0x74b0290e))) {
        t->csr_write = true;
        t->csr = 320 + (w & 255);
        t->csr_value = reg(s, x);
        return true;
    }
    if (slot1 && v->reset_mode &&
        ((s->pc == 0x03ffe000U && w == 0x74b02910U) ||
         (s->pc == SONY_IRAM + 16 && w == 0x74b02a10U))) {
        if (v->reset_iram_image != 5) {
            finish(s, "reset-control", 2);
        }
        t->reset_ctrl74b_write = true;
        t->reset_ctrl74b_val = reg(s, x);
        return true;
    }
    if (slot1 && op == 0x740 && !x && k == 3 && reg(s, y) == 0x7f8 &&
        reg(s, d) == 0) {
        /* Explicit selector fixture (0 in seeded mode, reset_selector in cold reset). */
        put(s, t, d, v->reset_mode ? v->reset_selector : 0);
        return true;
    }

    if (slot1 && ((w == 0x30b0000e && (s->pc == 0x9a930 || s->pc == 0x174988 ||
        s->pc == 0x174ad8 || s->pc == 0x174df8 || s->pc == 0x174e68 ||
        (v->reset_mode && (s->pc == 0x4cdc8 || s->pc == 0x4cf18 ||
                           s->pc == 0x4d088 || s->pc == 0x4d0f8 ||
                           s->pc == 0x4d238 || s->pc == 0x4d2a8)))) ||
        (!v->strict && op == 0x30b))) {
        return true;
    }
    if (!v->strict && (op == 0x3d8 || op == 0x3dc) && d == 0 && x == 0 && y < 32 && k == 0) {
        /* x87 FXAM classification on floatx80 register y -> fp_status C3/C2/C1/C0. */
        uint64_t sig = v->wide[y];
        uint16_t hi = v->wide_high[y];
        uint16_t exp = hi & 0x7fffU;
        uint16_t sign = (hi & 0x8000U) ? 0x0200U : 0;
        uint16_t cc;
        if (exp == 0x7fffU) {
            if (sig == (1ULL << 63)) {
                cc = 0x0500U; /* Infinity (C2 | C0) */
            } else if (sig >> 63) {
                cc = 0x0100U; /* NaN (C0) */
            } else {
                cc = 0x0000U; /* Unsupported */
            }
        } else if (exp == 0) {
            cc = (sig == 0) ? 0x4000U : 0x4400U; /* Zero (C3) or Denormal (C3 | C2) */
        } else {
            cc = (sig >> 63) ? 0x0400U : 0x0000U; /* Normal (C2) or Unnormal */
        }
        t->local_write = true;
        t->local = 1102;
        t->local_value = (v->fp_status & ~0x47000000U) | ((uint32_t)(cc | sign) << 16);
        return true;
    }
    if (slot1 && w == 0x56b0350e) {
        t->csr_write = true;
        t->csr = 192 + 53;
        t->csr_value = 14;
        return true;
    }
    if (slot1 && ((s->pc == 0x11ba30 && w == 0x3b000000) ||
                  (s->pc == 0x11ba50 && w == 0x32000004) ||
                  (s->pc == 0x11ba70 && w == 0x3d000000))) {
        float_status status = { 0 };
        floatx80 lhs = make_floatx80(v->wide_high[0], v->wide[0]);
        floatx80 result;

        if (!v->wide_valid[0] || (op == 0x320 && !v->wide_valid[1]) ||
            (v->fp_control & 0xf00) != 0x300) {
            finish(s, "timestamp-input", 2);
        }
        if (op == 0x3b0) {
            result = int64_to_floatx80(v->wide[0], &status);
        } else if (op == 0x320) {
            floatx80 rhs = make_floatx80(v->wide_high[1], v->wide[1]);
            result = floatx80_mul(lhs, rhs, &status);
        } else {
            result = make_floatx80(0, floatx80_to_int64(lhs, &status));
        }
        if (get_float_exception_flags(&status) & ~float_flag_inexact) {
            finish(s, "timestamp-conversion", 2);
        }
        t->wide_write = true;
        t->wide_index = 0;
        t->wide_value = result.low;
        t->wide_high = result.high;
        return true;
    }
    if (slot1 && ((s->pc == 0x122c48 && w == 0x3a86806c) ||
                  (s->pc == 0x122c50 && w == 0x3b050054) ||
                  (s->pc == 0x122c68 && w == 0x32049f68) ||
                  (s->pc == 0x122c70 && w == 0x3204d45c) ||
                  (s->pc == 0x122c90 && w == 0x3284524c) ||
                  (s->pc == 0x122cb0 && w == 0x38840044))) {
        float_status status = { 0 };
        floatx80 result, lhs, rhs;

        if (v->fp_control != 0x340 || !v->wide_valid[y] ||
            (x && !v->wide_valid[x])) {
            finish(s, "calibration-input", 2);
        }
        lhs = make_floatx80(v->wide_high[x], v->wide[x]);
        rhs = make_floatx80(v->wide_high[y], v->wide[y]);
        if (op == 0x3a8 || op == 0x3b0) {
            if (rhs.high || rhs.low > INT32_MAX) {
                finish(s, "calibration-integer", 2);
            }
            result = int32_to_floatx80(rhs.low, &status);
        } else if (op == 0x388) {
            int32_t val = floatx80_to_int32(rhs, &status);
            if (val < 0 || (get_float_exception_flags(&status) & float_flag_invalid)) {
                finish(s, "calibration-result", 2);
            }
            result = make_floatx80(0, val);
        } else if (op == 0x320) {
            result = floatx80_mul(lhs, rhs, &status);
        } else {
            if (!rhs.high) {
                finish(s, "calibration-divisor", 2);
            }
            result = floatx80_div(lhs, rhs, &status);
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = result.low;
        t->wide_high = result.high;
        return true;
    }
    if (slot1 && (w == 0x3a824030 || w == 0x3a82802c ||
                  (w == 0x32820928 && s->pc == 0x126600))) {
        float_status status = { 0 };
        floatx80 result;
        if (!v->wide_valid[y] || (op == 0x328 && !v->wide_valid[x])) {
            finish(s, "wide-input", 2);
        }
        if (op == 0x3a8) {
            if (!v->wide[y] || v->wide[y] > INT32_MAX || v->wide_high[y]) {
                finish(s, "extended-input", 2);
            }
            result = int32_to_floatx80(v->wide[y], &status);
        } else {
            floatx80 num = make_floatx80(v->wide_high[x], v->wide[x]);
            floatx80 den = make_floatx80(v->wide_high[y], v->wide[y]);
            if (!num.high || !den.high) {
                finish(s, "extended-input", 2);
            }
            result = floatx80_div(num, den, &status);
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = result.low;
        t->wide_high = result.high;
        return true;
    }
    if (!v->strict && slot1 && !k && d < 32 && x < 32 && y < 32 &&
        (op == 0x320 || op == 0x324 || op == 0x328 || op == 0x32c ||
         op == 0x340 || op == 0x344 || op == 0x348 || op == 0x34c ||
         op == 0x350 || op == 0x354 || op == 0x358 || op == 0x35c ||
         op == 0x360 || op == 0x364 || op == 0x368 || op == 0x36c ||
         op == 0x380 || op == 0x384 || op == 0x388 || op == 0x38c ||
         op == 0x390 || op == 0x394 || op == 0x398 || op == 0x39c ||
         op == 0x3a0 || op == 0x3a4 || op == 0x3a8 || op == 0x3ac ||
         op == 0x3b0 || op == 0x3b4 || op == 0x3b8 || op == 0x3bc ||
         op == 0x3c0 || op == 0x3c4 || op == 0x3c8 || op == 0x3cc ||
         op == 0x3d0 || op == 0x3d4 || op == 0x3e8 || op == 0x3ec)) {
        static const FloatRoundMode rmodes[4] = {
            float_round_nearest_even, float_round_down,
            float_round_up, float_round_to_zero,
        };
        static const FloatX80RoundPrec precs[4] = {
            floatx80_precision_s, floatx80_precision_x,
            floatx80_precision_d, floatx80_precision_x,
        };
        float_status status = { 0 };
        set_float_default_nan_pattern(0b11000000, &status);
        set_float_2nan_prop_rule(float_2nan_prop_x87, &status);
        set_float_rounding_mode(rmodes[(v->fp_control >> 10) & 3], &status);
        if (op & 4U) {
            set_floatx80_rounding_precision(precs[(v->fp_control >> 8) & 3], &status);
        }
        floatx80 lhs = make_floatx80(v->wide_high[x], v->wide[x]);
        floatx80 rhs = make_floatx80(v->wide_high[y], v->wide[y]);
        floatx80 result;
        if (op == 0x358 || op == 0x35c || op == 0x368 || op == 0x36c) {
            FloatRelation rel = (op == 0x368 || op == 0x36c) ?
                floatx80_compare_quiet(lhs, rhs, &status) :
                floatx80_compare(lhs, rhs, &status);
            uint32_t cc = rel == float_relation_equal ? 0x4000U :
                          rel == float_relation_less ? 0x0100U :
                          rel == float_relation_greater ? 0x0000U : 0x4500U;
            t->local_write = true;
            t->local = 1102;
            t->local_value = (v->fp_status & ~0x47000000U) | (cc << 16);
            return true;
        }
        switch (op & ~4U) {
        case 0x320:
            result = floatx80_mul(lhs, rhs, &status);
            break;
        case 0x328:
            result = floatx80_div(lhs, rhs, &status);
            break;
        case 0x340:
            result = floatx80_add(lhs, rhs, &status);
            break;
        case 0x348:
            result = floatx80_sub(lhs, rhs, &status);
            break;
        case 0x350:
            result = make_floatx80((lhs.high & 0x7fffU) | (rhs.high & 0x8000U), lhs.low);
            break;
        case 0x360:
            result = make_floatx80((lhs.high & 0x7fffU) | ((rhs.high ^ 0x8000U) & 0x8000U), lhs.low);
            break;
        case 0x3e8:
            result = floatx80_sqrt(rhs, &status);
            break;
        case 0x380:
            result = make_floatx80(0, (uint16_t)floatx80_to_int32_round_to_zero(rhs, &status));
            break;
        case 0x388:
            result = make_floatx80(0, (uint32_t)floatx80_to_int32_round_to_zero(rhs, &status));
            break;
        case 0x390:
            result = make_floatx80(0, (uint64_t)floatx80_to_int64_round_to_zero(rhs, &status));
            break;
        case 0x3a0:
            result = int32_to_floatx80((int16_t)v->wide[y], &status);
            break;
        case 0x3a8:
            result = int32_to_floatx80((int32_t)v->wide[y], &status);
            break;
        case 0x3b0:
            result = int64_to_floatx80((int64_t)v->wide[y], &status);
            break;
        case 0x3c0:
            result = make_floatx80(0, (uint16_t)floatx80_to_int32(rhs, &status));
            break;
        case 0x3c8:
            result = make_floatx80(0, (uint32_t)floatx80_to_int32(rhs, &status));
            break;
        case 0x3d0:
            result = make_floatx80(0, (uint64_t)floatx80_to_int64(rhs, &status));
            break;
        case 0x398:
            result = make_floatx80(0, (uint32_t)floatx80_to_float32(rhs, &status));
            break;
        case 0x3b8:
            result = make_floatx80(0, (uint64_t)floatx80_to_float64(rhs, &status));
            break;
        default:
            return false;
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = result.low;
        t->wide_high = result.high;
        return true;
    }
    if (slot1 && op == 0xad0 && !k &&
        ((!v->strict && d < 32 && x < 32 && y < 32) ||
         (!x && (v->iram_base == 0x2000 || v->iram_base == 0x4000) &&
          d >= 8 && d < 16 && y >= 8 && y < 16))) {
        if (v->strict && !v->wide_valid[y]) {
            finish(s, "wide-input", 2);
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = v->wide[y];
        t->wide_high = v->wide_high[y];
        return true;
    }
    if (!v->strict && slot1 && d < 32 && x < 32 && y < 32 &&
        (op == 0x808 || op == 0x810 || op == 0x818 || op == 0x820 ||
         op == 0x828 || op == 0x830 || op == 0x848 || op == 0x850 ||
         op == 0x858 || op == 0x880 || op == 0x888 || op == 0x900 ||
         op == 0x908 || op == 0x910 || op == 0x918 || op == 0x940 ||
         op == 0x948 || op == 0x950 || op == 0xa80 || op == 0xa88 ||
         op == 0xaa0 || op == 0xaa8 || op == 0xab0 || op == 0xac0 ||
         op == 0xac8 || op == 0xae8 || op == 0xaf0 || op == 0xaf8 ||
         op == 0xb40 || op == 0xb48 || op == 0xb50)) {
        uint64_t vx = v->wide[x], vy = v->wide[y], res = 0;
        switch (op) {
        case 0xa80: res = 0; break;
        case 0xa88: res = ~(vx | vy); break;
        case 0xaa0: res = vx & ~vy; break;
        case 0xaa8: res = ~vy; break;
        case 0xab0: res = vx ^ vy; break;
        case 0xac0: res = vx & vy; break;
        case 0xac8: res = ~(vx ^ vy); break;
        case 0xae8: res = vx | ~vy; break;
        case 0xaf0: res = vx | vy; break;
        case 0xaf8: res = ~0ULL; break;
        case 0xb40: res = vy >= 64 ? 0 : (vx << vy); break;
        case 0xb48: res = vy >= 64 ? 0 : (vx >> vy); break;
        case 0xb50: res = (uint64_t)((int64_t)vx >> (vy >= 63 ? 63 : vy)); break;
        case 0x808:
        case 0x848: {
            unsigned bits = 8U << (k - 1);
            uint64_t mask = (1ULL << bits) - 1;
            for (unsigned i = 0; i < 64; i += bits) {
                uint64_t ex = (vx >> i) & mask, ey = (vy >> i) & mask;
                uint64_t er = (op == 0x808 ? (ex + ey) : (ex - ey)) & mask;
                res |= er << i;
            }
            break;
        }
        case 0x810:
        case 0x850: {
            unsigned bits = k == 1 ? 8 : 16;
            int32_t lo = -(1 << (bits - 1)), hi = (1 << (bits - 1)) - 1;
            uint64_t mask = (1ULL << bits) - 1;
            for (unsigned i = 0; i < 64; i += bits) {
                int32_t ex = bits == 8 ? (int8_t)(vx >> i) : (int16_t)(vx >> i);
                int32_t ey = bits == 8 ? (int8_t)(vy >> i) : (int16_t)(vy >> i);
                int32_t er = op == 0x810 ? (ex + ey) : (ex - ey);
                if (er < lo) { er = lo; } else if (er > hi) { er = hi; }
                res |= ((uint64_t)er & mask) << i;
            }
            break;
        }
        case 0x818:
        case 0x858: {
            unsigned bits = k == 1 ? 8 : 16;
            uint32_t hi = (1U << bits) - 1;
            for (unsigned i = 0; i < 64; i += bits) {
                uint32_t ex = (uint32_t)((vx >> i) & hi);
                uint32_t ey = (uint32_t)((vy >> i) & hi);
                uint32_t er = op == 0x818 ? (ex + ey > hi ? hi : ex + ey)
                                          : (ex > ey ? ex - ey : 0);
                res |= (uint64_t)er << i;
            }
            break;
        }
        case 0x820:
        case 0x828:
            for (unsigned i = 0; i < 64; i += 16) {
                int32_t p = (int32_t)(int16_t)(vx >> i) * (int32_t)(int16_t)(vy >> i);
                uint16_t r = op == 0x820 ? (uint16_t)p : (uint16_t)(p >> 16);
                res |= (uint64_t)r << i;
            }
            break;
        case 0x830:
            for (unsigned i = 0; i < 64; i += 32) {
                int32_t p0 = (int32_t)(int16_t)(vx >> i) * (int32_t)(int16_t)(vy >> i);
                int32_t p1 = (int32_t)(int16_t)(vx >> (i + 16)) * (int32_t)(int16_t)(vy >> (i + 16));
                res |= (uint64_t)(uint32_t)(p0 + p1) << i;
            }
            break;
        case 0x880:
        case 0x888: {
            unsigned bits = 8U << (k - 1);
            uint64_t mask = (1ULL << bits) - 1;
            for (unsigned i = 0; i < 64; i += bits) {
                bool eq;
                if (op == 0x880) {
                    eq = ((vx >> i) & mask) == ((vy >> i) & mask);
                } else {
                    int32_t sx = bits == 8 ? (int8_t)(vx >> i) :
                                 bits == 16 ? (int16_t)(vx >> i) : (int32_t)(vx >> i);
                    int32_t sy = bits == 8 ? (int8_t)(vy >> i) :
                                 bits == 16 ? (int16_t)(vy >> i) : (int32_t)(vy >> i);
                    eq = sx > sy;
                }
                if (eq) {
                    res |= mask << i;
                }
            }
            break;
        }
        case 0x900:
        case 0x908: {
            unsigned bits = 8U << (k - 1);
            unsigned base = op == 0x908 ? 32 : 0;
            uint64_t mask = (1ULL << bits) - 1;
            unsigned n = 32 / bits;
            for (unsigned i = 0; i < n; i++) {
                uint64_t ey = (vy >> (base + i * bits)) & mask;
                uint64_t ex = (vx >> (base + i * bits)) & mask;
                res |= ey << (i * 2 * bits);
                res |= ex << ((i * 2 + 1) * bits);
            }
            break;
        }
        case 0x910:
            if (k == 2) {
                for (unsigned i = 0; i < 4; i++) {
                    int32_t a1 = (int16_t)(vy >> (i * 16));
                    int32_t b1 = (int16_t)(vx >> (i * 16));
                    a1 = a1 < -128 ? -128 : a1 > 127 ? 127 : a1;
                    b1 = b1 < -128 ? -128 : b1 > 127 ? 127 : b1;
                    res |= ((uint64_t)(uint8_t)a1 << (i * 8)) | ((uint64_t)(uint8_t)b1 << (32 + i * 8));
                }
            } else {
                for (unsigned i = 0; i < 2; i++) {
                    int32_t a1 = (int32_t)(vy >> (i * 32));
                    int32_t b1 = (int32_t)(vx >> (i * 32));
                    a1 = a1 < -32768 ? -32768 : a1 > 32767 ? 32767 : a1;
                    b1 = b1 < -32768 ? -32768 : b1 > 32767 ? 32767 : b1;
                    res |= ((uint64_t)(uint16_t)a1 << (i * 16)) | ((uint64_t)(uint16_t)b1 << (32 + i * 16));
                }
            }
            break;
        case 0x918:
            for (unsigned i = 0; i < 4; i++) {
                int32_t a1 = (int16_t)(vy >> (i * 16));
                int32_t b1 = (int16_t)(vx >> (i * 16));
                uint8_t ua = a1 < 0 ? 0 : a1 > 255 ? 255 : (uint8_t)a1;
                uint8_t ub = b1 < 0 ? 0 : b1 > 255 ? 255 : (uint8_t)b1;
                res |= ((uint64_t)ua << (i * 8)) | ((uint64_t)ub << (32 + i * 8));
            }
            break;
        case 0x940:
        case 0x948:
        case 0x950: {
            unsigned bits = k == 2 ? 16 : 32;
            uint64_t mask = (1ULL << bits) - 1;
            for (unsigned i = 0; i < 64; i += bits) {
                uint64_t er = 0;
                if (op == 0x940) {
                    er = vy >= bits ? 0 : (((vx >> i) & mask) << vy) & mask;
                } else if (op == 0x948) {
                    er = vy >= bits ? 0 : (((vx >> i) & mask) >> vy) & mask;
                } else {
                    unsigned c = vy >= bits ? bits - 1 : (unsigned)vy;
                    int32_t sx = bits == 16 ? (int16_t)(vx >> i) : (int32_t)(vx >> i);
                    er = (uint64_t)(sx >> c) & mask;
                }
                res |= er << i;
            }
            break;
        }
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = res;
        t->wide_high = 0xffffU;
        return true;
    }
    if (!v->strict && slot1 && d < 32 && x < 32 &&
        (op == 0x942 || op == 0x943 || op == 0x94a || op == 0x94b ||
         op == 0x952 || op == 0x953 || op == 0xb43 || op == 0xb4b || op == 0xb53)) {
        uint64_t vx = v->wide[x], res = 0;
        unsigned cnt = w & 255U;
        if (op == 0xb43) {
            res = cnt >= 64 ? 0 : (vx << cnt);
        } else if (op == 0xb4b) {
            res = cnt >= 64 ? 0 : (vx >> cnt);
        } else if (op == 0xb53) {
            res = (uint64_t)((int64_t)vx >> (cnt >= 63 ? 63 : cnt));
        } else {
            unsigned bits = (op & 1) ? 32 : 16;
            uint64_t mask = (1ULL << bits) - 1;
            unsigned base = op & ~3U;
            for (unsigned i = 0; i < 64; i += bits) {
                uint64_t er = 0;
                if (base == 0x940) {
                    er = cnt >= bits ? 0 : (((vx >> i) & mask) << cnt) & mask;
                } else if (base == 0x948) {
                    er = cnt >= bits ? 0 : (((vx >> i) & mask) >> cnt) & mask;
                } else {
                    unsigned c = cnt >= bits ? bits - 1 : cnt;
                    int32_t sx = bits == 16 ? (int16_t)(vx >> i) : (int32_t)(vx >> i);
                    er = (uint64_t)(sx >> c) & mask;
                }
                res |= er << i;
            }
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = res;
        t->wide_high = 0xffffU;
        return true;
    }
    if (slot1 && op == 0x350 && !k && x == y && d < 32 && x < 32) {
        if (!v->wide_valid[x]) {
            finish(s, "wide-input", 2);
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = v->wide[x];
        t->wide_high = v->wide_high[x];
        return true;
    }
    if (slot1 && s->pc == 0x96df8 && w == 0xab041248) {
        /* Equal operands on the scratch-clear path preceding 09f. */
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = 0;
        return true;
    }
    if (slot1 && (op == 0x860 || op == 0x868) &&
        (k == 2 || k == 3) && d < 32 && x < 32 && y < 32) {
        if (!v->wide_valid[x] || !v->wide_valid[y]) {
            finish(s, "wide-input", 2);
        }
        t->wide_write = true;
        t->wide_index = d;
        if (op == 0x868) {
            uint64_t mask = k == 2 ? UINT16_MAX : UINT32_MAX;
            t->wide_value = (v->wide[x] & mask) * (v->wide[y] & mask);
        } else {
            t->wide_value = k == 2 ? (uint32_t)((int16_t)v->wide[x] * (int16_t)v->wide[y]) :
                (uint64_t)((int64_t)(int32_t)v->wide[x] * (int32_t)v->wide[y]);
        }
        return true;
    }
div_shift_ops:
    if (op == 0x068 && slot1 && t->divide) {
        return true;
    }
    /* N 98710 handles DIV r/m32 via a restoring loop unrolled for
     * 8, 16 or 32 significant bits. The 068 partner produces remainder. */
    if (((s->pc == 0x98728 || s->pc == 0x98b30) && w == 0x0380280b) ||
        (s->pc == 0x97500 && w == 0x0380280a) ||
        (s->pc == 0x96bd0 && w == 0x03802895)) {
        uint32_t mask = k == 1 ? 255 : k == 2 ? 65535 : UINT32_MAX;
        if (v->strict && (reg(s, y) & mask) >= (reg(s, x) & mask)) {
            finish(s, "divide-range", 2);
        }
        return true;
    }
    if (((s->pc == 0x98740 || s->pc == 0x98b50) && w == 0x09590001) ||
        (s->pc == 0x8e468 && w == 0x09594001) ||
        (s->pc == 0x96bd0 && w == 0x095a8001)) {
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "divide-input", 2);
        }
        a = reg(s, x) & 255;
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~1U) | (a >> 7);
        put(s, t, d, (a << 1) & 255);
        return true;
    }
    if (!v->strict && (op == 0x0d0 || op == 0x0d4 || op == 0x0d8 || op == 0x0dc) && k >= 1 && k <= 3) {
        unsigned bits = 8U << (k - 1);
        uint32_t mask = (1ULL << bits) - 1;
        a = reg(s, x) & mask;
        b = reg(s, y) & mask;
        bool right = (op & 8) != 0;
        uint32_t res = right ? ((a >> 1) | ((b & 1) << (bits - 1))) & mask :
                               ((a << 1) | (b >> (bits - 1))) & mask;
        if (op & 4) {
            uint32_t carry = right ? (a & 1) : (a >> (bits - 1)) & 1;
            uint32_t ovf = ((a ^ res) >> (bits - 1)) & 1;
            t->csr_write = true;
            t->csr = 0;
            t->csr_value = (v->csr[0] & ~0x8d5U) | (!res << 6) | carry |
                           (((res >> (bits - 1)) & 1) << 7) |
                           (!__builtin_parity(res & 255) << 2) | (ovf << 11);
        }
        put(s, t, d, res | (bits < 32 && d < 8 ? reg(s, d) & ~mask : 0));
        return true;
    }
    if ((op & ~7) == 0x0d0 && (op & 3) && (w & 255) == 1 && !slot1 &&
        ((s->pc >= 0x8e470 && s->pc <= 0x8e4a8) ||
         (s->pc >= 0x96bd8 && s->pc <= 0x96c10) ||
         (s->pc >= 0xee570 && s->pc <= 0xee5e8) || (s->pc >= 0xee6d0 && s->pc <= 0xee748) ||
         (s->pc >= 0x98748 && s->pc <= 0x98950) ||
         (s->pc >= 0x98b58 && s->pc <= 0x98b90) ||
         (s->pc >= 0x98d50 && s->pc <= 0x98e48) ||
         (s->pc >= 0x98e88 && s->pc <= 0x98f00) ||
         (s->pc >= 0x97508 && s->pc <= 0x97580) ||
         (!v->strict && (literal >> 20) == 0x068 && (literal & 3) == (op & 3) && !*has_literal))) {
        unsigned width = 8U << ((op & 3) - 1);
        uint32_t mask = (1ULL << width) - 1;
        if (literal >> 20 != 0x068 || (literal & 3) != (op & 3) ||
            *has_literal || !v->csr_valid[0]) {
            finish(s, "divide-pair", 2);
        }
        uint32_t divisor = reg(s, (literal >> 2) & 63) & mask;
        uint64_t rem = reg(s, (literal >> 8) & 63) & mask;
        if (v->strict && rem >= divisor) {
            finish(s, "divide-range", 2);
        }
        rem = 2 * rem + (v->csr[0] & 1);
        unsigned rem_d = (literal >> 14) & 63;
        uint32_t top = s->pc == 0x97580 ? 0xffff0000U : 0;
        uint32_t rem_top = v->strict ? (top ? reg(s, 2) & top : 0)
                                     : (width < 32 && rem_d < 8 ? reg(s, rem_d) & ~mask : 0);
        put(s, t, rem_d, rem_top | (rem >= divisor ? rem - divisor : rem));
        a = reg(s, x) & mask;
        if (op & 4) {
            t->csr_write = true;
            t->csr = 0;
            t->csr_value = (v->csr[0] & ~1U) | (a >> (width - 1));
        }
        uint32_t q_top = v->strict ? (reg(s, 0) & ((s->pc == 0x8e4a8 || s->pc == 0x96c10) ? 0xffffff00U : top))
                                   : (width < 32 && d < 8 ? reg(s, d) & ~mask : 0);
        put(s, t, d, q_top | ((a << 1) & mask) | (rem >= divisor));
        t->divide = true;
        return true;
    }
    if (((s->pc >= 0x174928 && s->pc < 0x174e80) ||
         (v->reset_mode && s->pc >= 0x4cd60 && s->pc < 0x4d340)) && d == x &&
        ((op == 0x097 && ((w & 255) == 1 || (w & 255) == 25)) ||
         (op == 0x0d7 && (w & 255) == 1 && !slot1))) {
        unsigned shift = w & 255;
        uint32_t bit = 0;
        a = reg(s, x);
        if (!v->csr_valid[0] || t->csr_write || ((uint64_t)a >> (33 - shift))) {
            finish(s, "divide-input", 2);
        }
        if (op == 0x0d7) {
            uint32_t divisor;
            uint64_t rem;

            if ((literal >> 20) != 0x068 || (literal & 3) != 3 || *has_literal) {
                finish(s, "divide-pair", 2);
            }
            divisor = reg(s, (literal >> 2) & 63);
            rem = reg(s, (literal >> 8) & 63);
            if (v->strict && (rem >= divisor || divisor > 0x7fffffff)) {
                finish(s, "divide-range", 2);
            }
            rem = rem * 2 + (v->csr[0] & 1);
            bit = rem >= divisor;
            put(s, t, (literal >> 14) & 63, (uint32_t)(bit ? rem - divisor : rem));
            t->divide = true;
        }
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~1U) | (a >> (32 - shift));
        put(s, t, d, (a << shift) | bit);
        return true;
    }
    if (op < 0x200) {
        goto low_ops;
    }
    if (slot1 && w == 0x4ac03af3 &&
        (s->pc == 0x972f0 || s->pc == 0x97348 || s->pc == 0x984e0 || s->pc == 0x98530)) {
        if (!v->csr_valid[0] || t->csr_write || reg(s, y) != 8) {
            finish(s, "scan-flags", 2);
        }
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~64U) | (reg(s, x) & 64);
        return true;
    }
    if ((!v->strict && op == 0x4ac && d == 0 && k == 3) ||
        ((slot1 || !v->strict) && op == 0x4af && d == 0 &&
         (((w & 255) == 1 || (w & 255) == 0x21) || (!v->strict && (w & 255) <= 0x3f)))) {
        unsigned imm = (op == 0x4ac ? reg(s, y) : w) & 0x3f;
        unsigned mask = ((imm & 0x01) ? 0x001U : 0) | ((imm & 0x02) ? 0x004U : 0) |
                        ((imm & 0x04) ? 0x010U : 0) | ((imm & 0x08) ? 0x040U : 0) |
                        ((imm & 0x10) ? 0x080U : 0) | ((imm & 0x20) ? 0x800U : 0);
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~mask) | (reg(s, x) & mask);
        return true;
    }
    if (slot1 && (w == 0x5109bfa3 || w == 0x5009a6a3 ||
                  (!v->strict && (op == 0x510 || op == 0x500) && k == 3))) {
        uint32_t selector = reg(s, y) & 0xffffU;
        uint32_t off = selector & ~7U;
        if (v->strict && ((selector != 8 && selector != 16) || !(v->local[0x23] & 1) ||
            !v->csr_valid[30] || v->csr[30] < selector + 7)) {
            finish(s, "descriptor-selector", 2);
        }
        if (!v->strict && (!(v->local[0x23] & 1) || !v->csr_valid[30] ||
            (!(selector & 4) && v->csr[30] < off + 7) ||
            ((selector & 4) && (!v->csr_valid[31] || v->csr[31] < off + 7)))) {
            sony_trap(t, y == 40 ? 27 : 13, 0);
            return true;
        }
        if (op == 0x510) {
            put(s, t, d, off);
        } else {
            if (v->strict && reg(s, x) != selector) {
                finish(s, "descriptor-index", 2);
            }
            uint32_t tbl_base = (!v->strict && (selector & 4)) ? v->ext[31] : v->ext[30];
            put(s, t, d, tbl_base + reg(s, x));
        }
        return true;
    }
    if (!v->strict && slot1 && op == 0x520 && x < 6 && k >= 1 && k <= 3) {
        /* RDFPSEL: pack segment x selector and CS selector for x87 env. */
        put(s, t, d, ((v->csr[16 + x] & 0xffffU) << 16) | (v->csr[17] & 0xffffU));
        return true;
    }
    if (slot1 && ((op == 0x538 && (x == 0 || x == 3 || x == 4 || x == 5) && (w & 255) == 0xa3) ||
                  (!v->strict && (op == 0x518 || op == 0x508 || op == 0x528 || op == 0x538) && x < 6 && k == 3)) &&
        d == x + 10) {
        uint32_t selector = reg(s, y) & 0xffffU;
        if (v->strict) {
            if (!((selector == 8 && v->descriptor == 0x008f93000000ffffULL) ||
                  (selector == 16 && v->descriptor == 0x000093000000ffffULL)) ||
                v->descriptor_address != v->ext[30] + selector || !(v->local[0x23] & 1)) {
                finish(s, "descriptor-type", 2);
            }
            t->descriptor_load = true;
            t->csr_write = true;
            t->csr = 16 + x;
            t->csr_value = selector;
            put(s, t, d, 0);
            return true;
        }
        if (!(v->local[0x23] & 1)) {
            finish(s, "descriptor-type", 2);
        }
        uint32_t base = 0;
        if (selector <= 3) {
            if (op != 0x538) {
                sony_trap(t, y == 40 ? 27 : 13, 0);
                return true;
            }
        } else {
            uint32_t lo = (uint32_t)v->descriptor;
            uint32_t hi = (uint32_t)(v->descriptor >> 32);
            uint32_t type = (hi >> 8) & 0xfU;
            bool s_bit = (hi & (1U << 12)) != 0;
            uint32_t dpl = (hi >> 13) & 3U;
            bool present = (hi & (1U << 15)) != 0;
            uint32_t rpl = selector & 3U;
            uint32_t cpl = (v->csr[33] >> 30) & 3U;
            bool bad = false;
            if (op == 0x518) {
                /* Direct CS load (IRET, RETF, JMP/CALL FAR). */
                if (!s_bit || !(type & 8) ||
                    (!(type & 4) ? (dpl != cpl || rpl > cpl) : (dpl > cpl))) {
                    bad = true;
                }
            } else if (op == 0x508) {
                /* Gate target CS load (INT/exception/call gate). */
                if (!s_bit || !(type & 8) || dpl > cpl) {
                    bad = true;
                }
            } else if (op == 0x528) {
                /* SS load: must be writable data with DPL == RPL == CPL. */
                if (!s_bit || (type & 8) || !(type & 2) || rpl != cpl || dpl != cpl) {
                    bad = true;
                }
            } else {
                /* ES/DS/FS/GS load: data or readable code. */
                if (!s_bit || ((type & 8) && !(type & 2)) ||
                    ((!(type & 8) || !(type & 4)) && (dpl < cpl || dpl < rpl))) {
                    bad = true;
                }
            }
            if (bad) {
                sony_trap(t, y == 40 ? 27 : 13, 0);
                return true;
            }
            if (!present) {
                v->local[0x91] = selector & 0xfffcU;
                v->local_valid[0x91] = true;
                sony_trap(t, op == 0x528 ? 44 : 43, 0);
                return true;
            }
            base = ((lo >> 16) & 0xffffU) | ((hi & 0xffU) << 16) | (hi & 0xff000000U);
        }
        if (t->csr_write && t->csr == 0) {
            t->parallel_flags = true;
            t->parallel_flags_value = t->csr_value;
        }
        t->descriptor_load = true;
        t->csr_write = true;
        t->csr = 16 + x;
        t->csr_value = selector;
        put(s, t, d, base);
        return true;
    }
dynamic_ops: ;
    bool fnstcw = s->pc == 0x10f0b0 && w == 0x1c003a00 && t->mem_atom == 0x0bce0089;
    if (fnstcw || w == 0x1c002100 || w == 0x1c002600 || w == 0x1c000600 ||
        w == 0x1c000700 || w == 0x1c002700 || w == 0x1c002e00 ||
        (!v->strict && op == 0x1c0 && d == 0 && x != 0 && y == 0 && k == 0)) {
        unsigned width = (v->dynamic & (v->strict ? 3 : 7)) + 1;
        unsigned limit = 24 + ((v->dynamic >> 14) & 7);
        uint32_t access = v->dynamic & ~(v->strict ? 0x1c003U : 0x1c007U);
        if ((access != 0x04300000 && access != 0x08300000) || (v->strict && width == 3)) {
            finish(s, "dynamic-atom", 2);
        }
        if (limit > 29 || !v->csr_valid[limit] ||
            (v->strict && t->mem_k && (fnstcw ? 2 : 1U << (t->mem_k - 1)) != width)) {
            finish(s, "segment-limit", 2);
        }
        {
            uint64_t off = reg(s, x);
            uint32_t lim = v->csr[limit];
            bool expand_down = !v->strict && ((v->ext[limit - 8] & 0x000cU) == 0x0004U);
            bool bad = expand_down
                ? (off <= lim || off + width - 1 > ((v->ext[limit - 8] & 0x4000U) ? UINT32_MAX : 0xffffU))
                : (off + width - 1 > lim);
            if (bad) {
                if (!v->strict) {
                    sony_trap(t, limit == 26 ? 12 : 13, 0);
                    return true;
                }
                finish(s, "guest-limit", 2);
            }
        }
        if (t->mem_k && ((access == 0x08300000) !=
                         (fnstcw || ((t->mem_atom >> 20) & (v->strict ? 0x17f : 0x15f)) == 0x44 ||
                          (!v->strict && ((t->mem_atom >> 20) & 0x184) == 0x084)))) {
            finish(s, "dynamic-access", 2);
        }
        return true;
    }
    if (w == 0x1c000000) {
        w = v->dynamic;
        if ((w & ~0xfc700U) == 0x13b00000 ||
            (w & ~0x1c000U) == 0x13b02700 || (w & ~0x1c000U) == 0x13b02e00) {
            put(s, t, (w >> 14) & 63, reg(s, (w >> 8) & 63));
            return true;
        }
        if ((w & ~0x1c100U) == 0x13902600) {
            d = (w >> 14) & 7;
            put(s, t, d, (reg(s, d) & ~255U) | (reg(s, (w >> 8) & 63) & 255));
            return true;
        }
        if ((w & ~0x1c000U) == 0x13a02700 || (w & ~0x1c000U) == 0x13a02e00) {
            d = (w >> 14) & 7;
            put(s, t, d, (reg(s, d) & ~65535U) | (reg(s, (w >> 8) & 63) & 65535));
            return true;
        }
        if ((w & ~0x1c0fdU) == 0x13803f02 &&
            (((w >> 2) & 63) < 8 || ((w >> 2) & 63) == 28)) {
            uint32_t mask = (w & 3) == 2 ? 65535 : UINT32_MAX;
            d = (w >> 14) & 7;
            put(s, t, d, (reg(s, d) & ~mask) | (reg(s, (w >> 2) & 63) & mask));
            return true;
        }
        y = (w >> 2) & 63;
        if ((y >= 8 && y != 28) ||
            ((w & ~0x1c7fdU) != 0x10400002 && (w & ~0x1c7fdU) != 0x13400002 &&
             (w & ~0x1c7fdU) != 0x12400002 && (w & ~0x1c7fdU) != 0x10c00002 &&
             (w & ~0x1c7fdU) != 0x12c00002 &&
             (w & ~0x1c7fdU) != 0x11c00002 && (w & ~0x1c7fdU) != 0x13c00002)) {
            finish(s, "dynamic-atom", 2);
        }
        op = w >> 20;
        d = (w >> 14) & 7;
        x = (w >> 8) & 7;
        k = w & 3;
    }
    if (op < 0x200) {
        goto low_ops;
    }
    if (slot1 && op == 0x5e8 && (x == 0 || x == 55 || w == 0x5e8030ff) && !d && k == 3) {
        t->csr_write = true;
        t->csr = 128 + x;
        t->csr_value = reg(s, y);
        return true;
    }
    if (slot1 && !d && k == 3 && ((op == 0x568 && x >= 57 && x <= 61) ||
        (op == 0x568 && x == 54 && v->special_valid[x] &&
         !((reg(s, y) ^ v->special[x]) & ~7U)) ||
        (op == 0x5e8 && x >= 49 && x <= 53) || w == 0x5eb03503 ||
        (op == 0x568 && (x == 11 || x == 12) && v->special_valid[x]))) {
        t->csr_write = true;
        t->csr = (op == 0x568 ? 192 : 128) + x;
        t->csr_value = w == 0x5eb03503 ? 3 : reg(s, y);
        return true;
    }
    if (slot1 && op == 0x5e0 && (w & 255) == 3 &&
        (x == 55 || (x == 51 && v->extra_valid[x]) || !v->strict)) {
        put(s, t, d, x == 55 ? v->mode : x == 48 ? v->s48 : v->extra[x]);
        return true;
    }
    if (slot1 && w == 0x478034ff && s->pc == 0x1169d0) {
        t->csr_write = true;
        t->csr = 52;
        t->csr_value = 0;
        return true;
    }
    if (slot1 && s->pc >= 0xa8cb0 && s->pc <= 0xa8d00 &&
        op == 0x46b && !d && x >= 24 && x <= 29 && (w & 255) == 255) {
        t->csr_write = true;
        t->csr = x;
        t->csr_value = UINT32_MAX; /* SMM segment limit */
        return true;
    }
    if (slot1 && (w == 0x46b03400 || w == 0x46b03b00 ||
                  w == 0x46b03b08 || w == 0x46b03b10 ||
                  (v->reset_mode && s->pc == 0xb3d68 && w == 0x46b02101) ||
                  (!v->strict && op == 0x46b && !d && x < 64))) {
        if (t->csr_write && t->csr == 0) {
            t->parallel_flags = true;
            t->parallel_flags_value = t->csr_value;
        }
        t->csr_write = true;
        t->csr = x;
        t->csr_value = (uint32_t)(int8_t)(w & 255);
        return true;
    }
    if (w == 0x57b02203 || w == 0x57b02101 || w == 0x57b02103 || w == 0x57b02201) {
        t->csr_write = true;
        t->csr = x + 192;
        t->csr_value = w & 255;
        return true;
    }
    if (slot1 && (w == 0x4eb03e0f || (op == 0x4e8 && x == 62 && !d && k == 3))) {
        t->csr_write = true;
        t->csr = 64 + 62;
        if (!v->strict) {
            sony_ext62_temp = (op == 0x4eb) ? 15 : 0;
            t->csr_value = 0;
        } else {
            t->csr_value = (op == 0x4eb ? 15 : reg(s, y)) - (uint32_t)sony_clock_base(s) - 1;
        }
        return true;
    }
    if (slot1 && (w == 0x5eb0306f || (op == 0x568 && x == 56 && !d && k == 3))) {
        t->csr_write = true;
        t->csr = op == 0x5eb ? 128 + 48 : 192 + 56;
        t->csr_value = op == 0x5eb ? 0x6f : reg(s, y);
        return true;
    }
    if (slot1 && op == 0x4e0 && x == 62 && (w & 255) == 3 && (v->seeded || v->reset_mode)) {
        uint32_t clock = (!v->strict && sony_ext62_temp) ?
            sony_ext62_temp++ : (uint32_t)sony_clock_pair(s, 1, 0, true);
        bool reset_wait = v->reset_mode && s->pc == 0x03ff0568U && w == 0x4e0a3e03U;
        if (reset_wait || ((s->pc == SONY_IRAM + 0x520 || s->pc == SONY_IRAM + 0x660) &&
            w == 0x4e0dbe03 && v->iram_base == 0x8000)) {
            uint32_t delay = reg(s, 52), elapsed = clock - reg(s, reset_wait ? 53 : 56);
            if (elapsed < delay) {
                t->idle = ROUND_UP(delay - elapsed, 4);
                clock += t->idle;
            }
        }
        put(s, t, d, clock);
        return true;
    }
    if (slot1 && op == 0x4e0 && x == 63 && (w & 255) == 3 &&
        ((s->pc == 0xb6258 || s->pc == 0xb6260) || !v->strict) && v->seeded) {
        if (s->pc == 0xb6258 || s->pc == 0xb6260) {
            put(s, t, d, v->ext[63]);
        } else {
            uint64_t clock = sony_clock_pair(s, 1, 1, true);
            put(s, t, d, (uint32_t)(clock >> 32));
        }
        return true;
    }
    if (slot1 && s->pc == 0xb6068 && w == 0x73300001) {
        if (!(v->pmu[0x43] & 0x40)) {
            finish(s, "smi-status", 2);
        }
        return true;
    }
    if (slot1 && op == 0x4e0 && x == 49 && (w & 255) == 3 && (v->seeded || v->reset_mode)) {
        put(s, t, d, v->s49);
        return true;
    }
    if (slot1 && w == 0x578025ff) {
        return true; /* Ordering after removing a translation. */
    }
    if (slot1 && s->pc == 0xb5078 && w == 0x578026a3) {
        if (reg(s, 40) > 127 || v->csr[37] != 0x040008b0) {
            finish(s, "translation-tag", 2);
        }
        t->tag_clear = reg(s, 40) == 0;
        return true;
    }
    if (s->pc == SONY_IRAM + 0xab0 && w == 0x578026a3) {
        if (!v->csr_valid[35] || reg(s, y) != v->csr[35]) {
            finish(s, "translation-tag", 2);
        }
        t->tag_write = true;
        t->tag_address = v->csr[35];
        t->tag_value = 0;
        return true;
    }
    if (slot1 && !x && ((op == 0x4b0 && (w & 255) == 3) ||
                        (op == 0x4b8 && !d && k == 3))) {
        if (!v->tags || !v->csr_valid[35]) {
            finish(s, "translation-tag", 2);
        }
        if (op == 0x4b0) {
            a = GPOINTER_TO_UINT(g_hash_table_lookup(v->tags, GUINT_TO_POINTER(v->csr[35])));
            if (!v->strict && (d == 40 || generated ||
                               s->pc == SONY_IRAM + 0x780 || s->pc == SONY_IRAM + 0x860)) {
                uint32_t pc = GPOINTER_TO_UINT(g_hash_table_lookup(v->tags,
                              GUINT_TO_POINTER(v->csr[35] ^ 0x80000000U)));
                if (a && pc >= v->pool_base && pc < v->pool_end &&
                    v->published[(pc - SONY_WARM_BASE) / 32]) {
                    put(s, t, d, a);
                    write_link(s, t, pc);
                } else {
                    put(s, t, d, 0);
                }
            } else {
                put(s, t, d, a);
                if ((s->pc == SONY_IRAM + 0x780 || s->pc == SONY_IRAM + 0x860 ||
                     (generated && d == 40)) &&
                    a == sony_page_address(s, NULL, reg(s, 8) + reg(s, 11))) {
                    uint32_t pc = GPOINTER_TO_UINT(g_hash_table_lookup(v->tags,
                                  GUINT_TO_POINTER(v->csr[35] ^ 0x80000000U)));
                    if (pc < v->pool_base || pc >= v->pool_end ||
                        !v->published[(pc - SONY_WARM_BASE) / 32]) {
                        finish(s, "return-tag", 2);
                    }
                    write_link(s, t, pc);
                }
            }
        } else {
            t->tag_address = v->csr[35];
            t->tag_value = reg(s, y);
            t->tag_write = true;
        }
        return true;
    }
    if (slot1 && (w == 0x4eb03100 || w == 0x4eb03102 || w == 0x4eb03103 ||
                  (v->reset_mode && s->pc == 0x558b0 && w == 0x4eb03101))) {
        t->csr_write = true;
        t->csr = 64 + 49;
        t->csr_value = w & 255;
        return true;
    }
    if (slot1 && op == 0x5f8 && !d && x == 58 && k == 3) {
        t->csr_write = true;
        t->csr = 256 + 58;
        t->csr_value = reg(s, y) & ~7U;
        return true;
    }
    if ((v->seeded || v->reset_mode) && slot1 && op == 0x4e0 && (w & 255) == 3 &&
        ((x >= 16 && x <= 23) || x == 30 || x == 31 || x == 48 ||
         (v->reset_mode && (x == 60 || x == 61 || x == 59 || x == 56 || x == 3 || x == 4 ||
                            x == 7 || x == 12 || x == 14 || (x >= 24 && x <= 26) ||
                            (x >= 32 && x <= 35) || (x >= 40 && x <= 43) || x == 50 ||
                            x == 57 || x == 58 || x == 63)) ||
         (!v->strict && (x == 3 || x == 24 || x == 25 || x == 26)) ||
         ((x == 56 || x == 59) && v->ext[x]))) {
        put(s, t, d, x == 25 ? (uint32_t)v->descriptor :
                     x == 26 ? (uint32_t)(v->descriptor >> 32) :
                     x == 60 ? v->irlo : x == 61 ? v->irhi : v->ext[x]);
        return true;
    }
    if (slot1 && !d && k == 3 &&
        ((y == 63 && s->pc >= 0x116880 && s->pc <= 0x116a90 &&
          (op == 0x568 || op == 0x5e8 || op == 0x4e8)) ||
         (v->reset_mode && ((op == 0x5e8 && x >= 49 && x <= 53) ||
                            (op == 0x568 && x >= 57 && x <= 61) ||
                            (op == 0x568 && x == 54) ||
                            (op == 0x568 && x == 12))) ||
         (op == 0x568 && x == 12 && s->pc == 0x116a38))) {
        t->csr_write = true;
        t->csr = (op == 0x568 ? 192 : op == 0x5e8 ? 128 : 64) + x;
        t->csr_value = reg(s, y);
        return true;
    }
    if ((v->seeded || v->reset_mode) && slot1 && op == 0x560 && (w & 255) == 3 &&
        (v->special_valid[x] || !v->strict || v->reset_mode)) {
        put(s, t, d, v->special[x]);
        return true;
    }
    if (v->reset_mode && slot1 && s->pc == 0x514d0 && w == 0x5f063b03) {
        put(s, t, d, 0);
        return true;
    }
    if (slot1 && ((w == 0x4af02e1f && s->pc == 0xf7d30) ||
                  (generated && (w & ~0x3f00U) == 0x4af0001f))) {
        /* SAHF. Preserve OF and the reserved bit. */
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0xd5U) | (reg(s, x) & 0xd5);
        return true;
    }
    if (slot1 && op == 0x460 && (w & 255) == 3) {
        if (!v->csr_valid[x]) {
            finish(s, "unmodeled-csr", 2);
        }
        a = v->csr[x];
        if (x == 33 && v->local_valid[0x23]) {
            bool pm_segs = (v->local[0x23] & 1) && (v->strict || !(v->csr[0] & 0x20000U));
            a = (a & ~2U) | (pm_segs ? 2U : 0U);
            if (!v->strict) {
                a &= ~(0x00100000U | 0x00800000U);
                if (v->local[0x23] & 1) {
                    if (v->ext[17] & 0x4000U) {
                        a |= 0x00100000U; /* CS.D */
                    }
                    if (v->ext[18] & 0x4000U) {
                        a |= 0x00800000U; /* SS.B */
                    }
                } else {
                    a &= ~0xc0000000U;
                }
            }
        }
        if (x == 8 && v->cfg_valid[0x3b]) {
            a |= (v->cfg[0x3b] & 0x02000000U) << 2;
        }
        put(s, t, d, a);
        return true;
    }
    if (slot1 && (s->pc == 0x11b7a0 || (v->reset_mode && s->pc == 0x56ff0)) && w == 0x4eb03c00) {
        t->csr_write = true;
        t->csr = 64 + 60;
        t->csr_value = 0;
        return true;
    }
    if (slot1 && (s->pc == 0x11b7b0 || s->pc == 0x11b7d0) && w == 0x4e8033c7) {
        uint32_t base = s->pc == 0x11b7b0 ? 0x16000 : 0x1e000;
        if ((reg(s, 49) & ~0x1f8U) != base || !v->irlo_valid ||
            v->irlo || v->control != 0xbc) {
            finish(s, "tag-address", 2);
        }
        return true; /* Write-through model has no stale tags. */
    }
    if (slot1 && !d && k == 3 && (op == 0x468 || op == 0x4e8)) {
        a = reg(s, y);
        if (op == 0x468 && !v->csr_valid[x] && !(generated && x == 32) &&
            !(s->pc == 0xb5060 && w == 0x468025a3) &&
            !(v->reset_mode && s->pc >= 0xb3ee0 && s->pc <= 0xb40b0 && x >= 16 && x <= 34) &&
            !(!v->strict && (x == 22 || x == 23 || x == 30 || x == 31))) {
            finish(s, "unmodeled-csr", 2);
        }
        if (op == 0x4e8) {
            if (x == 51 && v->reset_mode) {
                if (s->pc == 0x50810 || s->pc == 0x509a8 || s->pc == 0x50ae0) {
                    t->reset_tag_read = true;
                    t->reset_tag_lo = 0;
                    t->reset_tag_hi = 0;
                    t->reset_tag_hi_write = true;
                    return true;
                }
                if (s->pc == 0x03ff12a0U) {
                    t->reset_tag_read = true;
                    t->reset_tag_lo = 0;
                    t->reset_tag_hi_write = false;
                    return true;
                }
                if (s->pc == 0x03ff1378U || s->pc == 0x50920 || s->pc == 0x57000 || s->pc == 0x57020) {
                    return true;
                }
                if (s->pc == 0x50630) {
                    uint32_t idx = reg(s, 43);
                    uint32_t addr = 0xffff3618U + 8 * idx;
                    if (addr >= 0xffff3a68U || !v->irlo_valid || !v->irhi_valid) {
                        finish(s, "reset-iram", 2);
                    }
                    t->iram_index = idx;
                    t->iram_base = 0;
                    t->iram_length = 0xffff3a68U - 0xffff3618U;
                    t->reset_iram_write = true;
                    t->reset_iram_img = (addr + 8 == 0xffff3a68U) ? 6 : 0xffffffffU;
                    t->csr_write = true;
                    t->csr = 64 + 51;
                    t->csr_value = a;
                    return true;
                }
                if (s->pc == 0x03ff13f0U) {
                    uint32_t idx = a - 0x11000U;
                    if (idx >= 4 || !v->irlo_valid || !v->irhi_valid) {
                        finish(s, "reset-iram", 2);
                    }
                    t->iram_index = idx;
                    t->iram_base = 0;
                    t->iram_length = 32;
                    t->reset_iram_write = true;
                    t->reset_iram_img = (idx == 3) ? 5 : 0xffffffffU;
                    t->csr_write = true;
                    t->csr = 64 + 51;
                    t->csr_value = a;
                    return true;
                }
            }
            if (x == 51) {
                static const uint32_t sections[] = {
                    0x1757e0, 0x177730, 0x177a10, 0x177d10, 0x178040, 0x178850
                };
                uint32_t addr = reg(s, 48) - 8, end = reg(s, 49);
                uint32_t index = 0x11000 + (v->installed / 512) * 0x8000
                                + v->installed % 512;
                if (a < 0x11000 || (a - 0x11000) / 0x8000 > 1 ||
                    (a - 0x11000) % 0x8000 >= 512 ||
                    !v->irlo_valid || !v->irhi_valid || (v->control != 0xbc && v->cfg[0x59] != 0xbc)) {
                    finish(s, "iram-address", 2);
                }
                t->iram_index = ((a - 0x11000) / 0x8000) * 512 + (a & 511);
                if (s->pc == 0x127cf0 && v->seeded &&
                    ((!v->strict && t->iram_index < 1002) ||
                     (t->iram_index == 19 && !v->iram_base && !v->iram_cursor &&
                      s->pending == 3 && s->addr[1] == 0x175878 && s->addr[2] == 0x179aa8 &&
                      v->irlo == s->value[1] && v->irlo == s->value[2] &&
                      v->irhi == ldl_le_p(s->data + 0x17587c) &&
                      (v->irlo == 0x80022dc4 || v->irlo == 0x80022dec) &&
                      v->irhi == 0x73bc7f21))) {
                    t->iram_length = v->iram_length;
                    t->csr_write = true;
                    t->csr = 64 + 51;
                    t->csr_value = a;
                    return true;
                }
                if ((!v->seeded && !v->reset_mode && (v->installed >= 1002 || a != index)) ||
                    t->iram_index >= 1002) {
                    finish(s, "iram-address", 2);
                }
                for (unsigned i = 0; i + 1 < ARRAY_SIZE(sections); i++) {
                    if (addr == sections[i] + 8 * t->iram_index && end == sections[i + 1]) {
                        t->iram_base = i * 0x2000;
                        t->iram_length = end - sections[i];
                        break;
                    }
                }
                if (s->pc != 0x11b748 || !t->iram_length || addr >= end ||
                    v->iram_cursor != (t->iram_index ? addr : 0) ||
                    v->irlo != ldl_le_p(s->data + addr) ||
                    v->irhi != ldl_le_p(s->data + addr + 4)) {
                    finish(s, "iram-image", 2);
                }
            } else if (x != 60 && x != 61 &&
                       !(v->reset_mode && ((x >= 16 && x <= 23) || x == 30 || x == 31 ||
                                           x == 48 || x == 49 || x == 56 || x == 63)) &&
                       !(v->seeded && ((x >= 16 && x <= 21) || x == 30 || x == 31 ||
                                       (!v->strict && (x == 22 || x == 23)) ||
                                       (x == 23 && (s->pc == 0xa8ff8 || s->pc == 0xa9040)) ||
                                       x == 48 || x == 49 || x == 63 ||
                                       (x == 56 && s->pc == 0x11aae0)))) {
                finish(s, "unmodeled-csr", 2);
            }
        }
        /* EF28B0 pairs CMP BX,327A with a write of the next guest IP.
         * The explicit CSR write must preserve the ALU0 flag result. */
        if (t->csr_write) {
            if (t->csr != 0 || (op == 0x468 && !x)) {
                finish(s, "csr-conflict", 2);
            }
            t->parallel_flags = true;
            t->parallel_flags_value = t->csr_value;
        }
        t->csr_write = true;
        t->csr = (op == 0x468 ? 0 : 64) + x;
        t->csr_value = a;
        return true;
    }
    if (slot1 && w == 0x7c000003) {
        if (v->strict) {
            if ((t->mem_atom & 0x1fffc003) != 0x04430003 || !(t->mem_atom >> 31)) {
                finish(s, "patch-pair", 2);
            }
            a = reg(s, (t->mem_atom >> 2) & 63);
            if (a < v->pool_base || a >= v->pool_end ||
                !v->published[(a - SONY_WARM_BASE) / 32]) {
                finish(s, "patch-pair", 2);
            }
        }
        return true;
    }
    if (slot1 && (w == 0xa8020000 || w == 0xa8040000)) {
        t->local_write = true;
        t->local = 1024 + d;
        return true;
    }
    if (slot1 && v->reset_mode && s->pc == 0x50a28 && w == 0x78800003U) {
        return true;
    }
    if (slot1 && ((s->pc == 0x11ae10 && w == 0x79800003) ||
                  (s->pc == 0x11ae20 && w == 0x31300000))) {
        /* Startup controls. Only model the post-install sequence. */
        if (s->pending || v->iram_base || v->iram_cursor || v->s49 ||
            (!v->reset_mode && v->installed != 1002)) {
            finish(s, "restart-control", 2);
        }
        return true;
    }
    if (slot1 && (w == 0x72800003 || w == 0x45800000 || w == 0x45000000 ||
                  w == 0x44000000 || w == 0x44800000 || w == 0x70000003 ||
                  w == 0x70b00001 || w == 0x70b00000 || w == 0x57b0220c ||
                  (!v->strict && op == 0x57b && !d && (x == 33 || x == 34)))) {
        if (!v->strict && op == 0x57b && !d && (x == 33 || x == 34)) {
            if (t->csr_write && t->csr == 0) {
                t->parallel_flags = true;
                t->parallel_flags_value = t->csr_value;
            }
            t->csr_write = true;
            t->csr = 33;
            t->csr_value = x == 33 ? (v->csr[33] | (w & 255U)) :
                                     (v->csr[33] & ~(w & 255U));
        } else if (w == 0x57b0220c && (v->csr[33] & 12)) {
            /* N f8b98 sets both bits at MOV SS. Normal retirement of
             * the following instruction ends its interrupt shadow. */
            if (!v->csr_valid[33] || (v->strict && t->csr_write)) {
                finish(s, "shadow-csr", 2);
            }
            if (!v->strict && t->csr_write && t->csr == 0) {
                t->parallel_flags = true;
                t->parallel_flags_value = t->csr_value;
            }
            t->csr_write = true;
            t->csr = 33;
            t->csr_value = v->csr[33] & ~12U;
        } else if (w == 0x45000000 || w == 0x45800000) {
            if (!v->strict && t->csr_write && t->csr == 0) {
                t->parallel_flags = true;
                t->parallel_flags_value = t->csr_value;
            }
            t->csr_write = true;
            t->csr = 128 + 55;
            t->csr_value = (v->mode & ~0x1000U) | ((w >> 11) & 0x1000);
        }
        return true;
    }
    if (op >= 0x200) {
        return false;
    }
low_ops:
    if ((op == 0x031 || (!v->strict && op == 0x039) ||
         ((op == 0x030 || (!v->strict && op == 0x038)) && k == 1)) && (d == 31 || !v->strict)) {
        b = (op == 0x031 || op == 0x039) ? (w & 255) : (reg(s, y) & 255);
        if ((reg(s, x) & 255) < b + (op == 0x039 || op == 0x038)) {
            if (!v->strict) {
                sony_trap(t, d, 0);
                return true;
            }
            finish(s, "limit8", 2);
        }
        return true;
    }
    if ((op == 0x033 || op == 0x03b || (!v->strict && (op == 0x032 || op == 0x03a))) &&
        (d == 31 || !v->strict) && !(w & 128)) {
        uint32_t lhs = (op == 0x032 || op == 0x03a) ? (reg(s, x) & 65535U) : reg(s, x);
        if (lhs < (w & 255) + (op == 0x03b || op == 0x03a)) {
            if (!v->strict) {
                sony_trap(t, d, 0);
                return true;
            }
            finish(s, "guest-limit", 2);
        }
        return true;
    }
    if ((op == 0x030 || op == 0x038) &&
        (d == 13 || d == 6 || d == 29 || d == 31 || !v->strict ||
         (d == 45 && (s->pc == 0x8eda8 || s->pc == 0x8f1c8))) &&
        (k == 3 || (!v->strict && k == 2))) {
        uint32_t mask = k == 2 ? 65535U : UINT32_MAX;
        if ((uint64_t)(reg(s, y) & mask) + (op == 0x038) > (reg(s, x) & mask)) {
            if (!v->strict) {
                sony_trap(t, d, 0);
                return true;
            }
            finish(s, "guest-limit", 2);
        }
        return true;
    }
    if ((op == 0x063 || op == 0x073 ||
         (!v->strict && (op == 0x061 || op == 0x071 || op == 0x062 || op == 0x072))) &&
        (d == 31 || !v->strict)) {
        int32_t lhs = (op == 0x061 || op == 0x071) ? (int8_t)reg(s, x) :
                      (op == 0x062 || op == 0x072) ? (int16_t)reg(s, x) : (int32_t)reg(s, x);
        if (lhs < (int8_t)w + ((op & 0x10) != 0)) {
            if (!v->strict) {
                sony_trap(t, d, 0);
                return true;
            }
            finish(s, "signed-limit", 2);
        }
        return true;
    }
    if ((op == 0x060 || op == 0x070) && (d == 31 || !v->strict) &&
        (k == 3 || (!v->strict && k >= 1))) {
        int64_t lhs = k == 1 ? (int8_t)reg(s, x) : k == 2 ? (int16_t)reg(s, x) : (int32_t)reg(s, x);
        int64_t rhs = k == 1 ? (int8_t)reg(s, y) : k == 2 ? (int16_t)reg(s, y) : (int32_t)reg(s, y);
        if (lhs < rhs + (op == 0x070)) {
            if (!v->strict) {
                sony_trap(t, d, 0);
                return true;
            }
            finish(s, "signed-limit", 2);
        }
        return true;
    }
    if (op == 0x020 && (w & 255) == 255) {
        if (reg(s, x)) {
            if (!v->strict) {
                sony_trap(t, d, 0);
                return true;
            }
            finish(s, "guest-event", 2);
        }
        return true;
    }
    if ((d == 31 || !v->strict || (d == 13 && k == 1) || (s->pc == 0x10b810 && w == 0x0201ff97) ||
         (s->pc == 0xa7320 && w == 0x02834093) ||
         ((s->pc == 0xf7aa8 || s->pc == 0xf7b88) && w == 0x0201aefd) ||
         (s->pc == 0x98b30 && w == 0x028028ff) ||
         ((s->pc == 0x8e4b8 || s->pc == 0x96bc0) && w == 0x028028fd) ||
         (s->pc == 0x98e60 && w == 0x020022ff) ||
         (s->pc == 0x974f8 && w == 0x028028fe)) &&
        ((k && (op == 0x020 || op == 0x028)) || op == 0x021)) {
        test = op == 0x021 ? (reg(s, x) & 255) == (w & 255) :
               !((reg(s, x) ^ reg(s, y)) & (k == 1 ? 255 : k == 2 ? 65535 : UINT32_MAX));
        if (test == (op == 0x028)) {
            if (!v->strict) {
                sony_trap(t, d, 0);
                return true;
            }
            finish(s, "guest-check", 2);
        }
        return true;
    }
    if ((op == 0x028 && (w & 255) == 255) ||
        op == 0x023 || op == 0x02b ||
        (!v->strict && (op == 0x022 || op == 0x029 || op == 0x02a))) {
        uint32_t mask = (op & 3) == 1 ? 255U : (op & 3) == 2 ? 65535U : UINT32_MAX;
        b = op & 3 ? ((uint32_t)(int8_t)w & mask) : 0;
        if (((reg(s, x) & mask) == b) == !!(op & 8)) {
            if (!v->strict) {
                sony_trap(t, d, 0);
                return true;
            }
            finish(s, "guest-check", 2);
        }
        return true;
    }
    if (!v->strict && !slot1 && *has_literal &&
        (op == 0x189 || op == 0x18a || op == 0x18b ||
         op == 0x1a9 || op == 0x1aa || op == 0x1ab)) {
        uint32_t mask = (op & 3) == 1 ? 255U : (op & 3) == 2 ? 65535U : UINT32_MAX;
        bool sub = (op & 0x20) != 0;
        *has_literal = false;
        a = (sub ? (reg(s, x) - (v->csr[0] & 1) - literal) :
                   (reg(s, x) + (v->csr[0] & 1) + literal)) & mask;
        put(s, t, d, ((op & 3) < 3 ? sony_keep(s, d, mask) : 0) | a);
        return true;
    }
    if (!slot1 && *has_literal && (op == 0x19b || op == 0x1b3)) {
        *has_literal = false;
        a = reg(s, x);
        put(s, t, d, op == 0x19b ? a ^ literal : a - literal);
        return true;
    }
    if (op == 0x1a9 || op == 0x1aa || op == 0x1b9) {
        if (!(s->flags & VALID)) {
            finish(s, "uninitialized-flags", 2);
        }
        bool cond = op == 0x1b9 ? ((s->flags & (C | Z)) != 0) : ((s->flags & Z) != 0);
        put(s, t, d, (cond ? reg(s, x) : (int8_t)w) &
            (op == 0x1aa ? 65535 : 255));
        return true;
    }
    if (((op == 0x198 || op == 0x1a8 || op == 0x1b8) && k) ||
        op == 0x1ab || ((op == 0x19b || op == 0x1bb) && slot1)) {
        if (!(s->flags & VALID)) {
            finish(s, "uninitialized-flags", 2);
        }
        test = ((op & 0x10) && (s->flags & C)) ||
               ((op & 0x20) && (s->flags & Z));
        b = (op & 3) ? (int8_t)w : reg(s, y);
        a = test ? reg(s, x) : b;
        if (!(op & 3) && k < 3) {
            uint32_t mask = k == 1 ? 255 : 65535;
            a = (a & mask) | ((d < 8 && d == y) || v->reset_mode ? reg(s, d) & ~mask : 0);
        }
        put(s, t, d, a);
        return true;
    }
    if ((op == 0x127 || op == 0x137 ||
                    ((op == 0x1a7 || op == 0x1b7) && !slot1 && *has_literal) ||
                    ((op == 0x134 || op == 0x124 || op == 0x114) && k == 3))) {
        bool sub = (op & 16) && op != 0x114;
        uint32_t r;
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        a = reg(s, x);
        if (op & 0x80) {
            b = literal;
            *has_literal = false;
        } else {
            b = (op & 3) ? (int8_t)w : reg(s, y);
        }
        r = sub ? a - b : a & (op == 0x114 ? ~b : b);
        put(s, t, d, r);
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0x8d5) | (!r << 6) | ((r >> 31) << 7)
                       | (!__builtin_parity(r & 255) << 2);
        if (sub) {
            t->csr_value |= (a < b) | ((a ^ b ^ r) & 16)
                            | ((((a ^ b) & (a ^ r)) >> 31) << 11);
        }
    } else if (!v->strict &&
               (((op == 0x108 || op == 0x128) && k >= 1) ||
                (op >= 0x109 && op <= 0x10b) || (op >= 0x129 && op <= 0x12b))) {
        uint32_t carry = v->csr[0] & 1;
        unsigned width = (op == 0x108 || op == 0x128) ? k : (op & 3);
        uint32_t mask = width == 1 ? 255U : width == 2 ? 65535U : UINT32_MAX;
        uint32_t rhs = (op == 0x108 || op == 0x128) ? reg(s, y) : (uint32_t)(int8_t)w;
        uint32_t res = ((op & 0x20) ? (reg(s, x) - rhs - carry) :
                                      (reg(s, x) + rhs + carry)) & mask;
        put(s, t, d, res | (width < 3 && (generated || d < 8) ? sony_keep(s, d, mask) : 0));
    } else if ((op == 0x190 || op == 0x1a0 || op == 0x1b0 || op == 0x1e0 || op == 0x1f0 ||
                (!v->strict && (op == 0x180 || op == 0x1c0 || op == 0x1d0))) &&
               k != 0) {
        a = reg(s, sony_condition(s, (op >> 3) & 14) ? x : y);
        uint32_t mask = k == 1 ? 255 : k == 2 ? 65535 : UINT32_MAX;
        put(s, t, d, (a & mask) | (k < 3 ? (v->strict ? (d == y ? reg(s, d) & ~mask : 0) : sony_keep(s, d, mask)) : 0));
    } else if ((op == 0x193 || op == 0x1a3 || op == 0x1b3 || op == 0x1e3 || op == 0x1f3 ||
                (!v->strict && op >= 0x181 && op <= 0x1f3 && (op & 8) == 0 &&
                 (op & 7) >= 1 && (op & 7) <= 3)) && slot1) {
        unsigned sz = op & 7;
        uint32_t mask = sz == 1 ? 255U : sz == 2 ? 65535U : UINT32_MAX;
        uint32_t val = sony_condition(s, (op >> 3) & 14) ? reg(s, x) : (uint32_t)(int8_t)w;
        put(s, t, d, (val & mask) | (sz < 3 && (generated || (!v->strict && d < 8)) ? sony_keep(s, d, mask) : 0));
    } else if (!v->strict && op >= 0x188 && op <= 0x1f8 && (op & 15) == 8 && k >= 1 && k <= 3) {
        if (!(s->flags & VALID)) {
            finish(s, "uninitialized-flags", 2);
        }
        bool lt = !!(s->flags & S) != !!(s->flags & O);
        switch ((op >> 3) & 14) {
        case 0: test = (s->flags & O) != 0; break;
        case 2: test = (s->flags & C) != 0; break;
        case 4: test = (s->flags & Z) != 0; break;
        case 6: test = (s->flags & (C | Z)) != 0; break;
        case 8: test = (s->flags & S) != 0; break;
        case 12: test = lt; break;
        case 14: test = lt || (s->flags & Z); break;
        default: finish(s, "condition", 2);
        }
        uint32_t mask = k == 1 ? 255U : k == 2 ? 65535U : UINT32_MAX;
        uint32_t val = reg(s, test ? x : y);
        put(s, t, d, (val & mask) | (k < 3 ? sony_keep(s, d, mask) : 0));
    } else if ((op == 0x1e8 || op == 0x1f8) && k == 3) {
        if (!(s->flags & VALID)) {
            finish(s, "uninitialized-flags", 2);
        }
        test = ((op & 16) && (s->flags & Z)) || !!(s->flags & S) != !!(s->flags & O);
        put(s, t, d, reg(s, test ? x : y));
    } else if (op == 0x04b || op == 0x053 || op == 0x05b) {
        put(s, t, d, (reg(s, x) << ((op - 0x40) / 8)) + (int8_t)w);
    } else if ((op == 0x014 && !k) || (generated && (op == 0x014 || op == 0x015))) {
        b = sextract32(((op & 7) << 2) | k, 0, 5);
        put(s, t, d, reg(s, x) + reg(s, y) + 2 * b);
    } else if (op == 0x1cb || (op == 0x1c8 && k == 3)) {
        if (!(s->flags & VALID)) {
            finish(s, "uninitialized-flags", 2);
        }
        put(s, t, d, (s->flags & S) ? reg(s, x) :
            (op == 0x1cb ? (int8_t)w : reg(s, y)));
    } else if (op == 0x1a1 && slot1) {
        put(s, t, d, (sony_condition(s, 4) ? reg(s, x) : w) & 255);
    } else if (generated && op == 0x191 && slot1 && !(w & 255)) {
        put(s, t, d, (sony_condition(s, 2) ? reg(s, x) & 255 : 0) |
            (d < 8 ? reg(s, d) & ~255 : 0));
    } else if (op == 0x119) {
        put(s, t, d, ((reg(s, x) ^ w) & 255) |
            (!v->strict && (generated || d < 8) ? sony_keep(s, d, 255) : 0));
    } else if ((op == 0x0c6 || op == 0x0c7 || op == 0x0f6 || op == 0x0f7) &&
               ((d == x && x < 8) || (d == 36 && x == 28) || generated) && (w & 255) == 1) {
        uint32_t sign = (op & 1) ? 0x80000000U : 0x8000U;
        uint32_t mask = sign * 2 - 1;
        bool dec = op >= 0x0f6;
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        a = reg(s, x) & mask;
        b = (dec ? a - 1 : a + 1) & mask;
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0x8d4) | (!b << 6) | (!!(b & sign) << 7)
                       | ((a == (dec ? sign : sign - 1)) << 11) | ((a ^ b) & 16)
                       | (!__builtin_parity(b & 255) << 2);
        put(s, t, d, (generated || d < 8 ? sony_keep(s, d, mask) : 0) | b);
    } else if ((op == 0x048 || op == 0x050 || op == 0x058) && k == 2 &&
               (d == y || generated)) {
        a = reg(s, y);
        b = reg(s, x) << ((op - 0x40) / 8);
        put(s, t, d, (v->strict ? ((d == y || d < 8) ? reg(s, d) & ~65535U : 0) :
                                  sony_keep(s, d, 65535U)) | ((b + a) & 65535));
    } else if (op == 0x0e0 && y == 63 && k == 3) {
        put(s, t, d, ~reg(s, x));
    } else if (generated && (op == 0x012 || op == 0x013)) {
        put(s, t, d, reg(s, x) + reg(s, y) + ((op & 7) * 4 + k) * 2);
    } else if (op == 0x091 && ((w & 255) == 4 || (!v->strict && (w & 255) < 32) ||
               (generated && ((w & 255) == 7 || (w & 255) == 1)))) {
        uint32_t low = (reg(s, x) & 255) << (w & 31);
        put(s, t, d, (low & 255) | (v->strict ? ((d < 8 || (generated && d != 62)) ?
                                    reg(s, d) & ~255U : 0) : sony_keep(s, d, 255U)));
    } else if (!v->strict && (op == 0x089 || op == 0x08a) && (w & 255) < 32) {
        unsigned bits = op == 0x089 ? 8 : 16;
        uint32_t mask = (1U << bits) - 1;
        a = ((uint32_t)(sextract32(reg(s, x), 0, bits) >> (w & 31))) & mask;
        put(s, t, d, a | sony_keep(s, d, mask));
    } else if (op == 0x110 && k == 1) {
        put(s, t, d, ((reg(s, x) & ~reg(s, y)) & 255) |
            (generated || d < 8 ? sony_keep(s, d, 255U) : 0));
    } else if (generated && (op == 0x0c3 || (!v->strict && op == 0x0f3)) && (w & 255) == 1) {
        put(s, t, d, reg(s, x) + (op == 0x0c3 ? 1 : -1));
    } else if (generated && !v->strict && (op == 0x0c1 || op == 0x0f1) && (w & 255) == 1) {
        a = (reg(s, x) + (op == 0x0c1 ? 1 : -1)) & 255;
        put(s, t, d, a | sony_keep(s, d, 255U));
    } else if (generated && (op == 0x0c2 || op == 0x0f2) && (w & 255) == 1) {
        a = (reg(s, x) + (op == 0x0c2 ? 1 : -1)) & 65535;
        put(s, t, d, a | (v->strict ? (d < 8 ? reg(s, d) & ~65535U : 0) : sony_keep(s, d, 65535U)));
    } else if ((op == 0x048 || op == 0x050 || op == 0x058) && k == 3) {
        put(s, t, d, (reg(s, x) << ((op - 0x40) / 8)) + reg(s, y));
    } else if (op == 0x08b && (w & 255) < 32) {
        put(s, t, d, (int32_t)reg(s, x) >> (w & 31));
    } else if (op == 0x0e0 && y == 63 && (k == 1 || k == 2)) {
        uint32_t mask = k == 1 ? 255U : 65535U;
        put(s, t, d, (~reg(s, x) & mask) |
            (!v->strict && (generated || d < 8) ? sony_keep(s, d, mask) : 0));
    } else if (op == 0x09a && (w & 255) < 16) {
        put(s, t, d, ((reg(s, x) & 65535) >> (w & 15)) |
            (!v->strict && (generated || d < 8) ? sony_keep(s, d, 65535U) : 0));
    } else if (op == 0x099 && (w & 255) < 8) {
        put(s, t, d, ((reg(s, x) & 255) >> (w & 7)) |
            (v->strict ? (generated && d < 8 ? reg(s, d) & ~255U : 0) :
                         ((generated || d < 8) ? sony_keep(s, d, 255U) : 0)));
    } else if (op == 0x09f && (w & 255) > 0 && (w & 255) < 32) {
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        a = reg(s, x);
        b = a >> (w & 31);
        put(s, t, d, b);
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0x8d5) | (!b << 6)
                       | (!__builtin_parity(b & 255) << 2) | ((a >> ((w & 31) - 1)) & 1);
    } else if (op == 0x0cb && x == 63) {
        put(s, t, d, w & 255);
    } else if (!v->strict && op == 0x0ca) {
        put(s, t, d, ((uint16_t)(int8_t)reg(s, x)) |
            (generated || d < 8 ? sony_keep(s, d, 65535U) : 0));
    } else if (!v->strict && op == 0x0cb) {
        put(s, t, d, (int16_t)reg(s, x));
    } else if (op == 0x101 || op == 0x139 || (!v->strict && op == 0x131)) {
        a = reg(s, x);
        put(s, t, d, ((op == 0x101 ? a + w : op == 0x131 ? a - (int8_t)w : a | w) & 255) |
            (v->strict ? (generated && d != 62 ? reg(s, d) & ~255U : 0) :
                         ((generated || (d < 8 && (!v->reset_mode || v->seeded))) && d != 62 ? sony_keep(s, d, 255) : 0)));
    } else if (op == 0x120 && (k == 1 || k == 2)) {
        uint32_t mask = k == 1 ? 255 : 65535;
        put(s, t, d, (reg(s, x) & reg(s, y) & mask) |
            (v->strict ? (generated ? reg(s, d) & ~mask : 0) :
                         ((generated || (d < 8 && (!v->reset_mode || v->seeded))) ? sony_keep(s, d, mask) : 0)));
    } else if ((!v->strict || v->reset_mode) && (op == 0x118 || op == 0x110) && (k == 1 || k == 2)) {
        uint32_t mask = k == 1 ? 255 : 65535;
        uint32_t res = (op == 0x118 ? (reg(s, x) ^ reg(s, y)) : (reg(s, x) & ~reg(s, y))) & mask;
        put(s, t, d, res | ((generated || d < 8 || v->reset_mode) ?
                            (v->reset_mode && v->strict ? reg(s, d) & ~mask : sony_keep(s, d, mask)) : 0));
    } else if (!v->strict && op == 0x119) {
        put(s, t, d, ((reg(s, x) ^ w) & 255) | ((generated || (d < 8 && (!v->reset_mode || v->seeded))) ? sony_keep(s, d, 255) : 0));
    } else if (op == 0x11a) {
        put(s, t, d, ((reg(s, x) ^ (int8_t)w) & 65535) |
            (!v->strict && (generated || (d < 8 && (!v->reset_mode || v->seeded))) ? sony_keep(s, d, 65535) : 0));
    } else if ((op == 0x100 || op == 0x130) && (k == 1 || k == 2)) {
        a = reg(s, x);
        b = reg(s, y);
        uint32_t mask = k == 1 ? 255 : 65535;
        put(s, t, d, ((op == 0x130 ? a - b : a + b) & mask) |
            (v->strict ? ((k == 1 ? generated && d != 62 : d < 8) ? reg(s, d) & ~mask : 0) :
                         ((generated || (d < 8 && (!v->reset_mode || v->seeded))) && d != 62 ? sony_keep(s, d, mask) : 0)));
    } else if ((op == 0x088 || op == 0x090 || (!v->strict && op == 0x098)) &&
               (k == 3 || (!v->strict && k >= 1 && k <= 3))) {
        unsigned bits = 8U << (k - 1);
        uint32_t mask = (uint32_t)((1ULL << bits) - 1);
        a = reg(s, x) & mask;
        b = reg(s, y) & 31;
        uint32_t res = op == 0x088 ? ((uint32_t)(sextract32(a, 0, bits) >> b) & mask) :
                       op == 0x090 ? ((a << b) & mask) : (a >> b);
        put(s, t, d, res | (k < 3 && (generated || d < 8) && d != 62 ? sony_keep(s, d, mask) : 0));
    } else if ((op >= 8 && op <= 15) || (op == 0x012 && k == 3)) {
        b = op == 0x012 ? 11 : sextract32(((op & 7) << 2) | k, 0, 5);
        put(s, t, d, reg(s, x) + reg(s, y) + b);
    } else if (!v->strict && op >= 0x010 && op <= 0x017) {
        b = sextract32(((op & 7) << 2) | k, 0, 5);
        put(s, t, d, reg(s, x) + reg(s, y) + 2 * b);
    } else if (op == 0x01a || (!v->strict && op >= 0x018 && op <= 0x01f) ||
               (generated && ((op == 0x01d && (k == 0 || k == 2)) ||
                              (op == 0x01b && k == 1)))) {
        b = sextract32(((op & 7) << 2) | k, 0, 5);
        put(s, t, d, reg(s, x) + reg(s, y) + 4 * b);
    } else if (op == 0x098 && k == 3) {
        put(s, t, d, reg(s, x) >> (reg(s, y) & 31));
    } else if (op == 0x07b && (!v->strict || (w & 255) == 7 || (w & 255) == 9 ||
                                (w & 255) == 10 || (w & 255) == 11 || (w & 255) == 17 || (w & 255) == 18 ||
                                (w & 255) == 13 || (w & 255) == 14 ||
                                (w & 255) == 15 || (w & 255) == 19 ||
                                (w & 255) == 21 || (w & 255) == 23 ||
                                (w & 255) == 22 || (w & 255) == 25 || (w & 255) == 26 || (w & 255) == 27 ||
                                (w & 255) == 29 || (w & 255) == 30 || (w & 255) == 31)) {
        put(s, t, d, reg(s, x) & 31);
    } else if (generated && op == 0x0b1 && (w & 255) == 1) {
        if (!v->csr_valid[0]) {
            finish(s, "unmodeled-csr", 2);
        }
        put(s, t, d, (reg(s, d) & ~255U) | ((reg(s, x) << 1) & 255) | (v->csr[0] & 1));
    } else if (generated && op == 0x0bb && (w & 255) && (w & 255) < 32) {
        uint64_t pair;
        unsigned count = w & 31;
        if (!v->csr_valid[0]) {
            finish(s, "unmodeled-csr", 2);
        }
        pair = reg(s, x) | ((uint64_t)(v->csr[0] & 1) << 32);
        put(s, t, d, (uint32_t)((pair >> count) | (pair << (33 - count))));
    } else if (!v->strict &&
               (((op == 0x0b0 || op == 0x0b8) && k >= 1 && k <= 3) ||
                ((op >= 0x0b1 && op <= 0x0b3) || (op >= 0x0b9 && op <= 0x0bb)))) {
        uint64_t pair;
        unsigned count = (op & 3) ? (w & 31) : reg(s, y) & 31;
        bool left = !(op & 8);
        unsigned bits = 4U << ((op & 3) ? op & 3 : k);
        uint32_t mask = (1ULL << bits) - 1;
        count %= bits + 1;
        unsigned n = left ? bits + 1 - count : count;
        if (!v->csr_valid[0]) {
            finish(s, "unmodeled-csr", 2);
        }
        pair = (reg(s, x) & mask) | ((uint64_t)(v->csr[0] & 1) << bits);
        if (count) {
            pair = ((pair >> n) | (pair << (bits + 1 - n))) & ((2ULL << bits) - 1);
        }
        put(s, t, d, (uint32_t)(pair & mask) |
                     (bits < 32 && (d < 8 || generated) ? sony_keep(s, d, mask) : 0));
    } else if (((op == 0x0b4 || op == 0x0bc) && k) ||
               (generated && (op == 0x0b5 || op == 0x0b6 || op == 0x0b7 || op == 0x0bf) && (w & 255) == 1) ||
               (!v->strict && ((op >= 0x0b5 && op <= 0x0b7) || (op >= 0x0bd && op <= 0x0bf)))) {
        uint64_t pair;
        unsigned count = (op & 3) ? (w & 31) : reg(s, y) & 31;
        bool left = !(op & 8);
        unsigned bits = 4U << ((op & 3) ? op & 3 : k);
        uint32_t mask = (1ULL << bits) - 1;
        count %= bits + 1;
        unsigned n = left ? bits + 1 - count : count;
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        pair = (reg(s, x) & mask) | ((uint64_t)(v->csr[0] & 1) << bits);
        pair = ((pair >> n) | (pair << (bits + 1 - n))) & ((1ULL << (bits + 1)) - 1);
        put(s, t, d, (pair & mask) | (bits < 32 && (d < 8 || generated) ?
                                      sony_keep(s, d, mask) : 0));
        if (count) {
            t->csr_write = true;
            t->csr = 0;
            t->csr_value = (v->csr[0] & ~1U) | (pair >> bits);
            if (count == 1) {
                t->csr_value = (t->csr_value & ~0x800U) |
                    ((((pair >> (bits - 1)) ^ (pair >> (left ? bits : bits - 2))) & 1) << 11);
            }
        }
    } else if (((op == 0x0a4 || op == 0x0ac) && k) ||
               (generated && ((op == 0x0a7 && ((w & 255) == 8 || (w & 255) == 16)) ||
                              ((op == 0x0ae || op == 0x0a6) && (w & 255) == 1) ||
                              (op == 0x0af && (w & 255) == 16))) ||
               (!v->strict && ((op >= 0x0a5 && op <= 0x0a7) || (op >= 0x0ad && op <= 0x0af)))) {
        bool left = !(op & 8);
        unsigned count = op & 3 ? w & 31 : reg(s, y) & 31;
        unsigned bits = 8U << (((op & 3) ? op & 3 : k) - 1);
        uint32_t mask = (1ULL << bits) - 1;
        unsigned shift = (left ? count : -count) & (bits - 1);
        a = reg(s, x) & mask;
        b = ((a << shift) | ((uint64_t)a >> (bits - shift))) & mask;
        /* G f5ae5 rotates AL, then ANDs it with the original AH mask. */
        put(s, t, d, b | (bits < 32 && (op == 0x0ae || generated || d < 8) ? sony_keep(s, d, mask) : 0));
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        if (count) {
            uint32_t carry = left ? b & 1 : b >> (bits - 1);
            t->csr_write = true;
            t->csr = 0;
            t->csr_value = (v->csr[0] & ~1U) | carry;
            if (count == 1) {
                uint32_t of = (b >> (bits - 1)) ^ (left ? carry : ((b >> (bits - 2)) & 1));
                t->csr_value = (t->csr_value & ~0x800U) | (of << 11);
            }
        }
    } else if (k == 3 && ((op == 0x0d4 && s->pc == 0xfadf0) ||
                          (op == 0x0dc && s->pc == 0xfaf50))) {
        /* Final bit of the SHLD / SHRD sequences. */
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        a = reg(s, x);
        b = op == 0x0d4 ? (a << 1) | (reg(s, y) >> 31) :
                           (a >> 1) | (reg(s, y) << 31);
        put(s, t, d, b);
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0x8d5) | (!b << 6) | (op == 0x0d4 ? a >> 31 : a & 1) |
            ((b >> 31) << 7) | (!__builtin_parity(b & 255) << 2) |
            (((a ^ b) >> 31) << 11);
    } else if (op == 0x0a0 && k == 3) {
        put(s, t, d, rol32(reg(s, x), reg(s, y) & 31));
    } else if (op == 0x161) {
        a = reg(s, x) & w & 255;
        put(s, t, d, a);
        compare(s, t, a, 0);
    } else if (op == 0x162 && (d == 62 || !v->strict)) {
        a = reg(s, x) & (int8_t)w & 65535;
        compare(s, t, a, 0);
        if (d != 62) {
            put(s, t, d, a);
        }
    } else if (op == 0x171 && (d == 62 || !v->strict)) {
        a = reg(s, x) & 255;
        compare(s, t, a, w & 255);
        if (d != 62) {
            put(s, t, d, (a - (w & 255)) & 255);
        }
    } else if (op == 0x122 || op == 0x143) {
        a = reg(s, x);
        put(s, t, d, ((op == 0x122 ? a & (int8_t)w : a + (int8_t)w) & 65535) |
            (!v->strict && op == 0x122 && (generated || d < 8) ? sony_keep(s, d, 65535U) : 0));
    } else if (op == 0x092 && d >= 8 && (w & 255) < 16 && (w & 255) != 4) {
        put(s, t, d, ((reg(s, x) << (w & 15)) & 65535) |
            (!v->strict && generated ? sony_keep(s, d, 65535U) : 0));
    } else if (op == 0x121) {
        put(s, t, d, (reg(s, x) & (w & 255)) |
            ((generated || (!v->strict && d < 8)) && d != 62 ?
             (v->strict ? reg(s, d) & ~255U : sony_keep(s, d, 255U)) : 0));
    } else if (op == 0x11b) {
        put(s, t, d, reg(s, x) ^ (int8_t)w);
    } else if (op == 0x13a && x == 63) {
        put(s, t, d, (uint16_t)(int8_t)w |
            ((generated || (!v->strict && d < 8)) ? sony_keep(s, d, 65535U) : 0));
    } else if (op == 0x13a) {
        put(s, t, d, ((reg(s, x) | (int8_t)w) & 65535) |
            ((generated || (!v->strict && d < 8)) ?
             (v->strict ? reg(s, d) & ~65535U : sony_keep(s, d, 65535U)) : 0));
    } else if (op == 0x102 || (!v->strict && op == 0x132)) {
        put(s, t, d, ((op == 0x102 ? reg(s, x) + (int8_t)w : reg(s, x) - (int8_t)w) & 65535) |
            ((generated || (!v->strict && d < 8)) ? sony_keep(s, d, 65535U) : 0));
    } else if (op == 0x1f2 && d == 62 && *has_literal && !slot1) {
        compare(s, t, reg(s, x) & 65535, literal & 65535);
        *has_literal = false;
    } else if (op == 0x1a2 && *has_literal && !slot1) {
        put(s, t, d, (reg(s, x) & literal & 65535) |
            (!v->strict && (generated || d < 8) ? sony_keep(s, d, 65535U) : 0));
        *has_literal = false;
    } else if (op == 0x1e2 && *has_literal && !slot1) {
        a = reg(s, x) & literal & 65535;
        put(s, t, d, a);
        compare(s, t, a, 0);
        *has_literal = false;
    } else if ((op == 0x1ba || (!v->strict && op == 0x19a)) && *has_literal && !slot1) {
        a = op == 0x1ba ? (reg(s, x) | literal) : (reg(s, x) ^ literal);
        put(s, t, d, (a & 65535) |
            (!v->strict && (generated || d < 8) ? sony_keep(s, d, 65535U) : 0));
        *has_literal = false;
    } else if (!v->strict && (op == 0x181 || op == 0x199 || op == 0x1a1 || op == 0x1b1) &&
               *has_literal && !slot1) {
        a = op == 0x181 ? (reg(s, x) + literal) :
            op == 0x199 ? (reg(s, x) ^ literal) :
            op == 0x1a1 ? (reg(s, x) & literal) : (reg(s, x) - literal);
        put(s, t, d, (a & 255) | ((generated || d < 8) ? sony_keep(s, d, 255U) : 0));
        *has_literal = false;
    } else if ((op == 0x182 || op == 0x1b2) && *has_literal && !slot1) {
        a = op == 0x182 ? reg(s, x) + literal : reg(s, x) - literal;
        put(s, t, d, (a & 65535) |
            ((generated || (!v->strict && d < 8)) ? sony_keep(s, d, 65535U) : 0));
        *has_literal = false;
    } else if ((op == 0x134 && k == 2) || op == 0x136 ||
               (op == 0x1b6 && *has_literal && !slot1)) {
        uint32_t r;
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        a = reg(s, x) & 65535;
        if (op == 0x1b6) {
            b = literal & 65535;
            *has_literal = false;
        } else {
            b = (op == 0x136 ? (uint32_t)(int8_t)w : reg(s, y)) & 65535;
        }
        r = (a - b) & 65535;
        put(s, t, d, r | ((d < 8 || (!v->strict && generated && d != 62)) ?
                          sony_keep(s, d, 65535U) : 0));
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0x8d5) | (!r << 6) | ((r >> 15) << 7)
                       | (!__builtin_parity(r & 255) << 2) | (a < b)
                       | ((a ^ b ^ r) & 16) | ((((a ^ b) & (a ^ r)) >> 15) << 11);
    } else if (op == 0x0c8 && k == 3 && x == 63) {
        put(s, t, d, reg(s, y) & 255);
    } else if (op == 0x0c8 && ((k == 3 && x == y) || (k == 2 && y == 0))) {
        put(s, t, d, (int8_t)reg(s, x));
    } else if (w == 0x119aecff || w == 0x091aab01 || w == 0x1399ea01) {
        a = reg(s, x);
        put(s, t, d, (op == 0x119 ? a ^ 255 :
                      op == 0x091 ? a << 1 : a | 1) & 255);
    } else if (op == 0x0c8 && !y && k == 3) {
        put(s, t, d, (int16_t)reg(s, x));
    } else if (op == 0x140 && k == 3) {
        put(s, t, d, (reg(s, x) + reg(s, y)) & 65535);
    } else if (op == 0x113) {
        put(s, t, d, reg(s, x) & ~(int8_t)w);
    } else if (op == 0x133) {
        put(s, t, d, reg(s, x) - (int8_t)w);
    } else if ((op == 0x1eb || op == 0x1fb) && slot1) {
        if (!(s->flags & VALID)) {
            finish(s, "uninitialized-flags", 2);
        }
        test = ((op & 16) && (s->flags & Z)) || !!(s->flags & S) != !!(s->flags & O);
        put(s, t, d, test ? reg(s, x) : (int8_t)w);
    } else if (op == 0x092 && ((w & 255) == 4 || (generated && d < 8 && (w & 255) < 16) ||
                              (s->pc == 0x8e4b8 && w == 0x09200008))) {
        put(s, t, d, (reg(s, d) & 0xffff0000) | ((reg(s, x) << (w & 15)) & 65535));
    } else if (!v->strict && op == 0x092 && (w & 255) < 32) {
        unsigned sh = w & 31;
        uint32_t res = sh < 16 ? ((reg(s, x) << sh) & 65535U) : 0;
        put(s, t, d, ((generated || d < 8) ? sony_keep(s, d, 65535U) : 0) | res);
    } else if ((op == 0x150 && k == 3) || op == 0x153) {
        a = reg(s, x) & ~(op == 0x150 ? reg(s, y) : (uint32_t)(int8_t)w);
        compare(s, t, a, 0);
        put(s, t, d, a);
    } else if (op == 0x17b) {
        a = reg(s, x) | (int8_t)w;
        compare(s, t, a, 0);
        put(s, t, d, a);
    } else if ((op == 0x160 || op == 0x178) && (k == 3 || (!v->strict && k >= 1))) {
        uint32_t mask = k == 1 ? 255U : k == 2 ? 65535U : UINT32_MAX;
        a = reg(s, x) & mask;
        b = reg(s, y) & mask;
        a = (op == 0x160 ? a & b : a | b) & mask;
        compare(s, t, a << (k == 1 ? 24 : k == 2 ? 16 : 0), 0);
        put(s, t, d, a);
    } else if (generated && op == 0x118 && k == 2) {
        a = (reg(s, x) ^ reg(s, y)) & 65535;
        put(s, t, d, a | (generated ? sony_keep(s, d, 65535U) : 0));
    } else if (op == 0x138 && (k == 1 || k == 2)) {
        uint32_t mask = k == 1 ? 255 : 65535;
        a = (reg(s, x) | reg(s, y)) & mask;
        test = d == 46 && x < 4 && k == 1 && s->pc >= 0xf5bb0 && s->pc <= 0xf5e00;
        test |= s->pc >= 0x1789d8 && s->pc < 0x178ab0;
        if ((!v->strict && d < 62 && (s->initialized & (1ULL << d))) || v->reset_mode) {
            test = true;
        }
        put(s, t, d, a | (d < 8 || d == x || test ? reg(s, d) & ~mask : 0));
    } else if (generated && op == 0x109 && (!(w & 255) || !v->strict)) {
        if (!v->csr_valid[0]) {
            finish(s, "unmodeled-csr", 2);
        }
        a = (reg(s, x) + (v->csr[0] & 1) + (int8_t)w) & 255;
        put(s, t, d, sony_keep(s, d, 255U) | a);
    } else if (op == 0x10a && !v->strict) {
        if (!v->csr_valid[0]) {
            finish(s, "unmodeled-csr", 2);
        }
        a = (reg(s, x) + (v->csr[0] & 1) + (int8_t)w) & 65535;
        put(s, t, d, ((generated || d < 8) ? sony_keep(s, d, 65535U) : 0) | a);
    } else if (op == 0x10b && (!(w & 255) || (generated && (w & 255) == 1) || !v->strict)) {
        if (!v->csr_valid[0]) {
            finish(s, "unmodeled-csr", 2);
        }
        put(s, t, d, reg(s, x) + (v->csr[0] & 1) + (int8_t)w);
    } else if (!v->strict && (op == 0x129 || op == 0x12a || op == 0x12b)) {
        uint32_t mask = op == 0x129 ? 255U : op == 0x12a ? 65535U : UINT32_MAX;
        a = (reg(s, x) - (v->csr[0] & 1) - (int8_t)w) & mask;
        put(s, t, d, (op != 0x12b ? sony_keep(s, d, mask) : 0) | a);
    } else if (op == 0x172) {
        compare(s, t, reg(s, x) << 16, (uint32_t)(int8_t)w << 16);
        if (d != 62) {
            put(s, t, d, (reg(s, d) & ~65535U) | ((reg(s, x) - (int8_t)w) & 65535));
        }
    } else if (!v->strict && op == 0x174 && k >= 1 && k <= 3) {
        unsigned bits = 1U << (k + 2);
        uint32_t sign = 1U << (bits - 1);
        uint32_t mask = sign * 2 - 1;
        a = reg(s, x) & mask;
        b = reg(s, y) & mask;
        uint32_t r = (a - b) & mask;
        bool ovf = ((a ^ b) & (a ^ r) & sign) != 0;
        if (t->flags) {
            finish(s, "flags-collision", 2);
        }
        t->flags = VALID | (!r ? Z : 0) | ((r & sign) ? S : 0) | (a < b ? C : 0) | (ovf ? O : 0);
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0x8d5U) | (!r << 6) | (!!(r & sign) << 7) |
                       (a < b) | ((a ^ b ^ r) & 16) | (ovf << 11) |
                       (!__builtin_parity(r & 255) << 2);
        put(s, t, d, r | (k < 3 && (generated || d < 8) ? sony_keep(s, d, mask) : 0));
    } else if (op == 0x170 && (d == 62 || !v->strict) && (k == 1 || k == 2)) {
        unsigned shift = k == 1 ? 24 : 16;
        uint32_t mask = k == 1 ? 255U : 65535U;
        compare(s, t, reg(s, x) << shift, reg(s, y) << shift);
        if (d != 62) {
            put(s, t, d, ((reg(s, x) - reg(s, y)) & mask) |
                ((!v->strict && (generated || d < 8)) ? sony_keep(s, d, mask) : 0));
        }
    } else if (op == 0x125 && (d == 62 || generated)) {
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        a = reg(s, x) & w & 255;
        if (d != 62) {
            put(s, t, d, (reg(s, d) & ~255U) | a);
        }
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0x8d5) | (!a << 6) | (a & 128)
                       | (!__builtin_parity(a) << 2);
    } else if ((op == 0x106 || op == 0x107) ||
               ((!v->strict || (generated && !slot1)) &&
                (op == 0x186 || op == 0x187) && *has_literal) ||
               (op == 0x104 && k >= 2)) {
        uint32_t sign = (op == 0x104 ? k : (op & 3)) == 2 ? 0x8000 : 0x80000000;
        uint32_t mask = sign * 2 - 1;
        uint32_t rhs = (op == 0x104 ? reg(s, y) : op >= 0x186 ? literal : (uint32_t)(int8_t)w) & mask;
        if (op >= 0x186) {
            *has_literal = false;
        }
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        a = reg(s, x) & mask;
        b = (a + rhs) & mask;
        put(s, t, d, b | (mask < UINT32_MAX && (generated || d < 8) ? sony_keep(s, d, mask) : 0));
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0x8d5) | ((uint64_t)a + rhs > mask)
                       | (!b << 6) | (!!(b & sign) << 7)
                       | (!!(~(a ^ rhs) & (a ^ b) & sign) << 11)
                       | ((a ^ rhs ^ b) & 16)
                       | (!__builtin_parity(b & 255) << 2);
    } else if ((generated && op == 0x0a9 && (w & 255) == 1) ||
               (!v->strict && (op == 0x0a1 || op == 0x0a2 || op == 0x0a3 || op == 0x0a9) && (w & 255) < 32)) {
        unsigned bits = (op == 0x0a3) ? 32 : (op == 0x0a2) ? 16 : 8;
        uint32_t mask = (bits == 32) ? UINT32_MAX : ((1U << bits) - 1);
        unsigned shift = (w & 255) & (bits - 1);
        a = reg(s, x) & mask;
        if (shift) {
            a = (op == 0x0a9) ? (((a >> shift) | (a << (bits - shift))) & mask) :
                                (((a << shift) | (a >> (bits - shift))) & mask);
        }
        put(s, t, d, (bits < 32 && (d < 8 || generated) ? sony_keep(s, d, mask) : 0) | a);
    } else if (!v->strict && (op == 0x0a0 || op == 0x0a8) && k >= 1 && k <= 3) {
        unsigned bits = 8U << (k - 1);
        uint32_t mask = (1ULL << bits) - 1;
        unsigned shift = reg(s, y) & (bits - 1);
        a = reg(s, x) & mask;
        if (shift) {
            a = (op == 0x0a8) ? (((a >> shift) | (a << (bits - shift))) & mask) :
                                (((a << shift) | (a >> (bits - shift))) & mask);
        }
        put(s, t, d, (k < 3 && (d < 8 || generated) ? sony_keep(s, d, mask) : 0) | a);
    } else if ((op == 0x0aa && ((!v->strict && (w & 255) <= 31) || ((w & 255) > 0 && (w & 255) < 16))) ||
               (op == 0x0ab && ((!v->strict && (w & 255) <= 31) || ((w & 255) > 0 && (w & 255) < 32)))) {
        a = reg(s, x);
        if (op == 0x0aa) {
            unsigned shift = w & 15;
            uint32_t lo = shift ? (((a << (16 - shift)) & 65535) | ((a & 65535) >> shift)) : (a & 65535);
            a = ((!v->strict || d < 8 || !generated) ? (a & 0xffff0000) : 0) | lo;
        } else {
            unsigned shift = w & 31;
            if (shift) {
                a = ror32(a, shift);
            }
        }
        put(s, t, d, a);
    } else if (((op == 0x10c || op == 0x12c) && k >= 2) ||
               (!v->strict && (op == 0x10e || op == 0x10f || op == 0x12e || op == 0x12f ||
                               ((op == 0x18e || op == 0x18f || op == 0x1ae || op == 0x1af) &&
                                *has_literal && !slot1)))) {
        bool is_reg = (op == 0x10c || op == 0x12c);
        bool is_lit = (op >= 0x180);
        uint32_t sign = (is_reg ? k == 2 : !(op & 1)) ? 0x8000U : 0x80000000U;
        uint32_t mask = sign * 2 - 1;
        uint64_t sum;
        uint32_t result, overflow;
        bool sub = (op & 0x20) != 0;
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        a = reg(s, x) & mask;
        if (is_reg) {
            b = reg(s, y) & mask;
        } else if (is_lit) {
            b = literal & mask;
            *has_literal = false;
        } else {
            b = (uint32_t)(int8_t)w & mask;
        }
        sum = sub ? (uint64_t)a - b - (v->csr[0] & 1) :
                    (uint64_t)a + b + (v->csr[0] & 1);
        result = sum & mask;
        overflow = (sub ? a ^ b : ~(a ^ b)) & (result ^ a) & sign;
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0x8d5) | (sum > mask) |
                       (!result << 6) | (!!(result & sign) << 7) |
                       (!__builtin_parity(result & 255) << 2) |
                       ((result ^ a ^ b) & 16) | (!!overflow << 11);
        put(s, t, d, result | (mask < UINT32_MAX && (generated || d < 8) ? sony_keep(s, d, mask) : 0));
    } else if (((op == 0x104 || op == 0x10c || op == 0x12c || op == 0x134) && k == 1) ||
               (generated && (op == 0x105 || (op == 0x10d && !(w & 255)))) ||
               (!v->strict && (op == 0x10d || op == 0x12d)) ||
               (s->pc == 0x8e4c0 && w == 0x10502200) ||
               ((generated || (d == 36 && x == 28)) &&
                (op == 0x0c5 || op == 0x0f5) && (w & 255) == 1) ||
               (op == 0x135 && (d == 62 || generated))) {
        uint32_t sum, carry, overflow;
        bool sub = op == 0x134 || op == 0x135 || op == 0x0f5 || op == 0x12c || op == 0x12d;
        bool unary = op == 0x0c5 || op == 0x0f5;

        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        a = reg(s, x) & 255;
        b = unary ? 1 : (op == 0x135 || op == 0x105 || op == 0x10d || op == 0x12d) ? w & 255 : reg(s, y) & 255;
        sum = sub ? a - b - ((op == 0x12c || op == 0x12d) && (v->csr[0] & 1)) :
                    a + b + ((op == 0x10c || op == 0x10d) && (v->csr[0] & 1));
        carry = unary ? v->csr[0] & 1 : sum > 255;
        sum &= 255;
        overflow = ((sub ? a ^ b : ~(a ^ b)) & (sum ^ a)) >> 7 & 1;
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0x8d5) | (!sum << 6) | carry |
                       (sum & 128) | (!__builtin_parity(sum) << 2) |
                       ((sum ^ a ^ b) & 16) | (overflow << 11);
        put(s, t, d, sum | (((generated || (!v->strict && d < 8)) && d != 62) ||
                            s->pc == 0x8e460 || s->pc == 0x8e4c0 ?
                            (v->strict ? (reg(s, d) & ~255U) : sony_keep(s, d, 255U)) : 0));
    } else if (((op == 0x124 || op == 0x11c || op == 0x13c || op == 0x094) && k)
               || (op == 0x09c && k) || (op == 0x08c && (k == 3 || (!v->strict && k))) ||
               (generated && op == 0x08f && (w & 255) == 3) ||
               (generated && op == 0x11d) ||
               (generated && (op == 0x095 || op == 0x09d)) ||
               op == 0x096 || op == 0x097 || op == 0x09e || op == 0x126 ||
               (op >= 0x13d && op <= 0x13f) ||
               (!v->strict && ((op >= 0x08d && op <= 0x08f) || op == 0x095 || op == 0x09d ||
                               op == 0x09f || (op >= 0x11d && op <= 0x11f) || op == 0x125))
               || ((op == 0x19e || op == 0x1a6 || op == 0x1be || op == 0x1bf ||
                    (!v->strict && (op == 0x19d || op == 0x19f || op == 0x1a5 || op == 0x1bd))) &&
                   !slot1 && *has_literal)) {
        bool immediate = (op >= 0x08d && op <= 0x08f) || (op >= 0x095 && op <= 0x097) ||
                         (op >= 0x09d && op <= 0x09f) || (op >= 0x11d && op <= 0x11f) ||
                         op == 0x125 || op == 0x126 || (op >= 0x13d && op <= 0x13f) ||
                         op >= 0x19d;
        unsigned bits = 8U << ((immediate ? (op & 3) : k) - 1);
        uint32_t mask = (1ULL << bits) - 1;
        uint32_t carry = 0, overflow = 0;
        if (!v->csr_valid[0] || t->csr_write) {
            finish(s, "unmodeled-csr", 2);
        }
        a = reg(s, x) & mask;
        b = immediate ? ((int8_t)w & mask) : reg(s, y) & mask;
        if (op >= 0x19d) {
            b = literal & mask;
            *has_literal = false;
        }
        if ((op >= 0x08c && op <= 0x08f) || (op >= 0x094 && op <= 0x097) ||
            (op >= 0x09c && op <= 0x09f)) {
            if (!v->strict) {
                b &= 31;
            }
            if (b == 0) {
                put(s, t, d, a | (bits < 32 && (d < 8 || (generated && d != 62)) ?
                                   reg(s, d) & ~mask : 0));
                return true;
            }
            if (b > 31) {
                finish(s, "shift-count", 2);
            }
            if (op >= 0x08c && op <= 0x08f) {
                carry = (a >> (b - 1)) & 1;
                a = ((uint32_t)(sextract32(a, 0, bits) >> b)) & mask;
            } else if (op >= 0x09c) {
                carry = (a >> (b - 1)) & 1;
                a >>= b;
            } else {
                carry = b <= bits ? (a >> (bits - b)) & 1 : 0;
                a = a << b & mask;
            }
            if (b == 1) {
                overflow = ((reg(s, x) ^ a) >> (bits - 1)) & 1;
            }
        } else {
            a = ((op & 0x7c) == 0x24) ? (a & b) :
                ((op & 0x7c) == 0x1c) ? (a ^ b) : (a | b);
        }
        put(s, t, d, a | (bits < 32 && (d < 8 || (generated && d != 62)) ?
                           reg(s, d) & ~mask : 0));
        t->csr_write = true;
        t->csr = 0;
        t->csr_value = (v->csr[0] & ~0x8d5) | (!a << 6) | carry |
                       ((a >> (bits - 1)) << 7) | (!__builtin_parity(a & 255) << 2) |
                       (overflow << 11);
    } else {
        return false;
    }
    return true;
}

/* Use the high bit only as a pending-store queue tag. No modeled guest
 * RAM address is above 512 MiB and native data is bounded to 16 MiB. */
static unsigned sony_shadow(CPUTM5State *s, uint32_t addr)
{
    if (addr < 0xc0000 || addr >= 0x100000) {
        return 0;
    }
    unsigned slot = (addr - 0xc0000) >> 14;
    unsigned index = slot >= 12 ? 0x59 : 0x5a + slot / 2;
    return (s->data[0x221da0 + index] >> ((slot >= 12 || (slot & 1)) ? 4 : 0)) & 3;
}

/* The first two dwords beyond DRAM are unassigned, just as on the
 * i386 board. Only the Phoenix end-of-memory probe is established. */
static bool sony_unassigned_probe(CPUTM5State *s, uint32_t addr, unsigned size)
{
    SonyTM5 *v = s->sony;
    return (addr == (VAIO_TOM << 16) || addr == (VAIO_TOM << 16) + 4) &&
           size == 4 && v->cfg[0x29] == 0x08000000 && v->local_valid[0x23] &&
           !(v->local[0x23] & 0x80000000U);
}

static bool sony_readonly_shadow(CPUTM5State *s, uint32_t addr, unsigned size)
{
    SonyTM5 *v = s->sony;
    if (sony_unassigned_probe(s, addr, size)) {
        return true;
    }
    /* The same immutable system ROM as the i386 machine. Phoenix
     * probes this alias at G FD58A. Never implement flash writes. */
    if (addr >= 0xfff80000 && size == 1 && v->local_valid[0x23] &&
        !(v->local[0x23] & 0x80000000U)) {
        return true;
    }
    return addr >= 0xc0000 && addr <= 0x100000 - size &&
           v->cfg[0x29] == 0x08000000 && v->local_valid[0x23] &&
           !(v->local[0x23] & 0x80000000U) &&
           ((sony_shadow(s, addr) == 1 && sony_shadow(s, addr + size - 1) == 1) ||
            (addr >= 0xd0000 && addr <= 0xd8000 - size && !sony_shadow(s, addr)));
}

static bool sony_smram(CPUTM5State *s, uint32_t addr)
{
    SonyTM5 *v = s->sony;
    return v->cfg[0x29] == 0x08000000 && addr >= 0xa0000 && addr < 0xc0000 &&
           (s->data[0x221e12] & 8) &&
           ((s->data[0x221e12] & 0x40) || (v->local[0x28] & 1));
}

static inline uint32_t sony_lanes(CPUTM5State *s, uint32_t key, uint8_t *missing);

/* 32-bit x86 2-level page-table walk (4 KiB + 4 MiB PSE). */
static bool sony_translate_linear(CPUTM5State *s, uint32_t lin, bool is_write,
                                  bool is_user, bool wp, uint32_t *phys_out,
                                  uint32_t *err_out)
{
    SonyTM5 *v = s->sony;
    if (!(v->local[0x23] & 0x80000000U)) {
        *phys_out = lin;
        return true;
    }
    uint32_t cr3 = v->local[0x25] & 0xfffff000U;
    bool pse = (v->local[0x26] & 0x10U) != 0;
    uint32_t pde_pa = cr3 + ((lin >> 22) << 2);
    if (pde_pa >= (VAIO_TOM << 16)) {
        *err_out = (is_write ? 2 : 0) | (is_user ? 4 : 0);
        return false;
    }
    uint8_t missing;
    uint32_t pde = sony_lanes(s, pde_pa | 0x80000000U, &missing);
    if (!(pde & 1)) {
        *err_out = (is_write ? 2 : 0) | (is_user ? 4 : 0);
        return false;
    }
    if (pse && (pde & 0x80)) {
        if (is_user && !(pde & 4)) {
            *err_out = 1 | (is_write ? 2 : 0) | 4;
            return false;
        }
        if (is_write && !(pde & 2) && (is_user || wp)) {
            *err_out = 1 | 2 | (is_user ? 4 : 0);
            return false;
        }
        uint32_t ad = 0x20U | (is_write ? 0x40U : 0U);
        if ((pde & ad) != ad) {
            stl_le_p(v->guest_ram + pde_pa, pde | ad);
        }
        *phys_out = (pde & 0xffc00000U) | (lin & 0x003fffffU);
        return true;
    }
    uint32_t pte_pa = (pde & 0xfffff000U) + (((lin >> 12) & 0x3ffU) << 2);
    if (pte_pa >= (VAIO_TOM << 16)) {
        *err_out = (is_write ? 2 : 0) | (is_user ? 4 : 0);
        return false;
    }
    uint32_t pte = sony_lanes(s, pte_pa | 0x80000000U, &missing);
    if (!(pte & 1)) {
        *err_out = (is_write ? 2 : 0) | (is_user ? 4 : 0);
        return false;
    }
    uint32_t eff = pde & pte;
    if (is_user && !(eff & 4)) {
        *err_out = 1 | (is_write ? 2 : 0) | 4;
        return false;
    }
    if (is_write && !(eff & 2) && (is_user || wp)) {
        *err_out = 1 | 2 | (is_user ? 4 : 0);
        return false;
    }
    if (!(pde & 0x20U)) {
        stl_le_p(v->guest_ram + pde_pa, pde | 0x20U);
    }
    uint32_t ad = 0x20U | (is_write ? 0x40U : 0U);
    if ((pte & ad) != ad) {
        stl_le_p(v->guest_ram + pte_pa, pte | ad);
    }
    *phys_out = (pte & 0xfffff000U) | (lin & 0xfffU);
    return true;
}

static uint32_t sony_page_address(CPUTM5State *s, Delta *t, uint32_t addr)
{
    SonyTM5 *v = s->sony;
    if (!v->strict && (v->local[0x23] & 0x80000000U)) {
        uint32_t phys = 0, err = 0;
        bool is_user = !(t && t->force_supervisor) && (v->cfg[0x02] & 8U) != 0;
        bool wp = !(t && t->force_supervisor) && ((v->local[0x23] & 0x10000U) != 0);
        if (!sony_translate_linear(s, addr, false, is_user, wp, &phys, &err)) {
            if (t) {
                sony_trap(t, (err & 1) ? 0x84 : 14, addr);
                return 0;
            }
            fprintf(stderr, "PF page-addr lin=%08x err=%x cr3=%08x\n", addr, err, v->local[0x25]);
            finish(s, "page-fault", 2);
        }
        addr = phys;
    }
    if (!sony_smram(s, addr)) {
        return addr;
    }
    /* N 116fa0..116fc8, first remap window in 16 KiB units. */
    if ((v->strict && (v->scratch[0x4d] != 0xff00 || v->scratch[0x4e] != 0x8f40000 ||
         ((v->scratch[0x4f] || v->scratch[0x50]) &&
          (v->scratch[0x4f] != 0xff00 || v->scratch[0x50] != 0xfc000000)))) ||
        !(v->scratch[0x4d] & (1U << ((addr >> 14) & 15)))) {
        finish(s, "smram-window", 2);
    }
    return addr + v->scratch[0x4e];
}

static uint32_t sony_guest_word(CPUTM5State *s, Delta *t, uint32_t addr, unsigned access)
{
    SonyTM5 *v = s->sony;
    uint32_t page = addr & ~4095U;

    if (addr & 3) {
        finish(s, "alignment", 2);
    }
    if (!v->local_valid[0x23] || (v->strict && (v->local[0x23] & 0x80000000U))) {
        finish(s, "guest-paging", 2);
    }
    if (!v->strict && (v->local[0x23] & 0x80000000U)) {
        uint32_t phys = 0, err = 0;
        bool is_user = !(t && t->force_supervisor) && (v->cfg[0x02] & 8U) != 0;
        bool wp = !(t && t->force_supervisor) && ((v->local[0x23] & 0x10000U) != 0);
        if (!sony_translate_linear(s, addr, access == 2, is_user, wp, &phys, &err)) {
            if (t) {
                sony_trap(t, (err & 1) ? 0x84 : 14, addr);
                return 0;
            }
            fprintf(stderr, "PF guest-word lin=%08x access=%u user=%d err=%x cr3=%08x\n",
                    addr, access, is_user, err, v->local[0x25]);
            finish(s, "page-fault", 2);
        }
        addr = phys;
        page = addr & ~4095U;
    }
    if (sony_smram(s, addr)) {
        return addr | 0x80000000U;
    }
    if (v->cfg[0x29] == 0x08000000 && addr >= 0xa0000 && addr < 0xc0000 && access == 2) {
        return addr | 0x40000000U;
    }
    if (v->cfg[0x29] == 0x08000000 &&
        (addr < 0xa0000 || (addr >= 0x100000 && addr < (VAIO_TOM << 16)) ||
         (sony_shadow(s, addr) & access))) {
        return addr | 0x80000000U;
    }
    if (!v->strict && access == 2 && v->cfg[0x29] == 0x08000000 &&
        addr >= 0xc0000000U && addr < 0xfff80000U) {
        if (t) {
            t->mmio = true;
        }
        return addr;
    }
    if (!v->strict && access == 2 && v->cfg[0x29] == 0x08000000 &&
        ((addr >= 0xc0000 && addr < 0x100000 && !(sony_shadow(s, addr) & 2)) ||
         addr >= 0xfff80000)) {
        return 0x20000000U;
    }
    if (v->cfg[0x29] == 0x40000000) {
        for (unsigned i = 0; i < ARRAY_SIZE(vaio_geometry_alias); i++) {
            if (page == vaio_geometry_alias[i]) {
                return 0x80000000U | (addr & 4095);
            }
        }
        switch (page) {
        case 0: case 4 << 20: case 8 << 20: case 16 << 20:
        case 64 << 20: case 256 << 20: case 512 << 20:
            return 0x80000000U | addr;
        }
    }
    finish(s, "guest-ram", 2);
}

/* Flat guest RAM + present-lane bitmap (1 byte per 32-bit word). */
static inline uint32_t sony_lanes(CPUTM5State *s, uint32_t key, uint8_t *missing)
{
    for (unsigned i = s->pending; i; i--) {
        if (s->addr[i - 1] == key) {
            *missing = s->missing[i - 1];
            return s->value[i - 1];
        }
    }
    SonyTM5 *v = s->sony;
    uint32_t off = sony_guest_offset(key);
    uint8_t present = qatomic_read(&v->guest_present[off >> 2]);
    *missing = (~present) & 15;
    return ldl_le_p(v->guest_ram + off);
}

static uint32_t sony_read(CPUTM5State *s, Delta *t, uint32_t addr, uint32_t n)
{
    uint32_t off;
    uint32_t result = 0;
    unsigned i;

    uint32_t orig_addr = addr;
    if (!s->sony->strict && (s->sony->local[0x23] & 0x80000000U)) {
        if (n <= 4 && (addr & 3) + n > 4) {
            uint32_t first = 4 - (addr & 3);
            result = sony_read(s, t, addr, first);
            if (t->trap) {
                return 0;
            }
            result |= sony_read(s, t, addr + first, n - first) << (8 * first);
            if (t->trap) {
                return 0;
            }
            goto done;
        }
        uint32_t phys = 0, err = 0;
        bool is_user = !(t && t->force_supervisor) && (s->sony->cfg[0x02] & 8U) != 0;
        bool wp = !(t && t->force_supervisor) && ((s->sony->local[0x23] & 0x10000U) != 0);
        if (!sony_translate_linear(s, addr, false, is_user, wp, &phys, &err)) {
            if (t) {
                sony_trap(t, (err & 1) ? 0x84 : 14, addr);
                return 0;
            }
            fprintf(stderr, "PF read lin=%08x n=%u user=%d err=%x cr3=%08x\n",
                    addr, n, is_user, err, s->sony->local[0x25]);
            finish(s, "page-fault", 2);
        }
        if (phys >= 0xfff80000) {
            off = phys - 0xfff80000;
            for (i = 0; i < n; i++) {
                result |= (uint32_t)s->rom[0x180000 + off + i] << (8 * i);
            }
            goto done;
        }
        if (phys >= 0xa0000 && phys < 0xc0000 && !sony_smram(s, phys)) {
            uint8_t bytes[4] = { 0 };
            BQL_LOCK_GUARD();
            address_space_read(s->sony->pci_mem, phys, MEMTXATTRS_UNSPECIFIED, bytes, n);
            result = ldl_le_p(bytes);
            goto done;
        }
        if (phys < (VAIO_TOM << 16)) {
            uint8_t missing;
            result = sony_lanes(s, (phys & ~3U) | 0x80000000U, &missing);
            result = (result >> ((phys & 3) * 8)) & ((1ULL << (8 * n)) - 1);
            goto done;
        }
        uint8_t bytes[4] = { 0 };
        BQL_LOCK_GUARD();
        address_space_read(s->sony->pci_mem, phys, MEMTXATTRS_UNSPECIFIED, bytes, n);
        result = ldl_le_p(bytes);
        goto done;
    }
    (void)orig_addr;
    if (addr >= 0xfff80000) {
        off = addr - 0xfff80000;
    } else if (!s->sony->strict && addr >= 0xa0000 && addr < 0xc0000 &&
               !sony_smram(s, addr)) {
        uint8_t bytes[4] = { 0 };
        {
            BQL_LOCK_GUARD();
            address_space_read(s->sony->pci_mem, addr, MEMTXATTRS_UNSPECIFIED, bytes, n);
        }
        result = ldl_le_p(bytes);
        goto done;
    } else if (addr >= 0xfc100000 && addr < 0xfc100100 && n == 1) {
        uint8_t bytes[4] = { 0 };
        MemTxResult tx;
        {
            BQL_LOCK_GUARD();
            tx = address_space_read(s->sony->pci_mem, addr, MEMTXATTRS_UNSPECIFIED,
                                    bytes, n);
        }
        if (tx != MEMTX_OK) {
            finish(s, "pci-edid", 2);
        }
        result = ldl_le_p(bytes);
        goto done;
    } else if (addr >= 0xfea00000 && addr < 0xfea10000 && n && n <= 4) {
        /* G 52377 probes each enabled PCI expansion ROM at this base.
         * The device owns the ROM data and controls BAR visibility. */
        uint8_t bytes[4] = { 0 };
        MemTxResult tx;
        {
            BQL_LOCK_GUARD();
            tx = address_space_read(s->sony->pci_mem, addr, MEMTXATTRS_UNSPECIFIED,
                                    bytes, n);
        }
        if (tx != MEMTX_OK && !(tx == MEMTX_DECODE_ERROR && addr == 0xfea00000 && n == 2)) {
            finish(s, "pci-rom", 2);
        }
        result = ldl_le_p(bytes);
        goto done;
    } else if (addr >= 0xe0000 && addr < 0x100000 && !(sony_shadow(s, addr) & 1)) {
        off = addr - 0x80000;
    } else if (sony_unassigned_probe(s, addr, n)) {
        goto done;
    } else if (addr >= 0xd0000 && addr <= 0xd8000 - n && n >= 1 && n <= 4 &&
               !sony_shadow(s, addr)) {
        /* SMM KBC and the absent PC Card's d4000..d7fff window.
         * At G f8b1b Phoenix has selected pages d4..d7 via 3e0/3e1. */
        goto done;
    } else if ((addr == 0xc0000 || (addr >= 0xc8000 && addr < 0xe0000)) &&
               (!(addr & 2047) || (addr >= 0xcc000 && !(addr & 511))) &&
               n == 2 && !(sony_shadow(s, addr) & 1)) {
        /* G 55044/5206a probe empty option ROM slots before VGA setup.
         * G 7be55 scans for AA55 in smaller, 512-byte steps. */
        goto done;
    } else if (!s->sony->strict && addr >= 0xc0000000U && addr < 0xfff80000U &&
               n >= 1 && n <= 4) {
        uint8_t bytes[4] = { 0 };
        {
            BQL_LOCK_GUARD();
            address_space_read(s->sony->pci_mem, addr, MEMTXATTRS_UNSPECIFIED, bytes, n);
        }
        result = ldl_le_p(bytes);
        goto done;
    } else if (n <= 4 && (addr & 3) + n > 4) {
        uint32_t first = 4 - (addr & 3);
        result = sony_read(s, t, addr, first);
        result |= sony_read(s, t, addr + first, n - first) << (8 * first);
        goto done;
    } else if (n >= 1 && n <= 4) {
        uint32_t key = sony_guest_word(s, t, addr & ~3U, 1);
        uint8_t missing;
        result = sony_lanes(s, key, &missing);
        if (s->sony->strict && (missing & (((1U << n) - 1) << (addr & 3)))) {
            finish(s, "guest-uninitialized", 2);
        }
        result = (result >> ((addr & 3) * 8)) & ((1ULL << (8 * n)) - 1);
        goto done;
    } else {
        finish(s, "alignment", 2);
    }
    if (n > 0x80000 - off) {
        finish(s, "unmapped", 2);
    }
    for (i = 0; i < n; i++) {
        result |= (uint32_t)s->rom[0x180000 + off + i] << (8 * i);
    }
done:
    t->fetch = true;
    t->guest = addr;
    t->width = n;
    t->fetched = result;
    return result;
}

static bool sony_pci_external(uint32_t p)
{
    unsigned bus = (p >> 16) & 255;
    unsigned devfn = (p >> 8) & 255;
    return bus != 0 || (devfn != 0x38 && devfn != 0x88);
}

static uint32_t sony_pci_access(CPUTM5State *s, Delta *t, bool apply)
{
    unsigned mask = t->pci_enable;
    unsigned shift = ctz32(mask);
    unsigned len = ctpop32(mask);
    uint32_t p = t->pci_address + shift;

    if (len == 3 || (p & (len - 1)) || mask != (((1U << len) - 1) << shift)) {
        finish(s, "pci-lanes", 2);
    }
    if (!apply) {
        return 0;
    }
    BQL_LOCK_GUARD();
    if (t->pci_write) {
        pci_data_write(s->sony->pci, p, t->pci_value >> (8 * shift), len);
    }
    return (pci_data_read(s->sony->pci, p, len) & ((1ULL << (8 * len)) - 1)) << (8 * shift);
}

static uint8_t *sony_pci_byte(CPUTM5State *s, uint32_t p)
{
    SonyTM5 *v = s->sony;
    unsigned r = p & 255;
    switch (p & ~255U) {
    case 0x80003800U:
        return !v->strict || r < 0x10 || (r >= 0x2c && r <= 0x2f) ||
               r == 0x6e || r == 0x6f || r == 0x74 ||
               v->isa_valid[r] ? &v->isa[r] : NULL;
    case 0x80008800U:
        /* M7101 setup table after POST 0F. */
        if (!v->strict || r < 0x10 || (r >= 0x2c && r <= 0x2f) || r == 0xdc || r == 0xdd ||
            v->pmu_valid[r] || (r >= 0x40 && r <= 0x54) ||
            r == 0x5a || r == 0x63 || r == 0x66 || r == 0x67 ||
            (r >= 0x6b && r <= 0x73) || (r >= 0x75 && r <= 0x79) ||
            r == 0x7b || r == 0x7f || r == 0x81 || r == 0x84 || r == 0xb1 ||
            r == 0xb3 || r == 0xb4 || r == 0xb7 || r == 0xb8 || r == 0xbb ||
            (r >= 0x98 && r <= 0x9b) || (r >= 0xa8 && r <= 0xab) ||
            r == 0xbf || r == 0xc0 || r == 0xc2 || r == 0xc4 || r == 0xf0) {
            return &v->pmu[r];
        }
        return NULL;
    default:
        return NULL;
    }
}

static bool sony_ide_port(uint32_t port)
{
    return (port >= 0x1f1 && port <= 0x1f7) || (port >= 0x171 && port <= 0x177) ||
           port == 0x3f6 || port == 0x376 || port == 0x1400 || port == 0x1402;
}

static bool sony_isa_port(uint32_t port)
{
    if (sony_ide_port(port)) {
        return true;
    }
    switch (port) {
    case 0xe9: case 0xf4:           /* opt-in ISA debug console and exit */
    case 0x08: case 0x0b: case 0x0d:
    case 0xd0: case 0xd2: case 0xd4: case 0xd6: case 0xda: /* DMA */
    case 0x20: case 0x21: case 0xa0: case 0xa1:
    case 0x4d0: case 0x4d1:           /* PIC */
    case 0x60: case 0x64:             /* i8042 */
    case 0x3b4: case 0x3b5: case 0x3d4: case 0x3d5: /* VGA CRTC */
    case 0x3c0 ... 0x3c2: case 0x3c4 ... 0x3c6:
    case 0x3c8: case 0x3c9: case 0x3cc: case 0x3ce: case 0x3cf:
    case 0x3da:                     /* VGA */
        return true;
    default:
        return false;
    }
}

static bool sony_isapnp(SonyTM5 *v, uint32_t port)
{
    /* Phoenix probes two READ_DATA choices at G 50c0b..50c31. */
    return (port == 0x20b || port == 0x20f) && v->csr[17] == 0x4f35;
}

static bool sony_legacy_probe(uint32_t port)
{
    /* PCG-C1MSX lacks external serial and parallel ports. */
    switch (port) {
    case 0x2e8 ... 0x2ef: case 0x2f8 ... 0x2ff:
    case 0x3e8 ... 0x3ef: case 0x3f8 ... 0x3ff:
    case 0x278 ... 0x27a: case 0x378 ... 0x37a: case 0x3bc ... 0x3be:
    case 0x67a: case 0x77a: case 0x7be: /* ECP control */
    case 0x3f2: case 0x3f4: /* No floppy controller on the modeled board. */
    case 0x3e0: case 0x3e1: /* No legacy PC Card index/data ports. */
        return true;
    default:
        return false;
    }
}

static bool sony_out8(uint32_t port)
{
    switch (port) {
    case 0x40 ... 0x43:              /* PIT */
    case 0x61:                       /* speaker and timer gate */
    case 0x70: case 0x71:            /* RTC */
    case 0x72: case 0x73:            /* unpopulated extended CMOS */
    case 0x80: case 0xed:            /* POST and delay */
    case 0xb1:                      /* M7101 software SMI */
    case 0x279: case 0xa79:          /* No ISA PnP cards attached. */
    case 0x370: case 0x371:          /* unpopulated Super I/O */
    case 0x3b8: case 0x3d8:          /* legacy video mode */
    case 0x402:                      /* SeaVGABIOS debug port */
    case 0xff22:                     /* no M5451 */
    case 0xf0: case 0xf1:            /* PC coprocessor latch and reset */
    case 0x8000 ... 0x8007:         /* ALi PM1 */
    case 0x8020 ... 0x8027:         /* ALi GPE registers */
    case 0x8040 ... 0x8047:         /* ALi SMBus */
        return true;
    default:
        return false;
    }
}

static bool sony_lsu(CPUTM5State *s, Delta *t, uint32_t w)
{
    SonyTM5 *v = s->sony;
    unsigned op = w >> 20, d = (w >> 14) & 63;
    unsigned x = (w >> 8) & 63, y = (w >> 2) & 63;
    unsigned k = w & 3, index = w & 255;
    uint32_t a, n, off, value;
    int i;

    /* Hot path: native CMS RAM loads and stores (spaces 4/20 and 12/28). */
    if (((op == 0x40 || op == 0x50 || (op == 0x58 && k == 3)) && (x == 4 || x == 20) &&
         k) || (op == 0x44 && (d == 12 || d == 28) && k) ||
         ((op == 0x54 || op == 0x5c) && (d == 12 || d == 28) && k == 3)) {
        a = reg(s, y);
        if ((op == 0x40 || op == 0x44) && (a & ((1U << (k - 1)) - 1))) {
            finish(s, "alignment", 2);
        }
        off = (a & ~3U) - s->data_base;
        if (off >= s->data_len) {
            finish(s, "unmapped", 2);
        }
        if (v->strict && !v->reset_mode &&
            !((a >= SONY_CMS && a + (1u << (k - 1)) <= SONY_CMS + SONY_LENGTH) ||
              a == 0x222208 || a == 0x222200 || a == 0x222910 ||
              a == 0x2220c8 || a == 0x2220cc ||
              (a >= 0x2220b8 && a < 0x2220c4) ||
              (a >= 0x221da0 && a < 0x2220a0) ||
              (a >= 0x219bd0 && a < 0x221bd0) ||
              a < 0x80 || a == 0xffc || a == 0x221d3c ||
              a == 0x221c2c || a == 0x222250 || a == 0x2229d8 ||
              (a >= 0x2100f0 && a < 0x210110) ||
              (a >= 0x2101c0 && a < 0x2199c0) ||
              (a >= 0x20a618 && a < 0x20a664) ||
              (a >= 0x2199c0 && a < 0x219bc8) ||
              (a >= 0x221d80 && a < 0x221d9c) ||
              (a >= 0x222234 && a < 0x222250) ||
              (a >= 0x243db0 && a < 0x243dcc) ||
              (a >= 0x242a98 && a < 0x242aac) ||
              (a >= 0x1bd074 && a < 0x1c81fc) ||
              (a >= 0x1c9504 && a < 0x1c9518) ||
              off == 0x221c78 || (a >= 0x1ca360 && a < 0x20a614) ||
              (a >= 0x222104 && a < 0x222144) ||
              (a >= 0x243de0 && a < 0x24bebc) ||
              (a >= SONY_OEM && a < SONY_OEM + 0x1000) ||
              (a >= 0x4000 && a < 0x20000) ||
              a == 0x20a65c ||
              (a >= 0x222918 && a < 0x242a98) ||
              (a >= 0x24c210 && a < 0x24e210) ||
              (a >= 0x24bebc && a < 0x24bee8) ||
              (a >= 0x2220a0 && a < 0x2220a4) ||
              (a >= 0x222144 && a < 0x222148) ||
              (a >= 0x222148 && a < 0x2221fc) ||
              (a >= 0x219bcc && a < 0x219bd0) ||
              (a >= 0x20000 && a < 0x20004) ||
              (a >= 0x243dcc && a < 0x243dd0) ||
              (a >= 0x24e210 && a < 0x24e240) ||
              (a >= 0x221c28 && a < 0x221c2c) ||
              (a >= 0x222260 && a < 0x2228e0) ||
              (a >= 0x221ca8 && a < 0x221cc8) ||
              (a >= 0x243dac && a < 0x243db0) ||
              (a >= 0x221c30 && a < 0x221c74) ||
              (a >= 0x258b60 && a < 0x258b74) ||
              (a >= 0x22220c && a < 0x222210) ||
              (a >= 0x222230 && a < 0x222234) ||
              (a >= 0x221c74 && a < 0x221c78) ||
              (a >= 0x1bc684 && a < 0x1bc6a8) ||
              (a >= 0x1bc710 && a < 0x1bc974) ||
              (a >= 0x2220a8 && a < 0x2220b8) ||
              (a >= 0x257bb4 && a < 0x257bbc) ||
              (a >= 0x221d40 && a < 0x221d44) ||
              (a >= 0x1b0e18 && a < 0x1b0e24) ||
              (a >= 0x1b1140 && a < 0x1b1144) ||
              (a >= 0x256308 && a < 0x25630c) ||
              (a >= 0x242aac && a < 0x243da4) ||
              (a >= 0x256240 && a < 0x25626c) ||
              (a >= 0x256270 && a < 0x256308) ||
              (a >= 0x210110 && a < 0x2101c0) ||
              (a >= 0x221c8c && a < 0x221ca8) ||
              (a >= 0x258b80 && a < (v->arena ? 0x25a000 : 0x259b80)) ||
              (a >= 0x24bf7c && a < 0x24bf80) ||
              (a >= 0x219bc8 && a < 0x219bcc) ||
              (a >= 0x20a664 && a < 0x20e4e4) ||
              (a >= 0x20e4e4 && a < 0x20e8e8) ||
              (a >= 0x257bbc && a < 0x258b60) ||
              (a >= 0x257bac && a < 0x257bb4) ||
              (a >= 0x24bf80 && a < 0x24c210) ||
              (a >= 0x24bee8 && a < 0x24bf7c) ||
              (a >= 0x1bd070 && a < 0x1bd074) ||
              (a >= 0x24e240 && a < 0x256240) ||
              off == 0x25626c || (a >= 0x260000 && a < 0x283000) ||
              (a >= 0x284000 && a < 0x2a0000) ||
              (v->arena && a >= 0x25a000 && a < SONY_OEM) ||
              (a >= 0x25630c && a < 0x257224) || a == 0x257ba8 ||
              (a >= SONY_POOL_BASE && a < SONY_POOL_END) || a == 0x34c204)) {
            finish(s, "unmapped", 2);
        }
        value = ldl_le_p(s->data + off);
        for (i = s->pending; i > 0; i--) {
            if (s->addr[i - 1] == off) {
                value = s->value[i - 1];
                break;
            }
        }
        if (s->pc == 0xa4730 && (a == 0x221dea || a == 0x221deb)) {
            /* Explicit board fixture. The simulated remap still computes
             * 08f0, so keep the native table intact for diagnosis. */
            if (v->strict && (v->cfg[0x29] != 0x08000000 || value != 0x08f008f0)) {
                finish(s, "tom-profile", 2);
            }
            value = (VAIO_TOM << 16) | (value & 0xffff);
        }
        if (op == 0x58) {
            unsigned shift = 8 * (a & 3);
            put(s, t, d, (reg(s, d) & (UINT32_MAX >> shift)) | (value << (32 - shift)));
        } else if (op == 0x44 || op == 0x54 || op == 0x5c) {
            unsigned shift = 8 * (a & 3);
            uint32_t mask = k == 1 ? 255 : k == 2 ? 65535 : UINT32_MAX;

            if (s->pending == TM5_STORES) {
                finish(s, "store-limit", 2);
            }
            t->store = true;
            t->addr = off;
            if (op == 0x5c) {
                t->value = (value & (UINT32_MAX << shift)) |
                           ((uint64_t)reg(s, x) >> (32 - shift));
            } else {
                t->value = (value & ~(mask << shift)) | ((reg(s, x) & mask) << shift);
            }
        } else {
            if (k < 3 || (a & 3)) {
                uint32_t mask = k == 1 ? 255 : k == 2 ? 65535 : UINT32_MAX;
                value = (value >> (8 * (a & 3))) & mask;
                if ((d < 8 || v->reset_mode) && op == 0x50 && k < 3) {
                    value |= reg(s, d) & ~mask;
                }
            }
            put(s, t, d, value);
        }
        return true;
    }

    if (s->pc >= v->pool_base && s->pc < v->pool_end) {
        if (!v->strict && op == 0x021) {
            uint32_t lin = (w & 0xfffffU) << 12;
            uint32_t phys = 0, err = 0;
            if (!sony_translate_linear(s, lin, false, (v->cfg[0x02] & 8U) != 0,
                                       false, &phys, &err)) {
                put(s, t, 32, UINT32_MAX);
            } else {
                put(s, t, 32, phys & ~4095U);
            }
            return true;
        }
        if (!v->strict && ((op & 0xfc4) == 0x180 || (op & 0xfc4) == 0x1c0 ||
                           (op & 0xffc) == 0x160) &&
            d < 32) {
            extern uint32_t tm5_alias_addr[8], tm5_alias_end[8];
            extern uint8_t tm5_alias_valid;
            uint32_t la = reg(s, y);
            /* Verified on mmutilse.dll & msoobe.exe:
             * FLDP (0x180) uses k=0/1 -> 4B float32, k=2 -> 8B float64;
             * FLDAM (0x160) mirrors FSTAM (0x164): k=0 -> 4B float32, k>=1 -> 8B float64;
             * FILDP (0x1c0) uses k=0/1/2 -> 2/4/8B. */
            unsigned lsz = ((op & 0xffc) == 0x160) ? (k == 0 ? 4 : 8)
                         : ((op & 0xfc4) == 0x180) ? (k <= 1 ? 4 : 8)
                                                   : (k == 0 ? 2 : k == 1 ? 4 : 8);
            unsigned amask = ((op & 3) << 6) | x;
            unsigned active = amask & tm5_alias_valid;
            for (unsigned sl = 0; sl < 8; sl++) {
                if ((active & (1U << sl)) &&
                    la < tm5_alias_end[sl] && la + lsz > tm5_alias_addr[sl]) {
                    sony_trap(t, 18, la);
                    return true;
                }
            }
            if ((op & 0xfc4) == 0x180 || (op & 0xfc4) == 0x1c0) {
                unsigned slot = (op >> 3) & 7;
                tm5_alias_addr[slot] = la;
                tm5_alias_end[slot] = la + lsz;
                tm5_alias_valid |= (1U << slot);
            }
            uint64_t wval;
            if (lsz == 2) {
                wval = sony_read(s, t, la, 2);
            } else if (lsz == 4) {
                wval = sony_read(s, t, la, 4);
            } else {
                wval = sony_read(s, t, la, 4);
                if (!t->trap) {
                    wval |= (uint64_t)sony_read(s, t, la + 4, 4) << 32;
                }
            }
            if (t->trap) {
                return true;
            }
            bool is_float_load = ((op & 0xfc4) == 0x180 || (op & 0xffc) == 0x160) && lsz >= 4;
            if (is_float_load) {
                float_status status = { 0 };
                set_float_default_nan_pattern(0b11000000, &status);
                floatx80 res = lsz == 4 ?
                    float32_to_floatx80(make_float32((uint32_t)wval), &status) :
                    float64_to_floatx80(make_float64(wval), &status);
                sony_put_wide(t, d, res.low, res.high);
            } else {
                sony_put_wide(t, d, wval, 0);
            }
            t->fetch = false;
            return true;
        }
        if (!v->strict && ((op & 0xfc4) == 0x184 || (op & 0xfc4) == 0x1c4 ||
                           (op & 0xffc) == 0x164 || (op & 0xffc) == 0x16c) && x < 32) {
            extern uint32_t tm5_alias_addr[8], tm5_alias_end[8];
            extern uint8_t tm5_alias_valid;
            uint32_t la = reg(s, y);
            /* Verified on mmutilse.dll (FE2S + fstp dword [ecx+0x6170d1bc] -> FSTAM 0x164 k=0):
             * FSTAM/FSTP encode single (4B) as k=0 and double (8B) as k>=1; FISTAM/FISTP use k=0/1/2 -> 2/4/8B. */
            unsigned nb = ((op & 0xffc) == 0x16c || (op & 0xfc4) == 0x1c4) ?
                          (k == 0 ? 2 : k == 1 ? 4 : 8) :
                          (k == 0 ? 4 : 8);
            unsigned amask = ((op & 3) << 6) | d;
            unsigned active = amask & tm5_alias_valid;
            for (unsigned sl = 0; sl < 8; sl++) {
                if ((active & (1U << sl)) &&
                    la < tm5_alias_end[sl] && la + nb > tm5_alias_addr[sl]) {
                    sony_trap(t, 24, la);
                    return true;
                }
            }
            if ((op & 0xfc4) == 0x184 || (op & 0xfc4) == 0x1c4) {
                unsigned slot = (op >> 3) & 7;
                tm5_alias_addr[slot] = la;
                tm5_alias_end[slot] = la + nb;
                tm5_alias_valid |= (1U << slot);
            }
            if (s->pending > TM5_STORES - 3) {
                finish(s, "store-limit", 2);
            }
            uint64_t val = v->wide[x];
            uint32_t keys[3];
            bool is_mmio[3] = { false, false, false };
            unsigned nkeys = 0;
            for (unsigned off = 0; off < nb; ) {
                uint32_t cur = la + off;
                unsigned take = MIN(nb - off, 4 - (cur & 3));
                t->mmio = false;
                keys[nkeys] = sony_guest_word(s, t, cur & ~3U, 2);
                if (t->trap) {
                    t->trap_addr = cur;
                    return true;
                }
                is_mmio[nkeys] = t->mmio;
                t->mmio = false;
                nkeys++;
                off += take;
            }
            nkeys = 0;
            for (unsigned off = 0; off < nb; ) {
                uint32_t cur = la + off;
                unsigned take = MIN(nb - off, 4 - (cur & 3));
                uint32_t key = keys[nkeys];
                bool mmio = is_mmio[nkeys++];
                if (mmio || (key & 0x40000000U)) {
                    uint32_t pa = (mmio ? key : (key & 0x3fffffffU)) | (cur & 3U);
                    uint32_t bmask = (uint32_t)((1ULL << (take * 8)) - 1);
                    uint32_t chunk = (uint32_t)((val >> (off * 8)) & bmask);
                    s->addr[s->pending] = pa;
                    s->missing[s->pending] = take;
                    s->pending_mmio[s->pending] = 1;
                    s->value[s->pending++] = chunk;
                    off += take;
                    continue;
                }
                uint8_t miss = 0;
                uint32_t old = take == 4 ? 0 : sony_lanes(s, key, &miss);
                uint32_t shift = (cur & 3) * 8;
                uint32_t bmask = (uint32_t)((1ULL << (take * 8)) - 1);
                uint32_t chunk = (uint32_t)((val >> (off * 8)) & bmask);
                miss &= ~(((1U << take) - 1) << (cur & 3));
                uint32_t merged = (old & ~(bmask << shift)) | (chunk << shift);
                s->addr[s->pending] = key;
                s->missing[s->pending] = miss;
                s->pending_mmio[s->pending] = 0;
                s->value[s->pending++] = merged;
                off += take;
            }
            return true;
        }
        if (!v->strict && (op & 0xffc) == 0x168 && d < 32) {
            extern uint32_t tm5_alias_addr[8], tm5_alias_end[8];
            extern uint8_t tm5_alias_valid;
            a = reg(s, y);
            unsigned lsz = k == 0 ? 2 : k == 1 ? 4 : 8;
            unsigned amask = ((op & 3) << 6) | x;
            unsigned active = amask & tm5_alias_valid;
            for (unsigned sl = 0; sl < 8; sl++) {
                if ((active & (1U << sl)) &&
                    a < tm5_alias_end[sl] && a + lsz > tm5_alias_addr[sl]) {
                    sony_trap(t, 18, a);
                    return true;
                }
            }
            uint64_t wval;
            if (k == 0) {
                wval = sony_read(s, t, a, 2);
            } else if (k == 1) {
                wval = sony_read(s, t, a, 4);
            } else {
                wval = sony_read(s, t, a, 4);
                if (!t->trap) {
                    wval |= (uint64_t)sony_read(s, t, a + 4, 4) << 32;
                }
            }
            if (t->trap) {
                return true;
            }
            sony_put_wide(t, d, wval, 0);
            return true;
        }
        if (op == 0x018 && d == 32 && (x == 32 || x == 48) && k == 3) {
            a = reg(s, y);
            sony_read(s, t, a, 4);
            if (t->trap) {
                return true;
            }
            t->fetch = false;
            uint32_t pa = sony_page_address(s, t, a);
            if (t->trap) {
                return true;
            }
            put(s, t, d, pa);
            return true;
        }
        if (((op == 0x100 || op == 0x108 || op == 0x140 ||
              (op == 0x110 && (k == 1 || k == 2)) ||
              (op == 0x118 && k == 1) || (op == 0x120 && k == 2)) && k &&
             (!x || (op == 0x140 && x == 1) || w == 0x14008355 ||
              (op == 0x140 && k == 3 && (x == 4 || x == 12)))) ||
            (!v->strict && k && ((op & 0xfc4) == 0x100 || (op & 0xffc) == 0x140))) {
            uint32_t la = reg(s, y);
            unsigned lsz = 1U << (k - 1);
            if (!v->strict) {
                extern uint32_t tm5_alias_addr[8], tm5_alias_end[8];
                extern uint8_t tm5_alias_valid;
                unsigned amask = ((op & 3) << 6) | x;
                unsigned active = amask & tm5_alias_valid;
                for (unsigned sl = 0; sl < 8; sl++) {
                    if ((active & (1U << sl)) &&
                        la < tm5_alias_end[sl] && la + lsz > tm5_alias_addr[sl]) {
                        sony_trap(t, 18, la);
                        return true;
                    }
                }
                if ((op & 0xfc4) == 0x100) {
                    unsigned slot = (op >> 3) & 7;
                    tm5_alias_addr[slot] = la;
                    tm5_alias_end[slot] = la + lsz;
                    tm5_alias_valid |= (1U << slot);
                }
            }
            value = sony_read(s, t, la, lsz);
            if (t->trap) {
                return true;
            }
            put(s, t, d, k == 3 || d == 62 ? value :
                value | (reg(s, d) & ~(k == 1 ? 255U : 65535U)));
            return true;
        }
        if (!v->strict && k && ((op & 0xfc4) == 0x104 || (op & 0xffc) == 0x144)) {
            goto guest_store_fast;
        }
    }

    if (op == 0x024 && d == 8 && !x && k == 3 && s->pc >= 0xa7d48 && s->pc <= 0xa7d70) {
        a = reg(s, y);
        if ((a & 31) || a < reg(s, 40) || a >= reg(s, 38) ||
            a < 0xc0000 || a >= 0x100000 || s->pending) {
            finish(s, "shadow-sync", 2);
        }
        /* No dirty guest data lines in this write-through model. */
        return true;
    }
    if (op == 0x024 && d == 12 && !x && k == 3) {
        a = reg(s, y);
        if ((s->pc == 0x11c8e0 && a == 0x179aa8) || (s->pc == 0x11c8f0 && a == 0x179ac8)) {
            if (v->strict && (s->pending != 3 || s->addr[0] != 0x20a65c ||
                s->addr[1] != 0x175878 || s->addr[2] != 0x179aa8 ||
                s->value[1] != s->value[2])) {
                finish(s, "vector-sync", 2);
            }
            return true;
        }
        if (v->reset_mode && (s->pc == 0x116810 || s->pc == 0x116820 ||
                              s->pc == 0x52040 || s->pc == 0x52050 ||
                              s->pc == 0x55bb8 || s->pc == 0x55bc0 ||
                              s->pc == 0x8e298 || s->pc == 0x8e2a0)) {
            if (a < s->end && a + 32 <= s->data_len) {
                memcpy(v->code + a, s->data + a, 32);
            }
            return true;
        }
        if (!v->strict && (a < v->pool_base || a >= v->pool_end)) {
            return true;
        }
        if (s->pending) {
            finish(s, "sync-pending", 2);
        }
        if (a < v->pool_base || a >= v->pool_end || (a & 31)) {
            finish(s, "code-line", 2);
        }
        t->publish = a;
        return true;
    }
    if (v->reset_mode && s->pc >= 0x50dc0 && s->pc < 0x50fc0 && op == 0x094 && d == 12) {
        a = reg(s, y);
        bool high = (k == 1);
        if (x >= 32 || (k != 1 && k != 3) || a + (high ? 4 : 8) > s->data_len) {
            finish(s, "reset-wide", 2);
        }
        if (high) {
            t->store = true;
            t->addr = a;
            t->value = (ldl_le_p(s->data + a) & ~65535U) | v->wide_high[x];
        } else {
            t->store = true;
            t->store64 = true;
            t->addr = a;
            t->addr2 = a + 4;
            t->value = (uint32_t)v->wide[x];
            t->high = (uint32_t)(v->wide[x] >> 32);
        }
        return true;
    }
    if (w == 0x01700000 && s->pc == 0x116a78) {
        if (s->pending || !t->csr_write || t->csr != 64 + 56 || t->csr_value) {
            finish(s, "restart-control", 2);
        }
        return true;
    }
    if (w == 0x02c00003) {
        return true;
    }
    if (w == 0x02f00000 && (!v->strict ||
        (s->pc >= v->pool_base && s->pc + 56 < v->pool_end &&
         (ldl_le_p(s->data + s->pc + 44) == 0x244c4021 ||
          ldl_le_p(s->data + s->pc + 44) == 0x244c4841) && reg(s, 22) == 1 &&
         !v->smi && !qatomic_read(&v->intr)))) {
        /* REP STOSB/MOVSB. */
        return true;
    }
    if (s->pc == 0x10b798 && w == 0x0b430092) {
        if (reg(s, y) != 0x1c950c || s->pending == TM5_STORES) {
            finish(s, "fp-state", 2);
        }
        t->store = true;
        t->addr = reg(s, y);
        t->value = v->fp_status;
        return true;
    }
    if ((s->pc == 0x117be8 && w == 0x0b67400f) ||
        ((s->pc == 0x117c30 || s->pc == 0x117c40) && w == 0x0bd7400f)) {
        t->local_write = true;
        t->local = 15;
        t->local_value = s->pc == 0x117be8 ? v->fp_status : v->fp_control;
        return true;
    }
    if (((s->pc == 0x117c70 || s->pc == 0x117cb8) && w == 0x0b90150f) ||
        (s->pc == 0x117cf0 && w == 0x0b20150f)) {
        if (!v->local_valid[15]) {
            finish(s, "fp-state", 2);
        }
        t->local_write = true;
        t->local = w == 0x0b90150f ? 1101 : 1102;
        t->local_value = v->local[15];
        return true;
    }
    if (s->pc >= 0x11ba10 && s->pc <= 0x11baa8 &&
        (((op == 0x088 || op == 0x090) && d <= 1 && x == 20) ||
         ((op == 0x08c || op == 0x094) && d == 28 && x <= 1)) &&
        (k == 1 || k == 3)) {
        bool load = op == 0x088 || op == 0x090;
        a = reg(s, y);
        if ((a & 3) || !((a >= 0x20e4e4 && a <= 0x20e8e0) ||
                         (load && a >= 0x222260 && a <= 0x2228d8))) {
            finish(s, "timestamp-range", 2);
        }
        if (load) {
            t->wide_write = true;
            t->wide_index = d;
            t->wide_value = k == 3 ? ldq_le_p(s->data + a) : v->wide[d];
            t->wide_high = k == 1 ? lduw_le_p(s->data + a) :
                            (op == 0x088 ? 0 : v->wide_high[d]);
        } else {
            if ((op == 0x08c && !v->wide_valid[x]) || s->pending > TM5_STORES - 2) {
                finish(s, "timestamp-save", 2);
            }
            t->store = true;
            t->addr = a;
            if (k == 3) {
                t->store64 = true;
                t->value = v->wide[x];
                t->high = v->wide[x] >> 32;
            } else {
                t->value = (ldl_le_p(s->data + a) & ~65535U) | v->wide_high[x];
            }
        }
        return true;
    }
    if ((s->pc == 0x10b948 && w == 0x0b63400e) ||
        (s->pc == 0x9e300 && w == 0x0b53400e)) {
        t->local_write = true;
        t->local = 14;
        t->local_value = (!v->strict && w == 0x0b53400e) ?
            ((v->fp_status >> 16) & 0xffffU) : v->fp_status;
        return true;
    }
    if ((s->pc == 0x9ea40 && w == 0x0b90050e) ||
        (s->pc == 0x10b990 && w == 0x0b20050e)) {
        if (!v->local_valid[14]) {
            finish(s, "fp-state", 2);
        }
        t->local_write = true;
        t->local = w == 0x0b90050e ? 1101 : 1102;
        t->local_value = v->local[14];
        return true;
    }
    if (s->pc == 0xa0998 && w == 0x0b0014a2) {
        uint32_t off = (v->reset_mode && s->link == 0x9e838) ? 20 : 0;
        if (v->strict && (reg(s, y) != reg(s, 47) + off || !s->pending ||
            s->addr[s->pending - 1] != reg(s, y) || s->value[s->pending - 1])) {
            finish(s, "fp-state", 2);
        }
        a = reg(s, y);
        value = ldl_le_p(s->data + a);
        for (i = s->pending; i > 0; i--) {
            if (s->addr[i - 1] == a) {
                value = s->value[i - 1];
                break;
            }
        }
        t->local_write = true;
        t->local = 1102;
        t->local_value = value;
        return true;
    }
    if ((s->pc == 0x122b58 && w == 0x0bc300a9) ||
        (s->pc == 0x122ba0 && w == 0x0b4700b2)) {
        a = reg(s, y);
        if (a != (k == 1 ? 0x1cc5a0 : 0x1cc5a4) || s->pending == TM5_STORES) {
            finish(s, "calibration-save", 2);
        }
        t->store = true;
        t->addr = a;
        t->value = k == 1 ? (ldl_le_p(s->data + a) & ~65535) | v->fp_control :
                             v->fp_status;
        return true;
    }
    if ((s->pc == 0x122b78 && w == 0x0b8004b5) ||
        (s->pc == 0x122cc8 && w == 0x0b0014aa) ||
        (s->pc == 0x122cd0 && w == 0x0b8004a5)) {
        a = reg(s, y);
        if (a != (s->pc == 0x122b78 ? 0x1a0c9c : k == 1 ? 0x1cc5a0 : 0x1cc5a4)) {
            finish(s, "calibration-restore", 2);
        }
        value = ldl_le_p(s->data + a);
        for (i = s->pending; i > 0; i--) {
            if (s->addr[i - 1] == a) {
                value = s->value[i - 1];
                break;
            }
        }
        t->local_write = true;
        t->local = 1100 + k;
        t->local_value = value;
        return true;
    }
    if (op == 0x090 && x == 4 && (d == 31 || d == 23) &&
        s->pc >= 0x122ba8 && s->pc <= 0x122bf0 && (k == 3 || k == 1)) {
        uint32_t base = d == 23 ? 0x17fb10 : 0x17fb00;
        a = reg(s, y);
        if ((a & ~8U) != base && (d == 23 || (a & ~8U) != 0x17faf0)) {
            finish(s, "calibration-constant", 2);
        }
        if ((a & 8) != (k == 3 ? 0 : 8) || (k == 1 && !v->wide_valid[d])) {
            finish(s, "calibration-constant", 2);
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = k == 3 ? ldq_le_p(s->data + a) : v->wide[d];
        t->wide_high = k == 3 ? 0 : lduw_le_p(s->data + a);
        return true;
    }
    if (s->pc == 0x122c40 && w == 0x08b54510) {
        if (!v->local_valid[16] || !v->local_valid[17]) {
            finish(s, "wide-input", 2);
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = v->local[16] | ((uint64_t)v->local[17] << 32);
        return true;
    }
    if (op == 0x090 && x == 20 && d == 27 &&
        ((s->pc == 0x125850 && k == 3) || (s->pc == 0x125860 && k == 1))) {
        a = reg(s, y);
        if (a != (k == 3 ? 0x17fc10 : 0x17fc18) ||
            (k == 1 && !v->wide_valid[d])) {
            finish(s, "wide-table", 2);
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = k == 3 ? ldq_le_p(s->data + a) : v->wide[d];
        t->wide_high = k == 3 ? 0 : lduw_le_p(s->data + a);
        return true;
    }
    if (v->reset_mode && x == 20 && d < 8 && !(w & 255) && (op == 0x091 || op == 0x093) &&
        s->pc == 0x9e788U + d * 8 + (op == 0x091 ? 64 : 0)) {
        sony_put_wide(t, d, op == 0x091 ? v->wide[d] : 0, op == 0x091 ? 0 : v->wide_high[d]);
        return true;
    }
    if (w == 0x09341508 && s->pc >= 0x1789b0 && s->pc < 0x178ab0) {
        if (!v->local_valid[8] || !v->local_valid[9]) {
            finish(s, "wide-input", 2);
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = v->local[8] | ((uint64_t)v->local[9] << 32);
        return true;
    }
    if (op == 0x090 && x == 48 && k == 3 && d >= 16 && d <= 19 &&
        s->pc >= 0x1791d0 && s->pc <= 0x179200) {
        a = reg(s, y);
        if (a & 7) {
            finish(s, "wide-guest-load", 2);
        }
        uint64_t wval = sony_read(s, t, a, 4);
        if (!t->trap) {
            wval |= (uint64_t)sony_read(s, t, a + 4, 4) << 32;
        }
        if (t->trap) {
            return true;
        }
        t->wide_write = true;
        t->wide_index = d;
        t->wide_value = wval;
        return true;
    }
    if (op == 0x094 && d == 56 && k == 3 &&
        ((s->pc >= 0x178b20 && s->pc <= 0x178be0 && x == 16) ||
         (s->pc >= 0x179220 && s->pc <= 0x179240 && x >= 16 && x <= 19))) {
        a = reg(s, y);
        if ((a & 7) || !v->wide_valid[x] || s->pending > TM5_STORES - 2) {
            finish(s, "wide-guest-store", 2);
        }
        t->addr = sony_guest_word(s, t, a, 2);
        if (t->trap) {
            return true;
        }
        if (t->addr & 0x40000000U) {
            t->missing[0] = t->missing[1] = 4;
        }
        t->store = t->store64 = t->guest_store = true;
        t->guest = a;
        t->width = 4;
        t->value = t->fetched = v->wide[x];
        t->high = v->wide[x] >> 32;
        return true;
    }
    if (op == 0x094 && d == 28 && x == 8 && (k == 3 || k == 1)) {
        a = reg(s, y);
        if (!v->wide_valid[x] || (a & 3) || a < 0x222260 ||
            a > 0x2228e0 - (k == 3 ? 8 : 4) || s->pending > TM5_STORES - 2) {
            finish(s, "extended-output", 2);
        }
        t->store = true;
        t->addr = a;
        if (k == 3) {
            t->store64 = true;
            t->value = v->wide[x];
            t->high = v->wide[x] >> 32;
        } else {
            value = ldl_le_p(s->data + a);
            for (i = s->pending; i > 0; i--) {
                if (s->addr[i - 1] == a) {
                    value = s->value[i - 1];
                    break;
                }
            }
            t->value = (value & 0xffff0000U) | v->wide_high[x];
        }
        return true;
    }
    if (op == 0x088 && k == 2 && (x == 20 ||
        (x == 4 && (s->pc == 0x122bc0 || s->pc == 0x122bc8 ||
                    (v->reset_mode && (s->pc == 0x4c0c0 || s->pc == 0x1632d0)))))) {
        a = reg(s, y);
        if (t->local_write || (a & 3) || ((a < 0x183ab0 || a >= 0x183ac0) &&
                                         a != 0x183bec && a != 0x222308 && a != 0x2563d0 &&
                                         !(a == 0x210110 && s->pc == 0x122bc0) &&
                                         !(v->reset_mode && s->pc == 0x4c0c0 && a >= 0x4c6f4 && a < 0x4c704) &&
                                         !(v->reset_mode && s->pc == 0x1632d0 && a >= 0x1a68e4 && a < 0x1a68f4))) {
            finish(s, "wide-table", 2);
        }
        t->local_write = true;
        t->local = 1024 + d;
        t->local_value = ldl_le_p(s->data + a);
        return true;
    }
    if ((op == 0x089 || op == 0x08a) &&
        ((x == 21 && (index == 8 || index == 9 || index == 0x68 || index == 0x69)) ||
         (x == 5 && (index == 16 || (op == 0x08a && (index == 8 || index == 9)))))) {
        if (!v->local_valid[index] || t->local_write) {
            finish(s, "wide-input", 2);
        }
        t->local_write = true;
        t->local = 1024 + d;
        t->local_value = v->local[index] & (op == 0x089 ? 65535 : UINT32_MAX);
        return true;
    }
    if (((op == 0x08e || op == 0x08f) &&
         ((d == 29 && (index == 8 || index == 0x68)) || (d == 13 && index == 16) ||
          (d == 21 && index == 10 && op == 0x08f))) ||
        (w == 0x09f75068 && s->pc == 0x96e20)) {
        if (!v->wide_valid[x] || t->local_write) {
            finish(s, "wide-input", 2);
        }
        t->local_write = true;
        t->local = index;
        t->wide_out = op != 0x08e;
        t->local_value = v->wide[x];
        return true;
    }
    if (!v->strict) {
        if ((op == 0x0b5 || op == 0x0b6 || op == 0x0bd) &&
            (d == 13 || d == 21 || d == 29) && x == 0) {
            t->local_write = true;
            t->local = index;
            t->local_value = op == 0x0bd ? v->fp_control :
                             op == 0x0b5 ? ((v->fp_status >> 16) & 0xffffU) :
                                           v->fp_status;
            return true;
        }
        if ((op == 0x0b1 || op == 0x0b2 || op == 0x0b9) && d == 0 && (x == 5 || x == 21)) {
            t->local_write = true;
            t->local = op == 0x0b9 ? 1101 : 1102;
            t->local_value = op == 0x0b1 ?
                ((v->fp_status & 0xffffU) | ((v->local[index] & 0xffffU) << 16)) :
                v->local[index];
            return true;
        }
        if ((op == 0x0b0 || op == 0x0b8) && d == 0 &&
            (x == 32 || x == 40 || x == 48 || x == 49 || x == 56) &&
            k == 1) {
            a = reg(s, y);
            uint32_t cw = sony_read(s, t, a, 2);
            if (t->trap) {
                return true;
            }
            t->local_write = true;
            t->local = op == 0x0b8 ? 1101 : 1102;
            t->local_value = op == 0x0b8 ? cw :
                ((v->fp_status & 0xffffU) | ((cw & 0xffffU) << 16));
            t->fetch = false;
            return true;
        }
        if (op == 0x082 && d < 32 && (x == 4 || x == 20)) {
            sony_put_wide(t, d, 0, 0);
            return true;
        }
        if ((op == 0x080 || op == 0x0a0) && d < 32 && (x == 4 || x == 20) &&
            (k == 2 || k == 3)) {
            a = reg(s, y);
            unsigned nb = k == 2 ? 4 : 8;
            if (a >= s->data_base && a + nb <= s->data_base + s->data_len) {
                uint8_t buf[8];
                memcpy(buf, s->data + a, nb);
                for (i = 0; i < s->pending; i++) {
                    if (!s->pending_mmio[i] && !(s->addr[i] & 0xc0000000U)) {
                        uint32_t pa = s->addr[i];
                        uint8_t sb[4];
                        stl_le_p(sb, s->value[i]);
                        for (unsigned b = 0; b < 4; b++) {
                            if (pa + b >= a && pa + b < a + nb) {
                                buf[(pa + b) - a] = sb[b];
                            }
                        }
                    }
                }
                float_status status = { 0 };
                set_float_default_nan_pattern(0b11000000, &status);
                floatx80 res = k == 2 ?
                    float32_to_floatx80(make_float32(ldl_le_p(buf)), &status) :
                    float64_to_floatx80(make_float64(ldq_le_p(buf)), &status);
                sony_put_wide(t, d, res.low, res.high);
                return true;
            }
        }
        if ((op == 0x080 || op == 0x0a0) && d < 32 &&
            (x == 32 || x == 40 || x == 48 || x == 49 || x == 56) &&
            (k == 2 || k == 3)) {
            a = reg(s, y);
            float_status status = { 0 };
            set_float_default_nan_pattern(0b11000000, &status);
            floatx80 res;
            if (k == 2) {
                uint32_t f32 = sony_read(s, t, a, 4);
                if (t->trap) {
                    return true;
                }
                res = float32_to_floatx80(make_float32(f32), &status);
            } else {
                uint64_t f64 = sony_read(s, t, a, 4);
                if (!t->trap) {
                    f64 |= (uint64_t)sony_read(s, t, a + 4, 4) << 32;
                }
                if (t->trap) {
                    return true;
                }
                res = float64_to_floatx80(make_float64(f64), &status);
            }
            sony_put_wide(t, d, res.low, res.high);
            t->fetch = false;
            return true;
        }
        if ((op == 0x089 || op == 0x08a || op == 0x08b ||
             op == 0x099 || op == 0x09a || op == 0x09b) && (x == 5 || x == 21) && d < 32) {
            uint64_t wv = (op == 0x08b || op == 0x09b) ?
                (((uint64_t)v->local[(index + 1) & 255] << 32) | v->local[index]) :
                (v->local[index] & ((op == 0x089 || op == 0x099) ? 65535U : UINT32_MAX));
            sony_put_wide(t, d, wv, op >= 0x099 ? 0xffffU : 0);
            return true;
        }
        if ((op == 0x08e || op == 0x08f || op == 0x09e || op == 0x09f) &&
            (d == 13 || d == 21 || d == 29) && x < 32) {
            t->local_write = true;
            t->local = index;
            t->wide_out = op == 0x08f || op == 0x09f;
            t->local_value = v->wide[x];
            return true;
        }
        if (((op == 0x088 || op == 0x090 || op == 0x098) && d < 32 &&
             (x == 32 || x == 40 || x == 48 || x == 49 || x == 56)) &&
            (k == 1 || k == 2 || k == 3)) {
            a = reg(s, y);
            uint64_t wval;
            uint16_t whigh;
            if (k == 3) {
                wval = sony_read(s, t, a, 4);
                if (!t->trap) {
                    wval |= (uint64_t)sony_read(s, t, a + 4, 4) << 32;
                }
                whigh = op == 0x088 ? 0 : v->wide_high[d];
            } else if (k == 2) {
                wval = sony_read(s, t, a, 4);
                whigh = 0;
            } else if (op == 0x088) {
                wval = sony_read(s, t, a, 2);
                whigh = 0;
            } else {
                wval = v->wide[d];
                whigh = sony_read(s, t, a, 2);
            }
            if (t->trap) {
                return true;
            }
            sony_put_wide(t, d, wval, whigh);
            t->fetch = false;
            return true;
        }
        if (((op == 0x084 || op == 0x08c || op == 0x094 || op == 0x09c) &&
             (d == 40 || d == 48 || d == 49 || d == 56) && x < 32) &&
            (k == 1 || k == 2 || k == 3)) {
            a = reg(s, y);
            unsigned nb = k == 1 ? 2 : k == 2 ? 4 : 8;
            uint64_t val = (k == 1 && op != 0x08c) ? v->wide_high[x] : v->wide[x];
            if (s->pending > TM5_STORES - 3) {
                finish(s, "store-limit", 2);
            }
            uint32_t keys[3];
            bool key_mmio[3];
            unsigned nkeys = 0;
            for (unsigned off = 0; off < nb; ) {
                uint32_t cur = a + off;
                unsigned take = MIN(nb - off, 4 - (cur & 3));
                t->mmio = false;
                keys[nkeys] = sony_guest_word(s, t, cur & ~3U, 2);
                key_mmio[nkeys] = t->mmio;
                if (t->trap) {
                    t->trap_addr = cur;
                    return true;
                }
                nkeys++;
                off += take;
            }
            t->mmio = false;
            nkeys = 0;
            for (unsigned off = 0; off < nb; ) {
                uint32_t cur = a + off;
                unsigned take = MIN(nb - off, 4 - (cur & 3));
                uint32_t key = keys[nkeys];
                bool is_mmio = key_mmio[nkeys];
                nkeys++;
                uint32_t bmask = (uint32_t)((1ULL << (take * 8)) - 1);
                uint32_t chunk = (uint32_t)((val >> (off * 8)) & bmask);
                if (!is_mmio && key == 0x20000000U) {
                    off += take;
                    continue;
                }
                if (is_mmio || (key & 0x40000000U)) {
                    s->addr[s->pending] = key + (cur & 3);
                    s->missing[s->pending] = take;
                    s->pending_mmio[s->pending] = is_mmio ? 1 : 0;
                    s->value[s->pending++] = chunk;
                } else {
                    uint8_t miss = 0;
                    uint32_t old = take == 4 ? 0 : sony_lanes(s, key, &miss);
                    uint32_t shift = (cur & 3) * 8;
                    miss &= ~(((1U << take) - 1) << (cur & 3));
                    uint32_t merged = (old & ~(bmask << shift)) | (chunk << shift);
                    s->addr[s->pending] = key;
                    s->missing[s->pending] = miss;
                    s->pending_mmio[s->pending] = 0;
                    s->value[s->pending++] = merged;
                }
                off += take;
            }
            return true;
        }
        if (((op == 0x088 || op == 0x090 || op == 0x098) && d < 32 && (x == 4 || x == 20)) &&
            (k == 1 || k == 2 || k == 3)) {
            a = reg(s, y);
            unsigned nb = k == 1 ? 2 : k == 2 ? 4 : 8;
            if (a >= s->data_base && a + nb <= s->data_base + s->data_len) {
                uint8_t buf[8];
                memcpy(buf, s->data + a, nb);
                for (i = 0; i < s->pending; i++) {
                    if (!s->pending_mmio[i] && !(s->addr[i] & 0xc0000000U)) {
                        uint32_t pa = s->addr[i];
                        uint8_t sb[4];
                        stl_le_p(sb, s->value[i]);
                        for (unsigned b = 0; b < 4; b++) {
                            if (pa + b >= a && pa + b < a + nb) {
                                buf[(pa + b) - a] = sb[b];
                            }
                        }
                    }
                }
                uint64_t wv = k == 3 ? ldq_le_p(buf) :
                              k == 2 ? ldl_le_p(buf) : v->wide[d];
                uint16_t wh = k == 3 ? (op == 0x088 ? 0 : v->wide_high[d]) :
                              k == 2 ? 0 : lduw_le_p(buf);
                sony_put_wide(t, d, wv, wh);
                return true;
            }
        }
        if (((op == 0x08c || op == 0x094 || op == 0x09c) && (d == 12 || d == 28) && x < 32) &&
            (k == 1 || k == 3)) {
            a = reg(s, y);
            unsigned nb = k == 1 ? 2 : 8;
            uint32_t aw0 = a & ~3U;
            uint32_t aw_end = (a + nb + 3U) & ~3U;
            if (aw0 >= s->data_base && aw_end <= s->data_base + s->data_len &&
                s->pending <= TM5_STORES - 3) {
                uint64_t val = k == 1 ? (uint64_t)v->wide_high[x] : v->wide[x];
                for (unsigned off = 0; off < nb; ) {
                    uint32_t cur = a + off;
                    uint32_t aw = cur & ~3U;
                    unsigned take = MIN(nb - off, 4U - (cur & 3U));
                    uint32_t old = 0;
                    if (take < 4) {
                        old = ldl_le_p(s->data + aw);
                        for (i = 0; i < s->pending; i++) {
                            if (!s->pending_mmio[i] && s->addr[i] == aw) {
                                old = s->value[i];
                            }
                        }
                    }
                    uint32_t shift = (cur & 3U) * 8U;
                    uint32_t bmask = (uint32_t)((1ULL << (take * 8U)) - 1ULL);
                    uint32_t chunk = (uint32_t)((val >> (off * 8U)) & bmask);
                    uint32_t merged = (old & ~(bmask << shift)) | (chunk << shift);
                    s->addr[s->pending] = aw;
                    s->missing[s->pending] = 0;
                    s->pending_mmio[s->pending] = 0;
                    s->value[s->pending++] = merged;
                    off += take;
                }
                return true;
            }
        }
        if ((op == 0x0b4 || op == 0x0bc) && (d == 12 || d == 28) && x == 0 && (k == 1 || k == 2)) {
            a = reg(s, y);
            uint32_t aw = a & ~3U;
            if (aw >= s->data_base && aw + 4 <= s->data_base + s->data_len &&
                s->pending < TM5_STORES) {
                value = ldl_le_p(s->data + aw);
                for (i = s->pending; i > 0; i--) {
                    if (s->addr[i - 1] == aw) {
                        value = s->value[i - 1];
                        break;
                    }
                }
                t->store = true;
                t->addr = aw;
                if (k == 1) {
                    unsigned shift = (a & 2U) * 8U;
                    uint32_t val16 = (op == 0x0bc ? v->fp_control : (v->fp_status >> 16)) & 0xffffU;
                    t->value = (value & ~(0xffffU << shift)) | (val16 << shift);
                } else {
                    t->value = op == 0x0bc ? ((value & 0xffff0000U) | (v->fp_control & 0xffffU)) :
                                             v->fp_status;
                }
                return true;
            }
        }
        if ((op == 0x0b0 || op == 0x0b8) && d == 0 && (x == 4 || x == 20) && (k == 1 || k == 2)) {
            a = reg(s, y);
            uint32_t aw = a & ~3U;
            if (aw >= s->data_base && aw + 4 <= s->data_base + s->data_len) {
                value = ldl_le_p(s->data + aw);
                for (i = s->pending; i > 0; i--) {
                    if (s->addr[i - 1] == aw) {
                        value = s->value[i - 1];
                        break;
                    }
                }
                t->local_write = true;
                t->local = op == 0x0b8 ? 1101 : 1102;
                if (k == 1) {
                    uint32_t val16 = (value >> ((a & 2U) * 8U)) & 0xffffU;
                    t->local_value = op == 0x0b8 ? val16 :
                        ((v->fp_status & 0xffffU) | (val16 << 16));
                } else {
                    t->local_value = op == 0x0b8 ? (value & 0xffffU) : value;
                }
                return true;
            }
        }
    }
    if ((op == 0xd0 || op == 0xd8) && x == 18 && d == 0 && (k == 2 || k == 3)) {
        a = reg(s, y) - ((op & 8) ? 4 : 0);
        if (v->strict &&
            !(k == 2 && (a == 0x1cf || a == 0xff40 || a == 0x1f0)) &&
            !(k == 3 && (a == 0xcf8 || a == 0xffa0 || a == 0x1404)) &&
            (a < 0xcfc || a > 0xd00 - (1U << (k - 1)))) {
            finish(s, "unmodeled-port", 2);
        }
        return true;
    }
    if ((op == 0xd4 || op == 0xdc) && !x && d == 26 && (k == 2 || k == 3)) {
        a = reg(s, y) - ((op & 8) ? 4 : 0);
        if (v->strict &&
            !(k == 2 && (a == 0x1ce || a == 0x1cf || a == 0x3c4 ||
                         a == 0x3ce || a == 0x3b4 || a == 0x3d4)) &&
            !(k == 3 && (a == 0xcf8 || a == 0xffa0 || a == 0xffa4 || a == 0xff98 ||
                         a == 0x1404)) &&
            (a < 0xcfc || a > 0xd00 - (1U << (k - 1)))) {
            finish(s, "unmodeled-port", 2);
        }
        return true;
    }
    if ((s->pc == 0x990c0 && w == 0x05001267) ||
        (s->pc == 0x990c8 && w == 0x0580128b) ||
        (s->pc == 0x99540 && w == 0x05428067) ||
        (s->pc == 0x99548 && w == 0x05c280a3) ||
        (!v->strict && (w == 0x05001267 || w == 0x0580128b ||
                        w == 0x05428067 || w == 0x05c280a3))) {
        a = reg(s, y) - ((op & 8) ? 4 : 0);
        if (v->strict && a != 0xffa0 && a != 0x1404 && (!(op & 4) || (a != 0xffa4 && a != 0xff98))) {
            finish(s, "unmodeled-port", 2);
        }
        t->port = a;
        t->in32 = op == 0x50;
        t->out32 = op == 0x54;
        t->port_dword = reg(s, 0);
        if (t->in32) {
            put(s, t, 0, 0);
        }
        return true;
    }
    if ((s->pc == 0x97ef0 && w == 0x05428066) ||
        (s->pc == 0x97ef8 && w == 0x05c280a2) ||
        (!v->strict && (w == 0x05428066 || w == 0x05c280a2))) {
        a = reg(s, y) - (op == 0x5c ? 4 : 0);
        if (v->strict && a != 0x1ce && a != 0x1cf && a != 0x3c4 && a != 0x3ce &&
            a != 0x3b4 && a != 0x3d4) {
            finish(s, "unmodeled-port", 2);
        }
        /* Submit a single bus word, including the odd-address VBE data port. */
        t->out16 = op == 0x54;
        t->port = a;
        t->port_word = reg(s, 0);
        return true;
    }
    if ((s->pc == 0x97960 && w == 0x05001266) ||
        (s->pc == 0x97968 && w == 0x0580128a) ||
        (!v->strict && (w == 0x05001266 || w == 0x0580128a))) {
        a = reg(s, y) - (op == 0x58 ? 4 : 0);
        if (v->strict && a != 0x1cf && a != 0xff40 && a != 0x1f0) {
            finish(s, "unmodeled-port", 2);
        }
        if (op == 0x50) {
            t->in16 = true;
            t->port = a;
            put(s, t, 0, reg(s, 0) & 0xffff0000);
        }
        return true;
    }
    if (!v->strict && k >= 1 && k <= 3) {
        if ((op == 0xc0 || op == 0xd0 || op == 0xd8) && (x & 7) == 2 && x < 32) {
            return true;
        }
        if ((op == 0xc4 || op == 0xd4 || op == 0xdc) && (d & 7) == 2 && d < 32) {
            return true;
        }
        if ((op == 0x40 || op == 0x50 || op == 0x58) && (x & 7) == 2 && x < 32) {
            if (op == 0x58) {
                return true;
            }
            a = reg(s, y);
            t->port = a;
            t->port_reg = d;
            if (k == 1) {
                t->in8 = true;
                put(s, t, d, d < 8 ? (reg(s, d) & 0xffffff00U) : 0);
            } else if (k == 2) {
                t->in16 = true;
                put(s, t, d, d < 8 ? (reg(s, d) & 0xffff0000U) : 0);
            } else {
                t->in32 = true;
                put(s, t, d, 0);
            }
            return true;
        }
        if ((op == 0x44 || op == 0x54 || op == 0x5c) && (d & 7) == 2 && d < 32) {
            if (op == 0x5c) {
                return true;
            }
            a = reg(s, y);
            t->port = a;
            if (k == 1) {
                t->out8 = true;
                t->rtc = reg(s, x);
            } else if (k == 2) {
                t->out16 = true;
                t->port_word = reg(s, x);
            } else {
                t->out32 = true;
                t->port_dword = reg(s, x);
            }
            return true;
        }
    }
    if (w == 0x0c4680a1 || w == 0x0c0f92a1 || w == 0x0c0012a1) {
        a = reg(s, y);
        if (v->strict && !sony_out8(a) && !sony_isa_port(a) && !sony_legacy_probe(a) &&
            !(w == 0x0c0012a1 && (sony_isapnp(v, a) || a == 0x177 || a == 0x1f7)) &&
            !(a >= 0xcfc && a <= 0xcff)) {
            finish(s, "unmodeled-port", 2);
        }
        return true;
    }
    if (op == 0x44 && d == 10 && k == 1) {
        if (v->strict) {
            if (reg(s, y) == 0x1f7 || reg(s, y) == 0x177) {
                switch (reg(s, x) & 255) {
                case 0x90: case 0x91: case 0xb0: case 0xc6: case 0xec: case 0xef:
                case 0x20: case 0xc4: case 0xc8:
                    break;
                default:
                    finish(s, "ide-command", 2);
                }
            } else if (reg(s, y) == 0x71) {
                uint8_t byte = reg(s, x);
                if (!v->rtc_valid || (v->rtc_index < 10 && byte != v->cmos[v->rtc_index]) ||
                    (v->rtc_index == 10 && byte != 0x26)) {
                    finish(s, "cmos-write", 2);
                }
            } else if (reg(s, y) == 0x43) {
                value = reg(s, x) & 255;
                if (value == 0x80) {
                    if (!v->pit_reload[2] || (v->pit_reload[2] & 1) || !(v->speaker & 1) ||
                        !ldl_le_p(s->data + 0x222230)) {
                        finish(s, "pit-latch", 2);
                    }
                } else if (value != 0x34 && value != 0x36 && value != 0x54 && value != 0xb6) {
                    finish(s, "pit-control", 2);
                }
            } else if (reg(s, y) >= 0x40 && reg(s, y) <= 0x42) {
                if (!v->pit_mode[reg(s, y) - 0x40]) {
                    finish(s, "pit-mode", 2);
                }
            } else if (!sony_out8(reg(s, y)) && !sony_isa_port(reg(s, y)) && !sony_legacy_probe(reg(s, y)) &&
                       !((s->pc == 0x1162d0 || s->pc == 0xb38c8 ||
                          (v->reset_mode && (s->pc == 0x03ff0670U || s->pc == 0x50150))) && reg(s, y) == 0x90)) {
                finish(s, "unmodeled-port", 2);
            }
        }
        t->out8 = true;
        t->port = reg(s, y);
        t->rtc = reg(s, x);
        return true;
    }
    if (w == 0x040012a1) {
        if (!v->strict) {
            t->rtc = 0;
        } else if (reg(s, y) == 0xb1) {
            t->rtc = v->smi_command;
        } else if (reg(s, y) == 0x371 || reg(s, y) == 0x73 || reg(s, y) == 0x80 ||
            sony_isapnp(v, reg(s, y)) || sony_legacy_probe(reg(s, y))) {
            t->rtc = 0xff;
        } else if (reg(s, y) == 0x42 && v->pit_latched) {
            t->rtc = v->pit_latch >> ((2 - v->pit_latched) * 8);
        } else if (reg(s, y) == 0x61) {
            if (v->pit_reload[2] && (v->speaker & 1)) {
                finish(s, "pit-phase", 2);
            }
            t->rtc = v->speaker | (v->refresh ^ 16) | 32;
        } else if ((reg(s, y) >= 0x8000 && reg(s, y) < 0x8008) ||
                   (reg(s, y) >= 0x8020 && reg(s, y) < 0x8028) ||
                   (reg(s, y) >= 0x8040 && reg(s, y) < 0x8048)) {
            t->rtc = v->pm[reg(s, y) & 255];
        } else if (reg(s, y) == 0x64 || reg(s, y) == 0x60 ||
                   sony_ide_port(reg(s, y)) ||
                   reg(s, y) == 0x3b5 || reg(s, y) == 0x3d5 ||
                   reg(s, y) == 0x3cc || reg(s, y) == 0x3da ||
                   reg(s, y) == 0x3c0 || reg(s, y) == 0x3c1 ||
                   reg(s, y) == 0x3c5 || reg(s, y) == 0x3cf ||
                   reg(s, y) == 0x21 || reg(s, y) == 0xa1 ||
                   reg(s, y) == 0x20 || reg(s, y) == 0xa0) {
            /* Consume the controller byte only after validating the bundle. */
            t->rtc = 0;
        } else if (reg(s, y) != 0x71 || !v->rtc_valid) {
            finish(s, "unmodeled-port", 2);
        } else {
            t->rtc = v->cmos[v->rtc_index];
        }
        t->in8 = true;
        t->port = reg(s, y);
        put(s, t, d, (reg(s, d) & ~255U) | t->rtc);
        return true;
    }
    if (v->reset_mode && op == 0x43 && x == 6 &&
        ((s->pc == 0x51ac0 && (w & 255) == 0xb2) ||
         (s->pc == 0x51b70 && (w & 255) == 0x9a) ||
         (s->pc == 0x51c50 && (w & 255) == 0x8a) ||
         (s->pc == 0x51c58 && (w & 255) == 0x82))) {
        put(s, t, d, 0);
        return true;
    }
    if ((w & 0x1ff03fff) == 0x043006b2) {
        if (!v->cfg_valid[0x92] || (v->cfg[0x92] & ~0x1ffeU) != 0x4000 ||
            v->control != 0xdc || v->s49) {
            finish(s, "cache-query", 2);
        }
        put(s, t, d, 0); /* Clean tag in the write-through model. */
        return true;
    }
    if (v->reset_mode && op == 0x44 && d == 14 && k == 3 &&
        (s->pc == 0x51e78 || s->pc == 0x51f30 || s->pc == 0x520c0 || s->pc == 0x520c8 ||
         s->pc == 0x52120 || s->pc == 0x52150 || s->pc == 0x521c8 ||
         s->pc == 0x55c58 || s->pc == 0x55c60)) {
        t->reset_cfg_write = true;
        t->reset_cfg_addr = reg(s, y);
        t->reset_cfg_val = reg(s, x);
        return true;
    }
    if (v->reset_mode && s->pc == 0x116608 && w == 0x0443bf67U && reg(s, y) == 0x4dc) {
        t->reset_ticks_write = true;
        return true;
    }
    if (v->reset_mode && s->pc == 0x03ff0550U && w == 0x0443b3b7U && reg(s, y) == 0x47c) {
        t->config_write = true;
        t->guest = 0x47c;
        t->fetched = reg(s, x);
        return true;
    }
    if (op == 0x040 && x == 6 && k == 3) {
        a = reg(s, y);
        if (a == 0x4dc || a == 0x4fc) {
            uint64_t timestamp = v->strict ?
                (s->steps - (v->reset_mode ? v->reset_ticks : v->clock_origin) + v->idle) :
                sony_clock_pair(s, 2, a == 0x4dc ? 0 : 1, false);
            t->config_read = true;
            t->guest = a;
            t->fetched = a == 0x4dc ? timestamp : timestamp >> 32;
            put(s, t, d, t->fetched);
            return true;
        }
        if (a == 0x41c || a == 0x43c) {
            t->config_read = true;
            t->guest = a;
            t->fetched = v->config[a == 0x43c ? 4 : 5];
            put(s, t, d, t->fetched);
            return true;
        }
        if (a == 0x45c || a == 0x47c || a == 0x49c || a == 0x4bc) {
            t->config_read = true;
            t->guest = a;
            t->fetched = v->config[(a - 0x45c) / 32];
            put(s, t, d, t->fetched);
            return true;
        }
        if (v->reset_mode && s->pc == 0x51840 && w == 0x04000607U && a != 0x814) {
            put(s, t, d, 0);
            return true;
        }
        if (v->reset_mode && a == 0x814 &&
            (s->pc == 0x51840 || s->pc == 0x51e60 || s->pc == 0x51e90 ||
             s->pc == 0x51f18 || s->pc == 0x52070 || s->pc == 0x521d8 || s->pc == 0x55c10)) {
            put(s, t, d, v->reset_cfg814);
            return true;
        }
    }
    if (op == 0x44 && d == 14 && k == 3 &&
        ((v->iram_base == 0x8000 && s->pc >= SONY_IRAM && s->pc < SONY_IRAM + 0x810) ||
         (!v->iram_base && (s->pc == SONY_IRAM + 0x1968 || s->pc == SONY_IRAM + 0x1970 ||
                            s->pc == SONY_IRAM + 0x19b0)) ||
         (!v->strict && (reg(s, y) == 0x47c || reg(s, y) == 0x4bc)))) {
        a = reg(s, y);
        if (a != 0x47c && a != 0x4bc) {
            finish(s, "config-change", 2);
        }
        t->config_write = true;
        t->guest = a;
        t->fetched = reg(s, x);
        return true;
    }
    if ((s->pc == 0xb6018 && w == 0x0443a067) ||
        (s->pc == 0xb6048 && w == 0x04439d67)) {
        if (reg(s, y) != 0x47c || reg(s, x) != (v->config[1] ^ 0x100)) {
            finish(s, "config-change", 2);
        }
        t->config_write = true;
        t->fetched = reg(s, x);
        return true;
    }
    if ((s->pc == 0xb3838 && w == 0x04439b67) ||
        (s->pc == 0xb45b8 && w == 0x0443a28f)) {
        if (reg(s, y) != 0x47c || reg(s, x) != ((v->config[1] & ~0x4000) | 0x8000)) {
            finish(s, "config-change", 2);
        }
        t->config_write = true;
        t->fetched = reg(s, x);
        return true;
    }
    if (s->pc == 0x125fe0 && w == 0x0443a393) {
        if (reg(s, y) != 0x47c || ((reg(s, x) ^ v->config[1]) & ~0x3e02000U)) {
            finish(s, "config-change", 2);
        }
        t->config_write = true;
        t->fetched = reg(s, x);
        return true;
    }
    if ((s->pc == 0x10b9e8 && w == 0x0443a68f) ||
        (s->pc == 0x10f038 && w == 0x0443a28f) ||
        (v->reset_mode && s->pc == 0x9ea00 && w == 0x0443a393)) {
        if (reg(s, y) != 0x47c || reg(s, x) != ((v->config[1] & ~1U) | (s->pc == 0x10b9e8))) {
            finish(s, "config-change", 2);
        }
        t->config_write = true;
        t->fetched = reg(s, x);
        return true;
    }
    if (w == 0x0443aaa7 && (s->pc == 0x122dd0 || s->pc == 0x122e48)) {
        if (reg(s, y) != 0x47c || (reg(s, x) ^ v->config[1]) != 8) {
            finish(s, "config-change", 2);
        }
        t->config_write = true;
        t->fetched = reg(s, x);
        return true;
    }
    if ((w == 0x04000607 && s->pc == 0x129b60) ||
        (w == 0x040a06a7 && s->pc == 0xa17a0) ||
        (w == 0x04094693 && s->pc == 0xa7e70) ||
        (w == 0x04088693 && s->pc == 0x8e038) ||
        (w == 0x040ec6ef && s->pc == 0x128068) ||
        (op == 0x040 && x == 6 && k == 3 && v->iram_base == 0x2000)) {
        if (reg(s, y) != 0x814) {
            finish(s, "config-read", 2);
        }
        /* Bit 0 picks two equivalent copy loops. Use the clear fixture. */
        put(s, t, d, 0);
        return true;
    }
    if (w == 0x0c4700a1 || (w == 0x060004a3 && s->pc == 0x129bc0)) {
        a = reg(s, y);
        if (!((a >= 0x1cc360 && a + 32 <= 0x20a614) ||
              (a >= SONY_CMS && a + 32 <= SONY_CMS + SONY_LENGTH)) ||
            a > s->data_len - 32) {
            finish(s, "unmapped", 2);
        }
        return true;
    }
    if ((v->iram_base == 0x2000 || v->iram_base == 0x4000) && k == 3 &&
        ((op == 0x098 && x == 16) || (op == 0x09c && d == 24))) {
        a = reg(s, y) - 0x100000;
        if (!v->remap || a >= (128 << 20) || (a & 7) || s->pending) {
            finish(s, "dram-access", 2);
        }
        if (op == 0x098) {
            t->dram_read = true;
            t->local = 1024 + d;
            t->local_write = true;
            t->local_value = ldq_le_p(v->remap + a);
        } else {
            if (!v->wide_valid[x] || v->wide_high[x]) {
                finish(s, "wide-input", 2);
            }
            t->dram_write = true;
            t->addr = a;
            t->dram_value = v->wide[x];
        }
        return true;
    }
    if (op == 0x098 && (x == 4 || x == 20) && k == 3) {
        a = reg(s, y);
        if (a & 7) {
            finish(s, "alignment", 2);
        }
        if (!(a >= SONY_CMS && a <= SONY_CMS + SONY_LENGTH - 8) || t->local_write) {
            finish(s, "unmapped", 2);
        }
        t->local = 1024 + d;
        t->local_write = true;
        t->local_value = ldq_le_p(s->data + a);
        for (i = 0; i < s->pending; i++) {
            if (s->addr[i] == a || s->addr[i] == a + 4) {
                unsigned shift = 8 * (s->addr[i] - a);
                t->local_value &= ~((uint64_t)UINT32_MAX << shift);
                t->local_value |= (uint64_t)s->value[i] << shift;
            }
        }
        return true;
    }
    if (op == 0x09c && d == 28 && k == 3) {
        a = reg(s, y);
        if (a & 7) {
            finish(s, "alignment", 2);
        }
        if (!((a >= SONY_CMS && a <= SONY_CMS + SONY_LENGTH - 8) ||
              (a >= 0x1aa830 && a < 0x1b0d70) ||
              (a >= 0x222a98 && a <= 0x242a98 - 8) ||
              (a >= 0x8000 && a <= 0x20000 - 8) ||
              (a >= 0x20a664 && a <= 0x20e4e4 - 8) ||
              (a >= 0x24e240 && a <= 0x256240 - 8) ||
              (a >= 0x243de0 && a <= 0x24bde0 - 8) ||
              (a >= 0x1cc360 && a <= 0x20a614 - 8) ||
              (a >= 0x1bd078 && a < 0x1c81f8) ||
              (a >= 0x256e38 && a <= 0x257224 - 8) ||
              (v->arena && a >= 0x25a000 && a <= SONY_OEM - 8) ||
              (a >= SONY_POOL_BASE && a < SONY_POOL_END))) {
            finish(s, "unmapped", 2);
        }
        if (s->pending > TM5_STORES - 2) {
            finish(s, "store-limit", 2);
        }
        if (!v->wide_valid[x]) {
            finish(s, "wide-input", 2);
        }
        t->store = t->store64 = true;
        t->addr = a;
        t->value = v->wide[x];
        t->high = v->wide[x] >> 32;
        return true;
    }
    if ((s->pc == 0xade18 && w == 0x0088f02d) ||
        (s->pc == 0xade80 && w == 0x0088f089)) {
        a = reg(s, y);
        sony_guest_word(s, t, a & ~3U, 2);
        if (t->trap) {
            t->trap_addr = a;
            return true;
        }
        if (a >= (VAIO_TOM << 16) || v->local[0x5f] != 0x258b80) {
            finish(s, "page-probe", 2);
        }
        put(s, t, d, (a & ~4095U) | s->data[0x258b80 + (a >> 12)] | 1);
        return true;
    }
    if (w == 0x008070a1 && s->pc == 0xd3c08) {
        a = reg(s, y);
        if (a >= 0xa0000 && a < 0xc0000 && !sony_smram(s, a) &&
            v->cfg[0x29] == 0x08000000 &&
            !(v->local[0x23] & 0x80000000U) && v->local[0x5f] == 0x258b80 &&
            s->data[0x258b80 + (a >> 12)] == 0x20) {
            put(s, t, d, (a & ~4095U) | 0x21);
            return true;
        }
        if (!v->strict && (v->local[0x23] & 0x80000000U)) {
            uint32_t phys = 0, err = 0;
            if (!sony_translate_linear(s, a, false, false, false, &phys, &err)) {
                put(s, t, d, 0);
                return true;
            }
            uint32_t tag = phys < (VAIO_TOM << 16) ?
                (s->data[0x258b80 + (phys >> 12)] & ~0x20) : 0x08;
            put(s, t, d, (phys & ~4095U) | tag | 1);
            return true;
        }
        sony_guest_word(s, t, a & ~3U, 1);
        if (t->trap) {
            t->trap_addr = a;
            return true;
        }
        a = sony_page_address(s, t, a);
        if (t->trap) {
            return true;
        }
        uint32_t tag = (v->strict || a < (VAIO_TOM << 16)) ?
            (s->data[0x258b80 + (a >> 12)] & ~0x20) : 0x08;
        if (v->strict &&
            (v->local[0x5f] != 0x258b80 ||
             (tag != 0x18 && !(tag == 8 && a >= 0xc0000 && a < 0xd0000)) ||
             (reg(s, 41) != 0x08 && reg(s, 41) != 0x18))) {
            finish(s, "guest-page-tag", 2);
        }
        put(s, t, d, (a & ~4095U) | tag | 1);
        return true;
    }
    if (w == 0x00827029 && s->pc == 0xce5c0) {
        sony_read(s, t, reg(s, y), 1);
        if (t->trap) {
            return true;
        }
        t->fetch = false;
        put(s, t, d, 0);
        return true;
    }
    if (((w == 0x0089f0b9 || w == 0x008bb0b9) && s->pc >= 0xff000 && s->pc <= 0x106000) ||
        (w == 0x0089f089 && s->pc == 0xbbf18) ||
        (!v->strict && op == 0x008 && x == 48 && k == 1)) {
        a = reg(s, y);
        if (!v->strict && (v->local[0x23] & 0x80000000U) &&
            !(s->pc >= 0xff000 && s->pc <= 0x106000)) {
            uint32_t phys = 0, err = 0;
            if (!sony_translate_linear(s, a, false, false, false, &phys, &err)) {
                put(s, t, d, 0);
                return true;
            }
            uint32_t tag = phys < (VAIO_TOM << 16) ?
                (s->data[0x258b80 + (phys >> 12)] & ~0x20) : 0x08;
            put(s, t, d, (phys & ~4095U) | tag | 1);
            return true;
        }
        sony_read(s, t, a, 1);
        if (t->trap) {
            return true;
        }
        t->fetch = false;
        if (v->strict && (v->local[0x23] & 0x80000000U)) {
            finish(s, "guest-page", 2);
        }
        uint32_t pa = sony_page_address(s, t, a);
        if (t->trap) {
            return true;
        }
        put(s, t, d, (pa & ~4095U) | 1);
        return true;
    }
    if (w == 0x0c0030e9) {
        sony_read(s, t, reg(s, y), 1);
        t->fetch = false;
        return true;
    }
    if (op == 0x040 && x == 21 && k == 3 &&
        (s->pc == 0x127e20 || s->pc == 0x127e30 || s->pc == 0x127e40 || s->pc == 0x127e50)) {
        a = reg(s, y);
        index = (a - 0xc00) >> 3;
        if (a < 0xc00 || a >= 0x1000 || (a & 3) ||
            !(v->invalidate[index >> 6] & (1ULL << (index & 63)))) {
            finish(s, "translation-invalidate", 2);
        }
        if (!v->strict) {
            t->tag_clear = true;
        }
        put(s, t, d, 0);
        return true;
    }
    if (v->reset_mode && op == 0x09c && d == 29 && x == 8 && k == 3 &&
        (s->pc == 0x116788 || s->pc == 0x116790 || s->pc == 0x1167a0 || s->pc == 0x1167b0)) {
        a = reg(s, y);
        if (a >= 0x2000 || (a & 7)) {
            finish(s, "local-clear", 2);
        }
        t->reset_local_clear = true;
        t->reset_local_clear_addr = a >> 2;
        return true;
    }
    if (v->reset_mode && v->reset_iram_image == 6 && y == 55 && k == 3 &&
        s->pc >= SONY_IRAM && s->pc < SONY_IRAM + 0x2000) {
        uint32_t off = s->pc - SONY_IRAM;
        if (off == 0x98 || off == 0xc0 || off == 0xd8 || off == 0x100 ||
            off == 0x180 || off == 0x1a8 || off == 0x1c0 || off == 0x1e8) {
            a = reg(s, y);
            if (a != 0) {
                finish(s, "reset-pattern", 2);
            }
            if (op == 0x088 && d == 1 && x == 5) {
                sony_put_wide(t, 1, ((uint64_t)v->local[1] << 32) | v->local[0], 0);
                return true;
            }
            if (op == 0x08c && d == 12 && x == 1) {
                t->store = true;
                t->store64 = true;
                t->addr = 0;
                t->addr2 = 4;
                t->value = (uint32_t)v->wide[1];
                t->high = (uint32_t)(v->wide[1] >> 32);
                return true;
            }
            if (op == 0x088 && d == 0 && x == 4) {
                sony_put_wide(t, 0, ldq_le_p(s->data + 0), 0);
                return true;
            }
            if (op == 0x08c && d == 13 && x == 0) {
                t->local_write = true;
                t->local = 0;
                t->local_value = v->wide[0];
                t->wide_out = true;
                return true;
            }
        }
    }
    if (op == 0x09c && d == 13 && x == 16 && k == 3) {
        a = reg(s, y);
        if (a < 0xc00 || a >= 0x1000 || (a & 7)) {
            finish(s, "translation-invalidate", 2);
        }
        t->local_write = true;
        t->local = 512 + ((a - 0xc00) >> 3);
        return true;
    }
    if ((op == 0x46 || op == 0x45) && (d == 13 || d == 29 ||
        (v->reset_mode && v->reset_iram_image == 6 && op == 0x45 && d == 28))) {
        uint32_t mask = op == 0x46 ? 65535 : 255;
        if (d == 28) {
            t->local_write = true;
            t->local = 768 + index;
            t->local_value = (v->scratch[index] & ~mask) | (reg(s, x) & mask);
            return true;
        }
        if (v->strict && !v->local_valid[index] &&
            !(op == 0x45 && (index == 0xe3 || index == 0x68 || index == 0x69))) {
            finish(s, "local-read", 2);
        }
        t->local_write = true;
        t->local = index;
        t->local_value = (v->local[index] & ~mask) | (reg(s, x) & mask);
        return true;
    }
    if (k && ((op == 0x44 && (d == 13 || d == 29)) ||
              (op == 0x50 && (x == 21 ||
                              (v->reset_mode && x == 5 &&
                               ((s->pc >= 0x51010 && s->pc < 0x519c0) ||
                                v->reset_iram_image == 6)))))) {
        uint32_t mask = k == 1 ? 255 : k == 2 ? 65535 : UINT32_MAX;
        a = reg(s, y);
        bool spill = v->reset_mode && k == 3 && a >= 0x400 && a <= 0x444;
        if ((a >= 1024 && !spill) || (a & ((1U << (k - 1)) - 1))) {
            finish(s, "local-address", 2);
        }
        index = a >> 2;
        if (v->strict && !v->local_valid[index] && (k != 3 || op == 0x50)) {
            finish(s, "local-read", 2);
        }
        n = (a & 3) * 8;
        if (op == 0x50) {
            put(s, t, d, (v->local[index] >> n) & mask);
            return true;
        }
        t->local_write = true;
        t->local = index;
        t->local_value = (v->local[index] & ~(mask << n)) | ((reg(s, x) & mask) << n);
        return true;
    }
    if (op == 0x46 && d == 28) {
        if (v->strict && !v->scratch_valid[index]) {
            finish(s, "local-read", 2);
        }
        t->local_write = true;
        t->local = 768 + index;
        t->local_value = (v->scratch[index] & ~65535U) | (reg(s, x) & 65535);
        return true;
    }
    if (s->pc == 0xa2920 && w == 0x043f8601) {
        return true; /* Local read to r62, no data dependency. */
    }
    if (index == 27 && ((s->pc == 0xa4ad0 && op == 0x47 && d == 14) ||
                        (s->pc == 0xa48e8 && op == 0x43 && x == 6))) {
        uint32_t control = v->cfg[19];
        uint32_t selector = v->cfg[11];
        t->pci_write = op == 0x47;
        t->pci_enable = control & 15;
        if (!v->cfg_valid[19] || !t->pci_enable ||
            (control & ~15U) != (t->pci_write ? 0xb0 : 0xa0)) {
            finish(s, "pci-command", 2);
        }
        /* N A4850/A4A78 map slots 0..20 onto IDSEL bits 11..31,
         * slot 21 onto bit 11, and slots 22..31 onto no line. The
         * integrated functions at 00:00.x are handled by CMS itself. */
        uint32_t cf8 = ldl_le_p(s->data + 0x2220a0);
        if (!v->strict && (cf8 & 0xff000003U) == 0x80000000U && (cf8 & 0x00ff0000U)) {
            /* Type-1 PCI config cycle to secondary bus (>= 1): no devices on vaio-c1msx. */
            if (!t->pci_write) {
                put(s, t, d, 0xffffffffU);
            }
            return true;
        }
        unsigned slot = (cf8 >> 11) & 31;
        unsigned idsel = slot == 21 ? 11 : 11 + slot;
        uint32_t expected = (idsel < 32 ? 1U << idsel : 0) | (cf8 & 0x7fc);
        if (!v->cfg_valid[11] || selector != expected ||
            (cf8 & 0xffff0003U) != 0x80000000U) {
            finish(s, "pci-select", 2);
        }
        t->pci_address = cf8;
        t->pci_value = t->pci_write ? reg(s, x) : 0;
        if (sony_pci_external(t->pci_address)) {
            uint32_t data = sony_pci_access(s, t, !t->pci_write);
            if (!t->pci_write) {
                t->pci_value = data;
            }
        } else {
            for (i = 0; i < 4; i++) {
                if (t->pci_enable & (1u << i)) {
                    uint32_t p = t->pci_address + i;
                    const uint8_t *cfg = sony_pci_byte(s, p);
                    if (!cfg) {
                        finish(s, "pci-config", 2);
                    }
                    if (!t->pci_write) {
                        t->pci_value |= (uint32_t)*cfg << (8 * i);
                    }
                }
            }
        }
        if (!t->pci_write) {
            put(s, t, d, t->pci_value);
            return true;
        }
    }
    if ((op == 0x47 || (!v->strict && (op == 0x45 || op == 0x46))) &&
        (d == 13 || d == 29 || d == 14 || d == 12 || d == 28 ||
         (d == 21 && (!v->strict || index == 8 || index == 9)))) {
        uint32_t mask = op == 0x45 ? 255U : op == 0x46 ? 65535U : UINT32_MAX;
        uint32_t base = d == 14 ? 256 : (d & 7) == 4 ? 768 : 0;
        uint32_t old = base == 256 ? v->cfg[index] : base == 768 ? v->scratch[index] : v->local[index];
        t->local_write = true;
        t->local = index + base;
        t->local_value = (old & ~mask) | (reg(s, x) & mask);
        return true;
    }
    if (s->pc == 0x127ec0 && w == 0x0439c660) {
        if (v->cfg[0x40] != 2 || !v->cfg_valid[0x50] || v->cfg[0x50]) {
            finish(s, "translation-invalidate", 2);
        }
        put(s, t, d, 0);
        return true;
    }
    if (s->pc == 0xb6370 && w == 0x0436861b) {
        BQL_LOCK_GUARD();
        if (!qatomic_read(&v->intr) || !pic_get_output(isa_pic) ||
            v->cfg[19] != 1 || v->cfg[11] || !v->cfg_valid[19] || !v->cfg_valid[11]) {
            finish(s, "inta-context", 2);
        }
        value = pic_read_irq(isa_pic);
        SONY_TRACE(v, "inta %08x %02x\n", s->pc, value);
        put(s, t, d, value);
        return true;
    }
    if ((op == 0x43 || op == 0x53) && x == 6) {
        if (v->strict && !v->cfg_valid[index]) {
            finish(s, "local-read", 2);
        }
        value = v->cfg[index];
        if ((index == 0x15 && v->cfg[0x35] == 1) || (index == 0x67 && v->cfg[0x77] == 1)) {
            value |= 0x400;
        }
        put(s, t, d, value);
        return true;
    }
    if ((op == 0x43 || op == 0x53 || op == 0x51 || op == 0x52 ||
         (!v->strict && (op == 0x41 || op == 0x42))) && (x == 4 || x == 20)) {
        if (v->strict && !v->scratch_valid[index]) {
            finish(s, "local-read", 2);
        }
        put(s, t, d, v->scratch[index] & ((op == 0x51 || op == 0x41) ? 255 :
                                          (op == 0x52 || op == 0x42) ? 65535 : ~0U));
        return true;
    }
    if ((op == 0x43 || op == 0x53 || op == 0x51 || op == 0x52 ||
         (!v->strict && (op == 0x41 || op == 0x42))) && (x == 5 || x == 21)) {
        if (v->strict && !v->local_valid[index]) {
            finish(s, "local-read", 2);
        }
        uint32_t mask = (op == 0x51 || op == 0x41) ? 255 :
                        (op == 0x52 || op == 0x42) ? 65535 : ~0U;
        put(s, t, d, (v->local[index] & mask) | (d < 8 ? reg(s, d) & ~mask : 0));
        return true;
    }
    if (w == 0x0780309b || (!v->strict && op == 0x078 && !d && x == 48 && k == 3)) {
        a = reg(s, y);
        if (v->strict && a != v->ext[30] + 8 && a != v->ext[30] + 16) {
            finish(s, "descriptor-load", 2);
        }
        t->force_supervisor = true;
        t->descriptor_low = sony_read(s, t, a, 4);
        if (!t->trap) {
            sony_read(s, t, a + 4, 4);
        }
        t->force_supervisor = false;
        if (t->trap) {
            return true;
        }
        t->descriptor_read = true;
        return true;
    }
    if ((op == 0x0c0 || (!v->strict && op == 0x0e0)) && !d &&
        (x == 48 || (!v->strict && (x == 32 || x == 33 || x == 40 || x == 41 || x == 49))) && k) {
        sony_read(s, t, reg(s, y), 1U << (k - 1));
        t->fetch = false;
        return true;
    }
    if (s->pc == 0x1797d0 && w == 0x05ce2593) {
        if (reg(s, y) != reg(s, 42) || reg(s, 22) != 1 || !(reg(s, y) & 3)) {
            finish(s, "guest-split", 2);
        }
        return true;
    }
    if (s->pc == 0x179870 && w == 0x05ce2592) {
        if (reg(s, y) != reg(s, 42) + 2 || reg(s, 22) != 1 || !(reg(s, y) & 1)) {
            finish(s, "guest-split", 2);
        }
        return true;
    }
    if (s->pc == 0x178ca0 && w == 0x05ce0097) {
        if (reg(s, y) != reg(s, 41) + 4 || !(reg(s, y) & 3)) {
            finish(s, "guest-split", 2);
        }
        return true;
    }
    if (!v->strict && op == 0x05c && (d == 40 || d == 48 || d == 49 || d == 56) && k) {
        return true;
    }
    if (s->pc == 0x178d20 && op == 0x05c && d == 56) {
        if (reg(s, y) & 1) {
            finish(s, "guest-split", 2);
        }
        return true;
    }
    if ((op == 0x0c4 || (!v->strict && op == 0x0e4)) &&
        (d == 56 || (!v->strict && (d == 40 || d == 48 || d == 49))) &&
        (x == 0 || x == 62) && k) {
        a = reg(s, y);
        if (sony_readonly_shadow(s, a, 1U << (k - 1))) {
            return true;
        }
        sony_guest_word(s, t, a & ~3U, 2);
        if (t->trap) {
            t->trap_addr = t->trap_vec == 0x88 ? (t->trap_addr | (a & 3U)) : a;
            return true;
        }
        sony_guest_word(s, t, (a + (1U << (k - 1)) - 1) & ~3U, 2);
        if (t->trap) {
            uint32_t end_a = a + (1U << (k - 1)) - 1;
            t->trap_addr = t->trap_vec == 0x88 ? (t->trap_addr | (end_a & 3U)) : end_a;
            return true;
        }
        return true;
    }
    bool fnstcw = (s->pc == 0x10f0b0 && w == 0x0bce0089) ||
                  (!v->strict && op == 0x0bc && (d == 40 || d == 48 || d == 49 || d == 56) && x == 0 && k == 1);
    bool fnstsw = !v->strict && op == 0x0b4 && (d == 40 || d == 48 || d == 49 || d == 56) && x == 0 && k == 1;
    if (k && (fnstcw || fnstsw || (op == 0x44 && (d == 40 || d == 56 || (!v->strict && (d == 48 || d == 49)))) ||
        ((w == 0x044c4021 || w == 0x044c4841) &&
         s->pc >= v->pool_base && s->pc < v->pool_end &&
         reg(s, y) >= 0xa0000 && reg(s, y) < 0xc0000 && !sony_smram(s, reg(s, y))) ||
        (s->pc == 0x178c90 && w == 0x054e00a7 && (reg(s, y) & 3)) ||
        (s->pc == 0x1797c8 && w == 0x054e25ab && (reg(s, y) & 3) && reg(s, 22) == 1) ||
        (s->pc == 0x179868 && w == 0x054e25aa && (reg(s, y) & 1) && reg(s, 22) == 1) ||
        (s->pc == 0x178d10 && op == 0x054 && d == 56 && !(reg(s, y) & 1)) ||
        (!v->strict && op == 0x054 && (d == 40 || d == 48 || d == 49 || d == 56)) ||
        (((!v->strict && ((op & 0xfc4) == 0x104 || (op & 0xffc) == 0x144)) ||
          ((op == 0x104 || op == 0x144) && d < 4) ||
          (op == 0x144 && (d == 7 || d == 11 || d == 13 || d == 15) && k == 3) ||
          (op == 0x144 && (d == 5 || d == 12) && k == 2) ||
          (op == 0x144 && (d == 20 || d == 31) && k == 1) ||
          (op == 0x10c && d == 0 && k == 2) ||
          ((op == 0x114 || op == 0x11c) && d <= 3 && k == 2)) &&
         s->pc >= v->pool_base && s->pc < v->pool_end))) {
        uint64_t mask, old, merged;
        uint32_t shift;
        if (0) {
guest_store_fast:
            fnstcw = false;
            fnstsw = false;
        }
        if (s->pending == TM5_STORES) {
            finish(s, "store-limit", 2);
        }
        a = reg(s, y);
        n = (fnstcw || fnstsw) ? 2 : 1U << (k - 1);
        if (!v->strict && s->pc >= v->pool_base && s->pc < v->pool_end &&
            ((op & 0xffc) == 0x144 || (op & 0xfc4) == 0x104)) {
            extern uint32_t tm5_alias_addr[8], tm5_alias_end[8];
            extern uint8_t tm5_alias_valid;
            unsigned amask = ((op & 3) << 6) | d;
            unsigned active = amask & tm5_alias_valid;
            for (unsigned sl = 0; sl < 8; sl++) {
                if ((active & (1U << sl)) && a < tm5_alias_end[sl] && a + n > tm5_alias_addr[sl]) {
                    sony_trap(t, 24, a);
                    return true;
                }
            }
            if ((op & 0xfc4) == 0x104) {
                unsigned slot = (op >> 3) & 7;
                tm5_alias_addr[slot] = a;
                tm5_alias_end[slot] = a + n;
                tm5_alias_valid |= (1U << slot);
            }
        }
        value = fnstcw ? v->fp_control : fnstsw ? ((v->fp_status >> 16) & 0xffffU) : reg(s, x);
        if (sony_readonly_shadow(s, a, n)) {
            /* Like i440FX PAM, log the bus cycle without changing RAM. */
            t->guest_store = true;
            t->guest = a;
            t->width = n;
            t->fetched = value & ((1ULL << (n * 8)) - 1);
            return true;
        }
        t->addr = sony_guest_word(s, t, a & ~3U, 2);
        if (t->trap) {
            t->trap_addr = t->trap_vec == 0x88 ? (t->trap_addr | (a & 3U)) : a;
            return true;
        }
        if (t->addr == 0x20000000U && !t->mmio) {
            return true;
        }
        if (t->mmio || (t->addr & 0x40000000U)) {
            if (!t->mmio) {
                uint32_t pa = (t->addr & 0x3fffffff) | (a & 3);
                if (pa + n > 0xc0000) {
                    finish(s, "vga-range", 2);
                }
            }
            t->addr |= a & 3;
            t->store = t->guest_store = true;
            t->guest = a;
            t->missing[0] = t->width = n;
            t->value = t->fetched = value & ((1ULL << (n * 8)) - 1);
            return true;
        }
        shift = (a & 3) * 8;
        mask = (1ULL << (n * 8)) - 1;
        old = n == 4 && !shift ? 0 : sony_lanes(s, t->addr, &t->missing[0]);
        if (!v->strict &&
            (s->pc == 0x0fbbe0U || (s->pc >= v->pool_base && s->pc < v->pool_end)) &&
            !(v->local[0x23] & 0x80000000U) &&
            v->local[0x5f] == 0x258b80 && a >= 0x80000U && a < 0xa0000U &&
            (s->data[0x258b80 + (a >> 12)] & 0x38) == 0x18) {
            uint8_t dummy_m;
            uint32_t cur = n == 4 && !shift ? sony_lanes(s, t->addr, &dummy_m) : (uint32_t)old;
            if ((((cur >> shift) ^ value) & mask) != 0) {
                sony_trap(t, 0x88, a);
                return true;
            }
        }
        t->missing[0] &= ~(((1U << n) - 1) << (a & 3));
        if (shift + n * 8 > 32) {
            uint32_t addr2 = sony_guest_word(s, t, (a & ~3U) + 4, 2);
            if (t->trap) {
                if (t->trap_vec != 0x88) {
                    t->trap_addr = (a & ~3U) + 4;
                }
                return true;
            }
            if (s->pending > TM5_STORES - 2 || (v->strict && addr2 != t->addr + 4)) {
                finish(s, "split-store", 2);
            }
            t->addr2 = addr2;
            old |= (uint64_t)sony_lanes(s, addr2, &t->missing[1]) << 32;
            t->missing[1] &= ~(((1U << n) - 1) >> (4 - (a & 3)));
            t->store64 = true;
        }
        t->store = t->guest_store = true;
        t->fetch = false;
        t->guest = a;
        t->width = n;
        t->fetched = value & mask;
        merged = (old & ~(mask << shift)) | ((uint64_t)t->fetched << shift);
        t->value = merged;
        t->high = merged >> 32;
        return true;
    }
    if (!v->strict && (op == 0x40 || op == 0x50) && (x == 0 || x == 16) && k >= 1 && k <= 3) {
        a = reg(s, y);
        n = 1U << (k - 1);
        uint32_t val = 0xffffffffU;
        if (a + n <= ((uint32_t)VAIO_TOM << 16)) {
            uint8_t dummy_m;
            uint32_t w0 = sony_lanes(s, (a & ~3U) | 0x80000000U, &dummy_m);
            unsigned sh = (a & 3) * 8;
            if (sh + n * 8 <= 32) {
                val = (w0 >> sh) & (n == 4 ? UINT32_MAX : ((1U << (n * 8)) - 1));
            } else {
                uint32_t w1 = sony_lanes(s, ((a & ~3U) + 4) | 0x80000000U, &dummy_m);
                uint64_t comb = ((uint64_t)w1 << 32) | w0;
                val = (uint32_t)((comb >> sh) & (n == 4 ? UINT32_MAX : ((1U << (n * 8)) - 1)));
            }
        }
        if (d < 8 && n < 4) {
            val |= reg(s, d) & ~((1U << (n * 8)) - 1);
        }
        put(s, t, d, val);
        return true;
    }
    if (!v->strict && (op == 0x44 || op == 0x54) && (d == 8 || d == 24 || d == 25) && k >= 1 && k <= 3) {
        a = reg(s, y);
        n = 1U << (k - 1);
        if (s->pending == TM5_STORES) {
            finish(s, "store-limit", 2);
        }
        if (a >= 0xa0000 && a < 0xc0000 && a + n <= 0xc0000) {
            uint64_t mask = (1ULL << (n * 8)) - 1;
            t->addr = a | 0x40000000U;
            t->missing[0] = n;
            t->store = t->guest_store = true;
            t->fetch = false;
            t->guest = a;
            t->width = n;
            t->fetched = reg(s, x) & mask;
            t->value = t->fetched;
            return true;
        }
        if (a + n <= ((uint32_t)VAIO_TOM << 16)) {
            uint32_t shift = (a & 3) * 8;
            uint64_t mask = (1ULL << (n * 8)) - 1;
            uint32_t key0 = (a & ~3U) | 0x80000000U;
            uint64_t old = n == 4 && !shift ? 0 : sony_lanes(s, key0, &t->missing[0]);
            t->addr = key0;
            t->missing[0] &= ~(((1U << n) - 1) << (a & 3));
            if (shift + n * 8 > 32) {
                t->addr2 = ((a & ~3U) + 4) | 0x80000000U;
                old |= (uint64_t)sony_lanes(s, t->addr2, &t->missing[1]) << 32;
                t->missing[1] &= ~(((1U << n) - 1) >> (4 - (a & 3)));
                t->store64 = true;
            }
            t->store = t->guest_store = true;
            t->fetch = false;
            t->guest = a;
            t->width = n;
            t->fetched = reg(s, x) & mask;
            uint64_t merged = (old & ~(mask << shift)) | ((uint64_t)t->fetched << shift);
            t->value = merged;
            t->high = merged >> 32;
        }
        return true;
    }
    if ((op == 0x40 || op == 0x50 || op == 0x58) && k &&
        (x == 32 || x == 48 || x == 49 ||
         (!v->strict && (x == 33 || x == 40 || x == 41 || x == 57)) ||
         (x == 56 && op == 0x40 &&
          (!v->strict ||
           (k == 3 && s->pc == 0x104ec0 && w == 0x040bb887) ||
           (k == 2 && (s->pc == 0x103b70 || s->pc == 0x103c90)) ||
           (k == 1 && (s->pc == 0xfe888 || s->pc == 0xfea08 ||
                       s->pc == 0x102770 || s->pc == 0x102890 ||
                       (s->pc == 0x102220 && w == 0x0409f885))))))) {
        a = reg(s, y);
        n = 1U << (k - 1);
        if (op == 0x58) {
            unsigned taken = MIN(n, 4 - (a & 3));
            value = reg(s, d) & ((1ULL << (8 * taken)) - 1);
            if (n > taken) {
                value |= sony_read(s, t, a & ~3U, n - taken) << (8 * taken);
            }
        } else {
            unsigned first = op == 0x50 ? MIN(n, 4 - (a & 3)) : n;
            value = sony_read(s, t, a, first);
            /* The unaligned REP MOVS path issues 058 before 050. Each
             * half replaces its own bytes even in a scratch register. */
            if (first < n && ((s->pc >= 0x179360 && s->pc <= 0x179408) ||
                              s->pc == 0x1795d0)) {
                value |= reg(s, d) & ((1ULL << (8 * n)) - (1ULL << (8 * first)));
            }
        }
        t->force_supervisor = false;
        if (t->trap) {
            return true;
        }
        if (d < 8 && n < 4) {
            value |= reg(s, d) & ~((1u << (8 * n)) - 1);
        }
        put(s, t, d, value);
        return true;
    }
    if (w == 0x018a30a1 || w == 0x018fb099 || w == 0x018670a5 ||
        (op == 0x010 && x == 48 && k == 3)) {
        a = reg(s, y);
        sony_read(s, t, a, 1);
        if (t->trap) {
            return true;
        }
        t->fetch = false;
        uint32_t pa = sony_page_address(s, t, a);
        if (t->trap) {
            return true;
        }
        put(s, t, d, pa);
        return true;
    }
    if (v->reset_mode && op == 0x40 && x == 1 && (k == 1 || k == 2) &&
        ((s->pc >= 0x03ff0000U && s->pc < 0x03ff1b2cU) ||
         (s->pc >= 0x50000U && s->pc < 0x57400U))) {
        a = reg(s, y);
        if (a < 0xfff80000U || (a & (k - 1))) {
            finish(s, "alignment", 2);
        }
        uint32_t off = a - 0xfff80000U;
        if (v->reset_flash_banked) {
            unsigned bank = (v->special[54] >> 1) & 3U;
            off += bank << 19;
        }
        put(s, t, d, k == 1 ? s->rom[off] : lduw_le_p(s->rom + off));
        return true;
    }
    if (op == 0x58 && (x == 4 || x == 20) && k == 3 && !(reg(s, y) & 3)) {
        put(s, t, d, reg(s, d));
        return true;
    }
    return false;
}

static void sony_publish(CPUTM5State *s, Delta *t, uint32_t a, uint32_t b,
                         uint32_t c, uint32_t d, unsigned len, bool commit)
{
    SonyTM5 *v = s->sony;
    uint8_t event[24];
    uint8_t *dest;

    if (!v->strict && !v->trace && !v->digest &&
        !(t->ev_words[0] | t->ev_words[1] | t->ev_words[2] | t->ev_words[3] | t->ev_words[4]) &&
        t->pc != 0x10b590 && t->pc != 0x0b9420 &&
        s->pc != 0x11ba10 && s->pc != 0x127ff8 &&
        s->pc != 0xed6a0 && s->pc != 0xb38c8 &&
        likely(!v->arena_setup && v->iram_base != 0x2000)) {
        return;
    }

    if (s->pc == 0xb4f30 && v->arena_setup) {
        unsigned low = (v->bounds[1] + 0xfff) & ~0xfffU;

        uint32_t span = v->cfg[1];
        if (v->strict &&
            ((span != (16U << 20) && span != (1040U << 20) && span != (144U << 20)) ||
             v->bounds[0] != SONY_OEM || v->bounds[1] != 0x258b80 + (span >> 12) || s->pending ||
             reg(s, 40) != low || reg(s, 41) != SONY_OEM - low ||
             ldl_le_p(s->data + 0x256318) != low ||
             ldl_le_p(s->data + 0x25631c) != SONY_OEM ||
             ldl_le_p(s->data + 0x256320) != low ||
             ldl_le_p(s->data + 0x256324) != SONY_OEM)) {
            finish(s, "restart-bounds", 2);
        }
        v->arena_setup = false;
        v->arena = true;
        memset(v->published, 0, sizeof(v->published));
        memset(v->code + v->pool_base, 0, v->pool_end - v->pool_base);
        v->pool_base = low + (span >> 9) + 0x42000;
        v->pool_end = SONY_OEM;
        SONY_TRACE(v, "arena %08x %08x %08x\n", low, v->pool_base, v->pool_end);
    }
    if (s->pc == 0xed6a0 && v->seeded) {
        v->arena_setup = true;
    }
    if (s->pc == 0xb38c8 && (v->arena || v->reset_mode)) {
        /* Reapply the explicit low ROM fixture to the new flag array. */
        if (v->strict) {
            if (v->local[0x5f] != 0x258b80 || s->pending || v->cfg[0x39] != 0x70000000 ||
                memcmp(s->data + 0x258c60, (uint8_t[32]){ [0 ... 31] = 0x20 }, 32)) {
                finish(s, "rom-profile", 2);
            }
            memset(s->data + 0x258c60, 0x28, 32);
            SONY_TRACE(v, "fixture rom-flags 00258c60 32 20 28\n");
        } else if (v->local[0x5f] == 0x258b80 &&
                   !memcmp(s->data + 0x258c60, (uint8_t[32]){ [0 ... 31] = 0x20 }, 32)) {
            memset(s->data + 0x258c60, 0x28, 32);
        }
    }
    if (s->pc == 0x124be0 && t->csr_write && t->csr == 128 + 55 &&
        ldl_le_p(s->data + 0x24e210)) {
        if (v->mode != 0xf81 || t->csr_value != 0x1f81 || v->s49 != 3 ||
            v->s48 != 0x6f || v->s56 || v->iram_base || t->store) {
            finish(s, "timer-context", 2);
        }
        SONY_TRACE(v, "longrun-irq %08x %08x\n", s->pc, t->pc);
        v->special[56] = UINT32_MAX;
        v->special_valid[56] = true;
        v->s49 |= 0x400;
        v->ext[59] = t->pc;
        v->ext[56] = s->pc;
        v->csr[1] = s->flags;
        v->csr_valid[1] = true;
        t->pc = SONY_IRAM + 0x38;
    }
    if (!v->strict && t->pc == 0x0b9420 && commit && !t->store &&
        !v->iram_base && v->s49 == 3) {
        /* HLT retires past any preceding STI shadow and wakes on INTR/SMI. */
        v->csr[33] &= ~12U;
        if (v->smi || (qatomic_read(&v->intr) && (v->csr[0] & 0x200))) {
            v->s49 |= v->smi ? 0x40 : 8;
            v->ext[59] = t->pc;
            v->ext[56] = s->pc;
            v->csr[1] = s->flags;
            v->csr_valid[1] = true;
            t->pc = SONY_IRAM + 0x38;
            v->smi = false;
        }
    }
    if (t->pc == 0x10b590 && (v->smi ||
        (qatomic_read(&v->intr) && (v->csr[0] & 0x200) && !(v->csr[33] & 12)))) {
        bool ok_src = (s->pc == 0x10b580 || s->pc == 0x10b560 ||
                       s->pc == 0x109b50 || s->pc == 0x109b10 || commit);
        if (!ok_src || t->store || (v->strict && v->csr[59]) || v->iram_base ||
            v->s49 != 3 || (v->strict && (v->local[0x23] & 1))) {
            finish(s, "interrupt-context", 2);
        }
        v->s49 |= v->smi ? 0x40 : 8;
        v->ext[59] = t->pc;
        v->ext[56] = s->pc;
        v->csr[1] = s->flags;
        v->csr_valid[1] = true;
        t->pc = SONY_IRAM + 0x38;
        SONY_TRACE(v, "%s %08x %08x %08x\n", v->smi ? "smi" : "intr",
                   s->pc, reg(s, 11) + reg(s, 8), t->pc);
        v->smi = false;
    }
    if (v->trace && s->pc == 0xa4730 && (reg(s, 41) == 0x221dea || reg(s, 41) == 0x221deb)) {
        fprintf(stderr, "fixture tom %08x 08f0 %04x\n", reg(s, 41), VAIO_TOM);
    }
    if (v->digest) {
        stl_le_p(event, s->pc);
        stl_le_p(event + 4, t->pc);
        stl_le_p(event + 8, a);
        stl_le_p(event + 12, b);
        stl_le_p(event + 16, c);
        stl_le_p(event + 20, d);
        g_checksum_update(v->path, event, 8 + len);
    }
    if (t->dram_read) {
        v->remap_reads++;
    }
    if (t->dram_write) {
        stq_le_p(v->remap + t->addr, t->dram_value);
        v->remap_writes++;
    }
    if (s->pc == SONY_IRAM + 0x68 && v->iram_base == 0x2000) {
        v->remap = g_malloc0(128 << 20);
        memcpy(v->remap + (112 << 20), s->data, 16 << 20);
        if (v->trace) {
            g_autofree char *sha =
                g_compute_checksum_for_data(G_CHECKSUM_SHA256, v->remap, 128 << 20);
            fprintf(stderr, "dram-in %s\n", sha);
        }
    }
    if (s->pc == SONY_IRAM + 0x120 && t->pc == SONY_IRAM + 0x130 &&
        v->iram_base == 0x2000) {
        if (v->trace) {
            g_autofree char *sha =
                g_compute_checksum_for_data(G_CHECKSUM_SHA256, v->remap, 128 << 20);
            fprintf(stderr, "dram-out %u %u %s\n", v->remap_reads, v->remap_writes, sha);
        }
        if (v->remap_reads != (1U << 24) || v->remap_writes != (1U << 24) ||
            memcmp(v->remap, s->data, 16 << 20)) {
            finish(s, "dram-mismatch", 2);
        }
        g_clear_pointer(&v->remap, g_free);
    }
    if (s->pc == 0x11ba10) {
        memcpy(v->saved_wide_valid, v->wide_valid, sizeof(v->saved_wide_valid));
    }
    if (t->wide_write) {
        v->wide_valid[t->wide_index] = true;
        if (s->pc == 0x11ba90 || s->pc == 0x11baa8) {
            v->wide_valid[t->wide_index] = v->saved_wide_valid[t->wide_index];
        }
        v->wide[t->wide_index] = t->wide_value;
        v->wide_high[t->wide_index] = t->wide_high;
    }
    if (t->wide_write2) {
        v->wide_valid[t->wide_index2] = true;
        v->wide[t->wide_index2] = t->wide_value2;
        v->wide_high[t->wide_index2] = t->wide_high2;
    }
    if (t->config_read) {
        SONY_TRACE(v, "config-read %08x %04x %08x\n", s->pc, t->guest, t->fetched);
    }
    if (t->idle) {
        v->idle += t->idle;
        v->clock_offset += t->idle;
        SONY_TRACE(v, "idle %08x %u\n", s->pc, t->idle);
    }
    if (t->config_write) {
        unsigned addr = t->guest ? t->guest : 0x47c;
        v->config[(addr - 0x45c) / 32] = t->fetched;
        SONY_TRACE(v, "config-write %08x %04x %08x\n", s->pc, addr, t->fetched);
    }
    if (s->pc == 0x127ff8) {
        v->cache_queries++;
    }
    if (v->trace && s->pc >= v->pool_base && s->pc < v->pool_end) {
        fprintf(stderr, "native %08x %08x\n", s->pc, t->pc);
    }
    if (t->pci_write) {
        bool external = sony_pci_external(t->pci_address);
        uint32_t data = external ? sony_pci_access(s, t, true) : 0;
        for (unsigned i = 0; i < 4; i++) {
            if (t->pci_enable & (1u << i)) {
                uint32_t p = t->pci_address + i;
                uint8_t *cfg = sony_pci_byte(s, p);
                uint8_t byte = t->pci_value >> (8 * i);
                if (!external && ((p & 255) >= 0x10 || (p & 255) == 4)) {
                    *cfg = (p & ~255U) == 0x80008800U && vaio_pmu_w1c(p & 255) ?
                        *cfg & ~byte : byte;
                }
                SONY_TRACE(v, "pci-write %08x %08x %02x\n",
                           s->pc, p, external ? (data >> (8 * i)) & 255 : *cfg);
            }
        }
    } else if (t->pci_enable) {
        SONY_TRACE(v, "pci-read %08x %08x %08x\n", s->pc,
                   t->pci_address, t->pci_value);
    }
    if (t->tag_clear) {
        g_hash_table_remove_all(v->tags);
    }
    if (t->tag_write) {
        g_hash_table_insert(v->tags, GUINT_TO_POINTER(t->tag_address),
                            GUINT_TO_POINTER(t->tag_value));
        g_hash_table_insert(v->tags, GUINT_TO_POINTER(t->tag_address ^ 0x80000000U),
                            GUINT_TO_POINTER(t->tag_value ? v->csr[36] : 0));
    }
    if (t->from) {
        v->csr[59] = s->pc;
        v->csr_valid[59] = true;
        if (!v->strict && t->pc != s->pc + len) {
            v->ext[59] = s->pc + len;
        }
    }
    if (t->publish) {
        SONY_TRACE(v, "publish %08x %08x\n", s->pc, t->publish);
        /* run_sony fetches directly from v->code; update in place. */
        memcpy(v->code + t->publish, s->data + t->publish, 32);
        v->published[(t->publish - SONY_WARM_BASE) / 32] = true;
    }
    if (v->trace && t->guest_store && (s->pc != 0x105d30 || (t->guest & 4095) == 0 ||
                                       (t->guest & 4095) == 4092)) {
        fprintf(stderr, "guest-store %08x %08x %u %08x\n", s->pc, t->guest,
                t->width, t->fetched);
        if (t->store64 && (t->mem_atom & 0x1ff00000) == 0x09400000) {
            fprintf(stderr, "guest-store %08x %08x 4 %08x\n", s->pc, t->guest + 4, t->high);
        }
    }
    if (t->descriptor_read) {
        v->descriptor_address = t->guest - 4;
        v->descriptor = ((uint64_t)t->fetched << 32) | t->descriptor_low;
        SONY_TRACE(v, "fetch %08x %08x 4 %08x\n", s->pc, t->guest - 4,
                   t->descriptor_low);
    }
    if (t->descriptor_load) {
        tm5_seg_dirty = true;
        if (v->strict) {
            v->csr[t->csr + 8] = t->csr_value == 8 ? UINT32_MAX : 0xffff;
            v->ext[t->csr] = t->csr_value == 8 ? 0x8093 : 0x93;
        } else {
            uint32_t base = 0;
            if (t->csr_value <= 3) {
                v->csr[t->csr + 8] = 0;
                v->csr_valid[t->csr + 8] = true;
                v->ext[t->csr] = 0;
            } else {
                uint32_t lo = (uint32_t)v->descriptor;
                uint32_t hi = (uint32_t)(v->descriptor >> 32);
                uint32_t limit = (lo & 0xffffU) | (hi & 0x000f0000U);
                if (hi & (1U << 23)) {
                    limit = (limit << 12) | 0xfffU;
                }
                base = ((lo >> 16) & 0xffffU) | ((hi & 0xffU) << 16) | (hi & 0xff000000U);
                v->csr[t->csr + 8] = limit;
                v->csr_valid[t->csr + 8] = true;
                v->ext[t->csr] = (hi >> 8) & 0xf0ffU;
            }
            if (t->csr >= 16 && t->csr <= 19) {
                unsigned seg = t->csr - 16;
                uint32_t bzero = 1U << (16 + seg * 3);
                uint32_t bflat = 1U << (18 + seg * 3);
                v->csr[33] &= ~(bzero | bflat);
                if (base == 0) {
                    v->csr[33] |= bzero;
                }
                if ((v->ext[t->csr] & 0x8086U) == 0x8082U &&
                    v->csr[t->csr + 8] == UINT32_MAX) {
                    v->csr[33] |= bflat;
                }
                if (seg == 1) {
                    v->csr[33] = (v->csr[33] & ~(0x00100000U | 0xc0000000U)) |
                                 ((v->ext[17] & 0x4000U) ? 0x00100000U : 0) |
                                 ((t->csr_value & 3U) << 30);
                } else if (seg == 2) {
                    v->csr[33] = (v->csr[33] & ~0x00800000U) |
                                 ((v->ext[18] & 0x4000U) ? 0x00800000U : 0);
                }
            }
        }
    }
    if (t->fetch) {
        /* Guest instruction and data bytes in physical-address order. */
        if (v->trace) {
            if (t->wide_write && (t->mem_atom & 0x1ff00000) == 0x09000000) {
                fprintf(stderr, "fetch %08x %08x 4 %08x\n", s->pc, t->guest - 4,
                        (uint32_t)t->wide_value);
            }
            fprintf(stderr, "fetch %08x %08x %u %08x\n", s->pc, t->guest,
                    t->width, t->fetched);
        }
        if (v->send_f1 && s->pc == 0x10b5b0 && t->guest == 0xeea83 &&
            t->width == 1 && t->fetched == 0x9a) {
            /* Give Phoenix the same PS/2 input as the x86 monitor test. */
            BQL_LOCK_GUARD();
            v->send_f1 = false;
            v->f1_down = true;
            qemu_input_event_send_key_number(NULL, 0x3b, true);
            SONY_TRACE(v, "fixture f1-down 000eea83\n");
        }
        if (v->trace && s->pc == 0x10b5b0 && t->guest == 0x17e4f) {
            /* Phoenix has returned from all four decompressor calls. */
            static const uint32_t modules[][2] = {
                { 0xf87be, 0x7842 }, { 0x70d90, 0xb270 },
                { 0xe54b0, 0xd780 }, { 0x4f350, 0x7cb0 },
            };
            for (unsigned j = 0; j < ARRAY_SIZE(modules); j++) {
                uint32_t base = modules[j][0], length = modules[j][1];
                g_autofree uint8_t *data = g_malloc(length);
                Delta sample;
                memset(&sample, 0, offsetof(Delta, r));
                for (unsigned off = 0; off < length; off++) {
                    data[off] = sony_read(s, &sample, base + off, 1);
                }
                g_autofree char *hash = g_compute_checksum_for_data(G_CHECKSUM_SHA256, data, length);
                fprintf(stderr, "module %08x %08x %s\n", base, length, hash);
            }
        }
    }
    if (t->out32) {
        cpu_outl(t->port, t->port_dword);
        SONY_TRACE(v, "out %08x %04x %02x\n", s->pc, t->port, t->port_dword);
    }
    if (t->in32) {
        t->r[t->port_reg] = cpu_inl(t->port);
        SONY_TRACE(v, "in %08x %04x %02x\n", s->pc, t->port, t->r[t->port_reg]);
    }
    if (t->out16) {
        /* QEMU non-x86 VGA maps DISPI data only at the aligned alias. */
        cpu_outw(t->port == 0x1cf ? 0x1d0 : t->port, t->port_word);
        SONY_TRACE(v, "out %08x %04x %02x\n", s->pc, t->port, t->port_word);
    }
    if (t->in16) {
        uint16_t word;
        if (!v->strict && (t->port == 0x170 || t->port == 0x1f0)) {
            if (tm5_spec_in16_replay < tm5_spec_in16_len &&
                tm5_spec_in16[tm5_spec_in16_replay].port == t->port) {
                word = tm5_spec_in16[tm5_spec_in16_replay++].val;
            } else {
                word = cpu_inw(t->port);
                if (!commit && tm5_spec_in16_len < 16) {
                    tm5_spec_in16[tm5_spec_in16_len].port = t->port;
                    tm5_spec_in16[tm5_spec_in16_len].val = word;
                    tm5_spec_in16_len++;
                    tm5_spec_in16_replay = tm5_spec_in16_len;
                }
            }
        } else {
            word = cpu_inw(t->port == 0x1cf ? 0x1d0 : t->port);
        }
        t->r[t->port_reg] |= word;
        SONY_TRACE(v, "in %08x %04x %02x\n", s->pc, t->port, word);
    }
    if (t->out8) {
        if (!v->strict) {
            cpu_outb(t->port, t->rtc);
        } else {
            if (sony_isa_port(t->port)) {
                cpu_outb(t->port, t->rtc);
            } else if (t->port == 0xb1) {
                vaio_smi_latch(v->pmu, &v->smi_command, t->rtc);
                v->smi = true;
            } else if (t->port == 0x70) {
                v->rtc_index = t->rtc & 127;
                v->rtc_valid = true;
            } else if (t->port == 0x71 && v->rtc_index != 12 && v->rtc_index != 13) {
                v->cmos[v->rtc_index] = t->rtc;
            } else if (t->port == 0x61) {
                v->speaker = t->rtc & 3;
            } else if (t->port == 0x43 && t->rtc == 0x80) {
                if (!v->pit_latched) {
                    uint64_t elapsed = s->steps - v->pit_start;
                    uint32_t mhz = ldl_le_p(s->data + 0x222230);
                    uint64_t ticks = elapsed * 1193182 / ((uint64_t)mhz * 1000000);
                    v->pit_latch = v->pit_reload[2] - (ticks * 2 % v->pit_reload[2]);
                    v->pit_latched = 2;
                }
            } else if (t->port == 0x43) {
                v->pit_mode[t->rtc >> 6] = (t->rtc >> 4) & 3;
            } else if (t->port >= 0x40 && t->port <= 0x42) {
                unsigned ch = t->port - 0x40;
                uint8_t mode = v->pit_mode[ch];
                if (mode == 3) {
                    v->pit_low[ch] = t->rtc;
                } else {
                    uint32_t count = mode == 2 ?
                        (v->pit_low[ch] | (t->rtc << 8)) : t->rtc;
                    v->pit_reload[ch] = count ? count : 65536;
                    if (ch == 2) {
                        v->pit_start = s->steps;
                        v->pit_latched = 0;
                    }
                }
                v->pit_mode[ch] = mode == 3 ? 2 : 0;
            }
            if ((t->port >= 0x8000 && t->port < 0x8008) ||
                (t->port >= 0x8020 && t->port < 0x8028) ||
                (t->port >= 0x8040 && t->port < 0x8048)) {
                vaio_pm_store(v->pm, v->eeprom, t->port & 255, t->rtc, 1);
            }
        }
        SONY_TRACE(v, "out %08x %04x %02x\n", s->pc, t->port, t->rtc);
    }
    if (t->in8 && v->strict && t->port == 0x71) {
        SONY_TRACE(v, "in %08x 0071 %02x %02x\n", s->pc, v->rtc_index, t->rtc);
    } else if (t->in8) {
        if (!v->strict) {
            t->rtc = cpu_inb(t->port);
            t->r[t->port_reg] |= t->rtc;
        } else {
            if (t->port == 0x60 || t->port == 0x64 ||
                sony_ide_port(t->port) ||
                t->port == 0x3b5 || t->port == 0x3d5 || t->port == 0x3cc ||
                t->port == 0x3da || t->port == 0x3c0 || t->port == 0x3c1 ||
                t->port == 0x3c5 || t->port == 0x3cf || t->port == 0x21 || t->port == 0xa1 ||
                t->port == 0x20 || t->port == 0xa0) {
                t->rtc = cpu_inb(t->port);
                t->r[0] |= t->rtc;
            }
            if (t->port == 0x42) {
                v->pit_latched--;
            }
            if (t->port == 0x61) {
                v->refresh ^= 16;
            }
        }
        SONY_TRACE(v, "in %08x %04x %02x\n", s->pc, t->port, t->rtc);
        if (v->f1_down && t->port == 0x60 && t->rtc == 0x3b) {
            BQL_LOCK_GUARD();
            v->f1_down = false;
            qemu_input_event_send_key_number(NULL, 0x3b, false);
            SONY_TRACE(v, "fixture f1-up 0060\n");
        }
    }
    if (t->reset_ctrl74b_write) {
        v->reset_ctrl74b = t->reset_ctrl74b_val;
    }
    if (t->reset_cfg_write) {
        if (t->reset_cfg_addr == 0x814) {
            v->reset_cfg814 = t->reset_cfg_val;
        } else if (t->reset_cfg_addr == 0x834) {
            v->reset_cfg834 = t->reset_cfg_val;
        } else if (t->reset_cfg_addr == 0x894) {
            v->reset_cfg894 = t->reset_cfg_val;
        }
    }
    if (t->reset_ticks_write) {
        v->reset_ticks = s->steps + v->idle + 1;
    }
    if (t->reset_local_clear) {
        v->local[t->reset_local_clear_addr] = 0;
        v->local[t->reset_local_clear_addr + 1] = 0;
        v->local_valid[t->reset_local_clear_addr] = true;
        v->local_valid[t->reset_local_clear_addr + 1] = true;
    }
    if (t->reset_tag_read) {
        v->irlo = t->reset_tag_lo;
        v->irlo_valid = true;
        if (t->reset_tag_hi_write) {
            v->irhi = t->reset_tag_hi;
            v->irhi_valid = true;
        }
    }
    if (t->local_write) {
        if (t->local == 0x23) {
            SONY_TRACE(v, "cr0 %08x %08x\n", s->pc, (uint32_t)t->local_value);
        }
        if (t->local == 1101) {
            v->fp_control = t->local_value;
        } else if (t->local == 1102) {
            v->fp_status = t->local_value;
        } else if (t->local >= 1024) {
            v->wide[t->local - 1024] = t->local_value;
            v->wide_high[t->local - 1024] = 0;
            v->wide_valid[t->local - 1024] = true;
        } else if (t->local >= 768) {
            v->scratch[t->local - 768] = t->local_value;
            v->scratch_valid[t->local - 768] = true;
        } else if (t->local >= 512) {
            v->invalidate[(t->local - 512) >> 6] |= 1ULL << (t->local & 63);
        } else if (t->local >= 256) {
            if (t->local == 256 + 0x59) {
                v->control = t->local_value;
            }
            v->cfg[t->local - 256] = t->local_value;
            v->cfg_valid[t->local - 256] = true;
        } else {
            v->local[t->local] = t->local_value;
            v->local_valid[t->local] = true;
            if (t->wide_out) {
                v->local[t->local + 1] = t->local_value >> 32;
                v->local_valid[t->local + 1] = true;
            }
        }
    }
    if (t->parallel_flags) {
        v->csr[0] = t->parallel_flags_value;
    }
    if (!t->csr_write) {
        return;
    }
    if (t->csr == 33 || (t->csr >= 16 && t->csr <= 29) ||
        (t->csr >= 64 + 16 && t->csr <= 64 + 21)) {
        tm5_seg_dirty = true;
    }
    if (t->csr == 64 + 30 || t->csr == 30) {
        SONY_TRACE(v, "gdtr %08x %s %08x\n", s->pc,
                   t->csr == 30 ? "limit" : "base", t->csr_value);
    }
    if (t->csr >= 16 && t->csr <= 21) {
        SONY_TRACE(v, "segment %08x %u %04x\n", s->pc, t->csr - 16,
                   t->csr_value);
    }
    switch (t->csr) {
    case 64 + 7:
    case 64 + 16 ... 64 + 21:
    case 64 + 23:
    case 64 + 48:
    case 64 + 56:
    case 64 + 30:
    case 64 + 31:
        v->ext[t->csr - 64] = t->csr_value;
        break;
    case 320 + 14:
    case 320 + 15:
        v->bounds[t->csr - 334] = t->csr_value;
        break;
    case 256 + 58:
        v->dispatch = t->csr_value;
        v->dispatch_valid = true;
        break;
    case 128:
        v->dynamic = t->csr_value;
        break;
    case 128 + 55:
        v->mode = t->csr_value;
        break;
    case 128 + 48:
        v->s48 = t->csr_value;
        break;
    case 192 + 56:
        v->s56 = t->csr_value;
        v->special[56] = t->csr_value;
        v->special_valid[56] = true;
        break;
    case 64 + 62:
        v->clock_offset = t->csr_value;
        break;
    case 64 + 63:
        v->ext[63] = t->csr_value;
        break;
    case 192 + 33:
    case 192 + 34:
        v->access[t->csr - 192 - 33] = t->csr_value;
        break;
    case 192 + 53:
        v->s53 = t->csr_value;
        break;
    case 64 + 49:
        v->s49 = t->csr_value;
        break;
    case 64 + 60:
        v->irlo = t->csr_value;
        v->irlo_valid = true;
        break;
    case 64 + 61:
        v->irhi = t->csr_value;
        v->irhi_valid = true;
        break;
    case 64 + 51:
        dest = v->code + SONY_IRAM + 8 * t->iram_index;
        v->iram_base = t->iram_base;
        v->iram_length = t->iram_length;
        v->iram_cursor = s->pc == 0x11b748 && (t->iram_index + 1) * 8 < t->iram_length ?
                         reg(s, 48) : 0;
        if (t->reset_iram_write) {
            v->reset_iram_image = t->reset_iram_img;
            stl_le_p(dest, v->irlo);
            stl_le_p(dest + 4, v->irhi);
            v->installed = MAX(v->installed, t->iram_index + 1);
        } else if (!v->seeded) {
            if (v->reset_mode && t->iram_index == 0) {
                v->reset_iram_image = 0;
                v->installed = 0;
            }
            v->installed++;
            stl_le_p(dest, v->irlo);
            stl_le_p(dest + 4, v->irhi);
        } else {
            uint8_t pair[8];
            stl_le_p(pair, v->irlo);
            stl_le_p(pair + 4, v->irhi);
            memcpy(dest, pair, 8);
            if (!t->iram_index) {
                SONY_TRACE(v, "iram %08x %08x%08x\n", s->pc, v->irhi, v->irlo);
            }
        }
        v->irlo_valid = v->irhi_valid = false;
        break;
    default:
        if (t->csr >= 192 && t->csr < 256) {
            v->special[t->csr - 192] = t->csr_value;
            v->special_valid[t->csr - 192] = true;
            break;
        }
        if (t->csr >= 128 && t->csr < 192) {
            v->extra[t->csr - 128] = t->csr_value;
            v->extra_valid[t->csr - 128] = true;
            break;
        }
        if (t->csr >= 64 && t->csr < 128) {
            v->ext[t->csr - 64] = t->csr_value;
            break;
        }
        g_assert(t->csr < 64);
        v->csr[t->csr] = t->csr_value;
        v->csr_valid[t->csr] = true;
    }
}

static void sony_bootstrap(CPUTM5State *s)
{
    SonyTM5 *v = s->sony;
    uint32_t entry = s->pc == 0x11ae10 ? 0x1164e0 :
                     s->pc == 0x1167e0 ? 0xed300 : s->pc == 0xb3c48 ? 0xed900 :
                     s->pc == 0xed940 ? 0x129e28 :
                     s->pc == 0xb3d30 ? 0x125560 : 0x109b20;

    if (v->installed != 1002 || s->pending ||
        memcmp(v->code + SONY_IRAM, v->code + 0x1757e0, 0x1f50)) {
        finish(s, "iram-mismatch", 2);
    }
    SONY_TRACE(v, "seed %08x %08x %" PRIu64 " %" PRIu64 "\n", s->pc, entry,
               s->steps, s->commits);
    s->pc = entry;
    s->flags = 0;
    s->link_valid = false;
    memset(s->r, 0, sizeof(s->r));
    memset(v->local, 0, sizeof(v->local));
    memset(v->local_valid, 0, sizeof(v->local_valid));
    memset(v->wide_valid, 0, sizeof(v->wide_valid));
    memset(v->csr_valid, 0, sizeof(v->csr_valid));
    memset(v->csr, 0, sizeof(v->csr));
    memset(v->cfg_valid, 0, sizeof(v->cfg_valid));
    if (entry != 0x109b20 && entry != 0x125560) {
        memset(v->scratch_valid, 0, sizeof(v->scratch_valid));
    }
    if (entry == 0x1164e0) {
        s->initialized = 0;
        return;
    }
    v->csr_valid[0] = true;
    v->csr[0] = 2;
    if (entry == 0xed300) {
        for (uint32_t i = 0x1aa830; i < 0x1b0d70; i += 8) {
            if (memcmp(s->data + i, s->data + 0x11ae30, 8)) {
                finish(s, "invalid-return-stub", 2);
            }
        }
        memcpy(v->code + 0x1aa830, s->data + 0x1aa830, 0x1b0d70 - 0x1aa830);
        s->initialized = (1ULL << 47) | (127U << 25);
        s->r[47] = 0x1cc360;
        s->link_valid = true;
        s->link = 0xb3c48;
        return;
    }
    if (entry == 0xed900) {
        s->initialized = (7U << 25) | (1U << 29);
        s->r[25] = 0x256318;
        s->r[26] = SONY_POOL_BASE;
        s->r[27] = 0x256324;
        s->r[29] = SONY_POOL_PAGES;
        stl_le_p(s->data + 0x256320, SONY_POOL_BASE);
        stl_le_p(s->data + 0x256324, SONY_POOL_END);
        return;
    }
    if (entry == 0x129e28) {
        s->initialized = (255U << 11) | (1ULL << 47) | (1ULL << 40);
        s->r[47] = 0x1cc360;
        s->r[40] = 1;
        s->link_valid = true;
        s->link = 0xb3d30;
        return;
    }
    if (memcmp(s->data + 0x1a89e0, s->data + 0x1a9900, 0x7c0) ||
        memcmp(s->data + 0x1a91a0, s->data + 0x1aa0c0, 0x760)) {
        finish(s, "optimizer-copy", 2);
    }
    if (entry == 0x125560) {
        s->initialized = (63U << 25) | (1ULL << 47);
        s->r[47] = 0x1cc360;
        s->link = 0x116b60;
        s->link_valid = true;
        v->local_valid[0xb4] = true;
        if (ldl_le_p(s->rom + 0x7e21c) - 0x101000 != SONY_OEM) {
            finish(s, "oem-placement", 2);
        }
        memcpy(s->data + SONY_OEM, s->rom + 0x7e200, 0x7f0);
        stl_le_p(s->data + SONY_OEM + 0x430, 6);
        memcpy(s->data + SONY_OEM + 0x434, s->rom + 0x7ffe0, 4);
        stl_le_p(s->data + 0x24be24, SONY_OEM);
        return;
    }
    v->local_valid[0xb4] = true;
    v->local[0xb4] = ldl_le_p(s->data + 0x1a0c68);
    v->seeded = true;
    /* Post-calibration inputs. See CMS-FRONTEND.md, N 125350 and N 1253c0. */
    stl_le_p(s->data + 0x210110, ldl_le_p(s->data + 0x2225ec) & 31);
    stw_le_p(s->data + 0x219b54 + 2 * 16, 45);
    v->fp_control = 0x37f;
    if (!v->config_override) {
        v->config[3] = ldl_le_p(s->data + 0x1cc320);
    }
    for (unsigned i = 10; i < 29; i++) {
        v->local_valid[i] = true;
    }
    v->cfg_valid[0x7] = true;
    v->cfg[0x7] = 0x0;
    v->cfg_valid[0xf] = true;
    v->cfg[0xf] = 0x0;
    v->cfg_valid[0x15] = true;
    v->special_valid[12] = v->special_valid[54] = true;
    v->special[12] = 0x2a00 & 0xfffff5ffU;
    v->special[54] = 6;
    v->cfg[0x15] = 0x480;
    vaio_isa_reset(v->isa);
    vaio_pmu_reset(v->pmu);
    memcpy(v->cmos + 0x10, vaio_cmos, sizeof(vaio_cmos));
    /* Fixed guest RTC sample from the i386 comparison run. No ticking. */
    static const uint8_t rtc[] = {
        0x48, 0, 0x15, 0, 1, 0, 3, 0x15, 0x12, 0x26, 0x26
    };
    memcpy(v->cmos, rtc, sizeof(rtc));
    v->cmos[0x0b] = 2;
    v->cmos[0x0d] = 0x80;
    v->pmu_valid[0x80] = v->pmu_valid[0xd1] = true;
    v->pmu_valid[0xb5] = true;
    memset(v->eeprom, 0xff, sizeof(v->eeprom));
    for (int i = 0xe0; i <= 0xe3; i++) {
        v->pmu_valid[i] = true;
    }
    /* Enumerate only the registers named by the captured Phoenix table. */
    for (int i = 0x1f500f; i < 0x1f5119; i += 7) {
        uint32_t handlers = ldl_le_p(s->rom + i);
        uint8_t index = s->rom[i + 4];
        if (handlers == 0x6e696e66) {
            v->pmu_valid[index] = true;
        } else if (handlers == 0x6073606d) {
            v->isa_valid[index] = true;
        } else {
            finish(s, "unknown-pci-handler", 2);
        }
    }
    /* Match the PIIX bridge defaults backing the i386 machine. */
    v->isa[0x60] = v->isa[0x61] = 0x80;
    v->isa[0x77] = 0x0c;
    v->isa[0x78] = 2;
    v->isa[0x70] = 0x80;
    unsigned pos = 0x1f3721;
    while (pos < 0x1f378c) {
        uint8_t kind = s->rom[pos];
        if (kind != 1 && kind != 2) {
            finish(s, "unknown-isa-record", 2);
        }
        v->isa_valid[s->rom[pos + 1]] = true;
        pos += kind == 1 ? 4 : 9;
    }
    if (pos != 0x1f378c) {
        finish(s, "isa-table-end", 2);
    }
    v->tags = g_hash_table_new(g_direct_hash, g_direct_equal);
    v->clock_origin = s->steps;
    s->initialized = (1ULL << 8) | (1ULL << 11) | (1ULL << 13) | (1ULL << 23);
    s->r[23] = 0;
    s->initialized |= 0xfffe | (1U << 17) | (1U << 22);
    s->r[22] = 1;
    s->r[1] = s->r[3] = s->r[6] = s->r[7] = 0;
    s->r[2] = ldl_le_p(v->code + 0x183990);
    s->r[8] = 0xfff0;
    s->r[11] = 0xffff0000;
    s->r[13] = 0;
    v->csr_valid[0] = true;
    for (unsigned i = 16; i < 22; i++) {
        v->csr_valid[i] = v->csr_valid[8 + i] = true;
        v->csr[8 + i] = 0xffff;
        v->ext[i] = 0x93;
    }
    v->csr_valid[30] = v->csr_valid[31] = v->csr_valid[34] = true;
    v->csr[30] = v->csr[31] = v->csr[34] = 0xffff;
    v->local_valid[0x53] = true;
    v->local[0x53] = 0x9b;
    v->ext[22] = v->ext[23] = 0x82;
    v->local_valid[0x3e] = true;
    v->local[0x3e] = 0xffff;
    /* N 99450..99480 LIDT writes the real-mode interrupt table pair. */
    v->local_valid[0x44] = v->local_valid[0x45] = true;
    v->local[0x44] = 0;
    v->local[0x45] = 0xffff;
    v->csr_valid[33] = v->csr_valid[59] = true;
    v->csr[0] = 2;
    v->csr[17] = 0xf000;
    v->csr[25] = 0xffff;
    v->csr[33] = 1;
    v->local_valid[0x80] = v->local_valid[0x81] = true;
    v->local_valid[0xae] = v->local_valid[0x23] = v->local_valid[0x24] = true;
    v->local[0x80] = 0x17f6c4;
    v->local[0x81] = 13;
    v->local[0x23] = 0x60000010;
    v->csr_valid[35] = v->csr_valid[36] = v->cfg_valid[2] = true;
    v->cfg_valid[0x31] = v->cfg_valid[0x39] = true;
    v->cfg_valid[8] = true;
    v->cfg_valid[0x59] = true;
    v->cfg[0x59] = v->control;
    v->local_valid[0x7e] = v->local_valid[0x82] = v->local_valid[0xa4] = true;
    v->local[0xa4] = v->ext[48] = 0x04000000 >> 2;
    v->local_valid[0xab] = v->local_valid[0xac] = true;
    v->local[0xab] = 0x219bd0;
    v->local[0xac] = 0x221bc8;
    v->scratch_valid[0x22] = true;
    v->scratch[0x22] = SONY_OEM;
    v->scratch_valid[0x23] = true;
    v->scratch[0x23] = 112 << 20;
    v->local_valid[0xad] = v->local_valid[0x1d] = v->local_valid[0x1e] = true;
    v->local_valid[0x63] = v->local_valid[0x64] = v->local_valid[0x65] = true;
    v->local_valid[0x26] = v->local_valid[0x28] = v->local_valid[0x3a] = true;
    v->local_valid[0x99] = true;
    v->local_valid[0x9e] = true;
    v->csr_valid[23] = true;
    v->local_valid[0x3f] = v->local_valid[0x40] = true;
    v->local_valid[0x41] = v->local_valid[0x42] = true;
    v->local[0x41] = 0xffff;
    v->local[0x42] = 0x8b;
    v->scratch_valid[0x39] = v->scratch_valid[0x49] = true;
    v->scratch_valid[0x6f] = true;
    v->scratch_valid[0x70] = true;
    v->scratch_valid[0x4c] = true;
    /* N 11c920 tests the previous remap. No SMRAM mapping at reset. */
    for (unsigned i = 0x4d; i <= 0x50; i++) {
        v->scratch_valid[i] = true;
        v->scratch[i] = 0;
    }
    v->scratch_valid[0x0] = true;
    for (unsigned i = 0x29; i <= 0x2d; i++) {
        v->local_valid[i] = true;
        v->local[i] = 0;
    }
    v->local_valid[0x2f] = true;
    v->local[0x2f] = 0xffff0ff0;
    v->local_valid[0x30] = true;
    v->local[0x30] = 0x400;
    v->local_valid[0x31] = true;
    v->local[0x31] = 0x0;
    v->scratch_valid[0x24] = true;
    v->scratch_valid[0x31] = true;
    v->scratch[0x31] = 0xb52b0 >> 3;
    /* N A22F0 / B44F8 clear this before N A1640 tests it. */
    v->local_valid[0xe2] = v->local_valid[0xe4] = true;
    v->local_valid[0xdd] = true; /* Cleared by N 126aa8. */
    v->local[0x1d] = 0x1cc360;
    v->mode = 0x1078;
    v->local[0x1e] = v->strict ? 0x1078 : 0x78;
    v->local[0x63] = 0x10000;
    v->csr[8] = 0x400a;
    v->cfg_valid[3] = v->cfg_valid[0x2b] = v->cfg_valid[0x3b] = true;
    v->cfg[3] = ((uint32_t)s->rom[0x7be00 + 0x20a] << 24) | 0x880000;
    v->cfg[0x2b] = 0x200;
    v->cfg[0x3b] = 0x092266a6;
    v->cfg_valid[0x67] = true;
    v->cfg_valid[0x76] = true; /* N116C38 clears local 76 before guest execution. */
    v->cfg_valid[0x63] = true;
    v->cfg[0x63] = 0x01060003 | (s->rom[0x7e409] << 8);
    v->cfg[0x67] = 0x400;
    stl_le_p(s->data + 0x242a98, v->config[2]);
    v->local_valid[0xa2] = v->scratch_valid[0x57] = true;
    v->csr_valid[8] = true;
    stl_le_p(s->data + 0x222144, 4); /* A1AC0..A1B00 DRAM profile. */
    for (unsigned i = 0xde; i <= 0xe1; i++) {
        v->local[i] = 1;
        v->local_valid[i] = true;
    }
    uint32_t dram = ldl_le_p(s->data + SONY_OEM + 0xd4);
    if (dram != (128 << 20)) {
        finish(s, "unexpected-oem-memory", 2);
    }
    stl_le_p(s->data + 0x2220b8, dram);
    v->cfg_valid[1] = v->cfg_valid[0x29] = true;
    v->cfg[1] = dram;
    v->cfg[0x29] = dram - (16 << 20);
    stl_le_p(s->data + 0x2220bc, dram - (15 << 20));
    stl_le_p(s->data + 0x2220c0, dram);
    uint8_t *host = s->data + 0x221da0;
    for (unsigned i = 0; i < 3; i++) {
        uint8_t *f = host + (i << 8);
        stl_le_p(f, 0x03951279 + (i << 16));
        stl_le_p(f + 8, i ? 0x05000000 : 0x06000002);
        f[14] = 0x80;
    }
    host[4] = 6;
    host[0x59] = 0x0f;
    stq_le_p(host + 0x1a0, 0x4680805046ULL);
    stq_le_p(host + 0x1f0, 0x4680805046ULL);
    stl_le_p(s->data + 0x24be24, SONY_OEM);
    stl_le_p(s->data + 0x25633c, 0x8000);
    v->local_valid[0x5f] = true;
    v->local[0x5f] = 0x27c000;
    memset(s->data + 0x27c0e0, 8, 32);
    v->local_valid[0x60] = v->local_valid[0x62] = true;
    v->local[0x60] = 112 << 20;
    v->local[0x62] = 0x284000;
    stl_le_p(s->data + 0x25626c, 0x260000);
    stl_le_p(s->data + 0x2220c8, 0xffffffff);
}
