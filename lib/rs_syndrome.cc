/* -*- c++ -*- */
/*
 * Copyright 2026 Oscavo Prata <oprata@gmail.com>
 *
 * This is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 3, or (at your option)
 * any later version.
 *
 * This software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "rs_syndrome.h"

#include <cstdint>

#if defined(ISDBT_RS_NEON) && defined(__aarch64__)
#include <arm_neon.h>
#define ISDBT_RS_USE_NEON 1
#endif

namespace gr {
namespace isdbt {

namespace {

constexpr int kLen = 204;    // received bytes (255 - 51 of shortening)
constexpr int kRun = kLen / 4;   // NEON: 4 independent Horner runs of 51 bytes
static_assert(kRun * 4 == kLen, "204 = 4 x 51");
constexpr int kRoots = 16;   // 255 - 239
constexpr unsigned kPoly = 0x11d;

// a * b in GF(2^8) mod kPoly
uint8_t gf_mul(uint8_t a, uint8_t b)
{
    unsigned p = 0, x = a;
    for (int bit = 0; bit < 8; ++bit) {
        if (b & (1u << bit))
            p ^= x << bit;
    }
    for (int bit = 14; bit >= 8; --bit) {
        if (p & (1u << bit))
            p ^= kPoly << (bit - 8);
    }
    return uint8_t(p);
}

struct Tables {
    uint8_t alpha[kRoots];            // alpha^i
#ifdef ISDBT_RS_USE_NEON
    uint8_t alpha51[kRoots];          // alpha^(51 i): joins the 4 runs
    uint8_t reduce[128];              // h(x) * x^8 mod kPoly, for the high byte h of a product
#else
    uint8_t mul[kRoots][256];         // x * alpha^i
#endif
    Tables()
    {
        uint8_t a = 1;
        for (int i = 0; i < kRoots; ++i) {
            alpha[i] = a;
            a = gf_mul(a, 2);
        }
#ifdef ISDBT_RS_USE_NEON
        for (int i = 0; i < kRoots; ++i) {
            uint8_t x = 1;
            for (int n = 0; n < kRun; ++n)
                x = gf_mul(x, alpha[i]);
            alpha51[i] = x;
        }
        for (int h = 0; h < 128; ++h) {
            unsigned p = unsigned(h) << 8;
            for (int bit = 14; bit >= 8; --bit) {
                if (p & (1u << bit))
                    p ^= kPoly << (bit - 8);
            }
            reduce[h] = uint8_t(p);
        }
#else
        for (int i = 0; i < kRoots; ++i)
            for (int x = 0; x < 256; ++x)
                mul[i][x] = gf_mul(uint8_t(x), alpha[i]);
#endif
    }
};

const Tables& tables()
{
    static const Tables t;
    return t;
}

} // namespace

bool rs_204_is_codeword(const unsigned char* r)
{
    const Tables& t = tables();
#ifdef ISDBT_RS_USE_NEON
    // Lane i holds S_i, computed by Horner as decode_rs_char does:
    // S_i <- S_i * alpha^i ^ r_j. One chain would wait on every multiply, so
    // the 204 bytes are split into 4 runs of 51, run c giving S_i^(c) over its
    // bytes; then S_i = ((S^(0) b + S^(1)) b + S^(2)) b + S^(3), b = alpha^(51 i).
    const uint8x16_t a = vld1q_u8(t.alpha);
    const uint8x16_t b = vld1q_u8(t.alpha51);
    // (four vld1q_u8, not vld1q_u8_x4: older GCCs lack the latter)
    const uint8x16x4_t red0 = {{vld1q_u8(t.reduce), vld1q_u8(t.reduce + 16),
                                vld1q_u8(t.reduce + 32), vld1q_u8(t.reduce + 48)}};
    const uint8x16x4_t red1 = {{vld1q_u8(t.reduce + 64), vld1q_u8(t.reduce + 80),
                                vld1q_u8(t.reduce + 96), vld1q_u8(t.reduce + 112)}};
    const uint8x16_t k64 = vdupq_n_u8(64);
    // x * c lane by lane in GF(2^8): the carry-less product (vmull_p8) has up to
    // 15 bits; its high byte h (< 128) is folded back as h(x) * x^8 mod the
    // field polynomial, read from a 128-byte table (two 64-byte lookups; for
    // h < 64, h - 64 wraps above 63 and the second lookup keeps the first).
    const auto mul = [&](uint8x16_t x, uint8x16_t c) {
        const uint16x8_t p0 = vreinterpretq_u16_p16(vmull_p8(
            vreinterpret_p8_u8(vget_low_u8(x)), vreinterpret_p8_u8(vget_low_u8(c))));
        const uint16x8_t p1 = vreinterpretq_u16_p16(vmull_p8(
            vreinterpret_p8_u8(vget_high_u8(x)), vreinterpret_p8_u8(vget_high_u8(c))));
        const uint8x16_t lo = vcombine_u8(vmovn_u16(p0), vmovn_u16(p1));
        const uint8x16_t hi = vcombine_u8(vshrn_n_u16(p0, 8), vshrn_n_u16(p1, 8));
        uint8x16_t fold = vqtbl4q_u8(red0, hi);
        fold = vqtbx4q_u8(fold, red1, vsubq_u8(hi, k64));
        return veorq_u8(lo, fold);
    };
    const unsigned char* r1 = r + kRun;
    const unsigned char* r2 = r + 2 * kRun;
    const unsigned char* r3 = r + 3 * kRun;
    uint8x16_t s0 = vdupq_n_u8(r[0]), s1 = vdupq_n_u8(r1[0]);
    uint8x16_t s2 = vdupq_n_u8(r2[0]), s3 = vdupq_n_u8(r3[0]);
    for (int j = 1; j < kRun; ++j) {
        s0 = veorq_u8(mul(s0, a), vdupq_n_u8(r[j]));
        s1 = veorq_u8(mul(s1, a), vdupq_n_u8(r1[j]));
        s2 = veorq_u8(mul(s2, a), vdupq_n_u8(r2[j]));
        s3 = veorq_u8(mul(s3, a), vdupq_n_u8(r3[j]));
    }
    uint8x16_t s = veorq_u8(mul(s0, b), s1);
    s = veorq_u8(mul(s, b), s2);
    s = veorq_u8(mul(s, b), s3);
    return vmaxvq_u8(s) == 0;
#else
    uint8_t s[kRoots];
    for (int i = 0; i < kRoots; ++i)
        s[i] = r[0];
    for (int j = 1; j < kLen; ++j) {
        const uint8_t rj = r[j];
        for (int i = 0; i < kRoots; ++i)
            s[i] = uint8_t(t.mul[i][s[i]] ^ rj);
    }
    uint8_t any = 0;
    for (int i = 0; i < kRoots; ++i)
        any |= s[i];
    return any == 0;
#endif
}

} // namespace isdbt
} // namespace gr
