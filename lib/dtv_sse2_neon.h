/* -*- c++ -*- */
/*
 * dtv_sse2_neon.h - the SSE2 intrinsics used by viterbi_decoder, on NEON (aarch64).
 *
 * The SSE2 Viterbi of viterbi_decoder_impl.cc (from gr-dtv) uses 13 integer
 * intrinsics on 16 x 8-bit lanes. Each one maps to one NEON instruction with the
 * same lane semantics (wrapping 8-bit add/sub, signed 8-bit compare, 16-bit
 * left shift, byte interleave), so the SSE2 code runs unchanged on aarch64 and
 * gives the same output as the SSE2 and the generic C code.
 *
 * This is free software; you can redistribute it and/or modify it under the
 * terms of the GNU General Public License as published by the Free Software
 * Foundation; either version 3, or (at your option) any later version.
 */
#ifndef INCLUDED_ISDBT_DTV_SSE2_NEON_H
#define INCLUDED_ISDBT_DTV_SSE2_NEON_H

#include <arm_neon.h>

typedef int8x16_t __m128i;

static inline __m128i _mm_setzero_si128(void) { return vdupq_n_s8(0); }
static inline __m128i _mm_set1_epi8(char b) { return vdupq_n_s8((int8_t)b); }
static inline __m128i _mm_add_epi8(__m128i a, __m128i b) { return vaddq_s8(a, b); }
static inline __m128i _mm_sub_epi8(__m128i a, __m128i b) { return vsubq_s8(a, b); }
static inline __m128i _mm_and_si128(__m128i a, __m128i b) { return vandq_s8(a, b); }
static inline __m128i _mm_or_si128(__m128i a, __m128i b) { return vorrq_s8(a, b); }
static inline __m128i _mm_xor_si128(__m128i a, __m128i b) { return veorq_s8(a, b); }
/* SSE2: (~a) & b; NEON vbic(x, y) = x & ~y */
static inline __m128i _mm_andnot_si128(__m128i a, __m128i b) { return vbicq_s8(b, a); }
/* signed 8-bit a > b -> 0xFF / 0x00 */
static inline __m128i _mm_cmpgt_epi8(__m128i a, __m128i b)
{
    return vreinterpretq_s8_u8(vcgtq_s8(a, b));
}
/* 16-bit lanes shifted left; a count above 15 gives 0, as in SSE2 */
static inline __m128i _mm_slli_epi16(__m128i a, int imm)
{
    if (imm > 15)
        return vdupq_n_s8(0);
    return vreinterpretq_s8_s16(vshlq_s16(vreinterpretq_s16_s8(a), vdupq_n_s16((int16_t)imm)));
}
static inline __m128i _mm_unpacklo_epi8(__m128i a, __m128i b) { return vzip1q_s8(a, b); }
static inline __m128i _mm_unpackhi_epi8(__m128i a, __m128i b) { return vzip2q_s8(a, b); }
static inline void _mm_store_si128(__m128i* p, __m128i a) { vst1q_s8((int8_t*)p, a); }

#endif /* INCLUDED_ISDBT_DTV_SSE2_NEON_H */
