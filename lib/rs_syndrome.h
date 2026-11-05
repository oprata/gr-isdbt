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

#ifndef INCLUDED_ISDBT_RS_SYNDROME_H
#define INCLUDED_ISDBT_RS_SYNDROME_H

namespace gr {
namespace isdbt {

/*!
 * \brief Syndrome check of the ISDB-T outer code, RS(204,188): the shortened
 * RS(255,239) over GF(2^8) with x^8+x^4+x^3+x^2+1, first consecutive root 0
 * and primitive element alpha, as reed_solomon_dec_isdbt sets up GNU Radio's
 * decode_rs_char.
 *
 * The 16 syndromes are S_i = r(alpha^i), i = 0..15, of the 204 received
 * bytes (the 51 zero bytes of the shortening do not change them). They are
 * all zero exactly when the packet is a codeword; decode_rs_char then returns
 * 0 and leaves the packet untouched, so the caller can skip it. With a
 * nonzero syndrome the caller runs decode_rs_char as before.
 *
 * decode_rs_char computes the same syndromes byte by byte with log and
 * antilog tables (two lookups and a modulo per syndrome and byte, over the
 * 255 bytes). Here: one table lookup per syndrome and byte, or on aarch64
 * the 16 syndromes at once with NEON (carry-less multiply, vmull_p8).
 */
bool rs_204_is_codeword(const unsigned char* r);

} // namespace isdbt
} // namespace gr

#endif /* INCLUDED_ISDBT_RS_SYNDROME_H */
