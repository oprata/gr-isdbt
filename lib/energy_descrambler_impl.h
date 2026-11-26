/* -*- c++ -*- */
/*  
 * Copyright 2015, 2016, 2017, 2018, 2019, 2020, 2021
 *   Federico "Larroca" La Rocca <flarroca@fing.edu.uy>
 *   Pablo Belzarena 
 *   Gabriel Gomez Sena 
 *   Pablo Flores Guridi 
 *   Victor Gonzalez Barbone
 *
 *   Instituto de Ingenieria Electrica, Facultad de Ingenieria,
 *   Universidad de la Republica, Uruguay.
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
 *  
 * You should have received a copy of the GNU General Public License
 * along with this software; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 *
 */

#ifndef INCLUDED_ISDBT_ENERGY_DESCRAMBLER_IMPL_H
#define INCLUDED_ISDBT_ENERGY_DESCRAMBLER_IMPL_H

#include <isdbt/energy_descrambler.h>
#include <vector>

namespace gr {
  namespace isdbt {

    class energy_descrambler_impl : public energy_descrambler
    {
     private:
      static const int d_SYNC;
      static const int d_TSP_SIZE;

      // Register for PRBS
      int d_reg;

      // The PRBS bytes from init_prbs() on (Rodada 80): 8 clocks of the
      // 15-bit register per byte, kPrbsPeriod bytes (8 periods of the
      // register, after which the bytes repeat) and kPrbsPad more so that
      // a packet is read without wrapping. d_pos: the next byte.
      static const int kPrbsPeriod = 32767;
      static const int kPrbsPad = 256;
      std::vector<unsigned char> d_prbs;
      int d_pos;

      // Index
      int d_index;
      // Search interval
      int d_search;

      int d_offset;


      /*! 
       * Initialize the PRBS (pseudo-random bit-sequence) generator. 
       */
      void init_prbs(); 

      /*!
       * Advance the PRBS (pseudo-random bit-sequence) generator clock steps. 
       */
      int clock_prbs(int clocks);

     public:
      energy_descrambler_impl();
      ~energy_descrambler_impl();

      // Where all the action really happens
      void forecast (int noutput_items, gr_vector_int &ninput_items_required);

      int general_work(int noutput_items,
		       gr_vector_int &ninput_items,
		       gr_vector_const_void_star &input_items,
		       gr_vector_void_star &output_items);
    };

  } // namespace isdbt
} // namespace gr

#endif /* INCLUDED_ISDBT_ENERGY_DESCRAMBLER_IMPL_H */

