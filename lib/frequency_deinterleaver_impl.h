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

#ifndef INCLUDED_ISDBT_FREQUENCY_DEINTERLEAVER_IMPL_H
#define INCLUDED_ISDBT_FREQUENCY_DEINTERLEAVER_IMPL_H

#include <isdbt/frequency_deinterleaver.h>
#include <vector>

namespace gr {
  namespace isdbt {

    class frequency_deinterleaver_impl : public frequency_deinterleaver
    {
     private:
         int d_mode; 
         bool d_1seg; 
         int d_carriers_per_segment; 
         int d_noutput; 

         /*!
          * The three steps below composed into one permutation, computed in the
          * constructor: output carrier i of a symbol is input carrier d_perm[i]
          * (at most 13*384 carriers, so it fits in 16 bits).
          */
         std::vector<unsigned short> d_perm;
       
            
         static const int d_data_carriers_mode1; 
         static const int d_total_segments; 

         static const int d_random_perm_mode1[]; 
         static const int d_random_perm_mode2[]; 
         static const int d_random_perm_mode3[]; 

         /*The current random permutation matrix*/
         const int * d_random_perm; 

         /*!
          * Runs the three steps below on carrier indices to fill d_perm.
          */
         void build_permutation();

         /*!
          * It simply derandomizes the carriers of each segment as specified by the standard. More 
          * details are commented in the cc code. They work on carrier indices (see build_permutation()).
          */
         int * derandomize(const int * random, int * not_random);
         
         /*!
          * It simply derotates the carriers of each segment as specified by the standard. More 
          * details are commented in the cc code. 
          
          */
         int * derotate(const int * rotated, int * derotated);
         
         /*!
          * It performs the inter-segment interleaving as specified in the standard. More 
          * details are commented in the cc code. 
          TODO It currently 
          * does not support differential modulation schemes, which would require a separate interleaving. 
          */
         int * intersegment_deinterleave(const int * interleaved, int * deinterleaved);



     public:
      frequency_deinterleaver_impl(bool oneseg, int mode);
      ~frequency_deinterleaver_impl();

      // Where all the action really happens
      int work(int noutput_items,
	       gr_vector_const_void_star &input_items,
	       gr_vector_void_star &output_items);
    };

  } // namespace isdbt
} // namespace gr

#endif /* INCLUDED_ISDBT_FREQUENCY_DEINTERLEAVER_IMPL_H */

