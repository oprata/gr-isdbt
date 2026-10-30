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

#ifndef INCLUDED_ISDBT_TIME_DEINTERLEAVER_IMPL_H
#define INCLUDED_ISDBT_TIME_DEINTERLEAVER_IMPL_H

#include <isdbt/time_deinterleaver.h>
#include <vector>

namespace gr {
  namespace isdbt {

    class time_deinterleaver_impl : public time_deinterleaver
    {
     private:
        static const int d_data_carriers_mode1; 
        static const int d_total_segments; 

        int d_mode; 
	    int d_nsegments_A;
		int d_nsegments_B;
		int d_nsegments_C;	
        // following the standard's syntax, this is the 
        // interleaver's depth. 
        int d_I_A; 
        int d_I_B; 
        int d_I_C; 
        int d_carriers_per_segment; 
        int d_noutput; 

        // The delay lines of the carriers, grouped by delay. A carrier is
        // delayed by I*(95-mi) symbols (mi = 5*carrier mod 96 inside its
        // segment), so there are at most 96 different delays per layer.
        // Each class keeps a ring of rows, one row per symbol holding the
        // carriers of that delay side by side: every symbol reads and
        // rewrites one contiguous row per class. The former layout (one
        // heap circular_buffer per carrier, 4992 of them, ~4.5 MB for the
        // bench signal) touched one cache line in each of 4992 buffers per
        // symbol; on a 1 MB L2 (Raspberry Pi 4) that took more than a core.
        struct delay_class {
            int delay;                      // in OFDM symbols (0: no delay)
            int pos;                        // row read, then rewritten
            std::vector<int> carriers;      // carrier indices in the symbol
            std::vector<gr_complex> rows;   // delay * carriers.size(), zeros at start
        };
        std::vector<delay_class> d_classes;

     public:
      //time_deinterleaver_impl(int mode, int length);
      time_deinterleaver_impl(int mode, int segments_A, int length_A, int segments_B, int length_B, int segments_C, int lenght_C); 
      ~time_deinterleaver_impl();

      // Where all the action really happens
      int work(int noutput_items,
	       gr_vector_const_void_star &input_items,
	       gr_vector_void_star &output_items);
    };

  } // namespace isdbt
} // namespace gr

#endif /* INCLUDED_ISDBT_TIME_DEINTERLEAVER_IMPL_H */

