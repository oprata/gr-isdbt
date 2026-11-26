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

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <gnuradio/io_signature.h>
#include "bit_deinterleaver_impl.h"

#include <stdio.h>
#include <algorithm>
#include <cstring>

namespace gr {
    namespace isdbt {

        // shouldn't these go somewhere else??
        const int bit_deinterleaver_impl::
            d_data_carriers_mode1 = 96; 
        //const int bit_deinterleaver_impl::
          //  d_total_segments = 13; 
        const int bit_deinterleaver_impl::
            d_total_layers = 1; 
		const int bit_deinterleaver_impl::
			d_layer = 0;
		//const int bit_deinterleaver_impl::
		//	d_layer_A = 0;
		//const int bit_deinterleaver_impl::
		//	d_layer_B = 1;
		//const int bit_deinterleaver_impl::
		//	d_layer_C = 2;

        const int bit_deinterleaver_impl::
            d_delay_qpsk[2] = {0, 120}; 
        const int bit_deinterleaver_impl::
            d_delay_16qam[4] = {0, 40, 80, 120}; 
        const int bit_deinterleaver_impl::
            d_delay_64qam[6] = {0, 24, 48, 72, 96, 120}; 

        bit_deinterleaver::sptr
            bit_deinterleaver::make(int mode, int segments, int constellation_size)
            {
                return gnuradio::get_initial_sptr
                    (new bit_deinterleaver_impl(mode, segments, constellation_size));
            }

        /*
         * The private constructor
         */
        bit_deinterleaver_impl::
            bit_deinterleaver_impl(int mode, int segments, int constellation_size)
            	: gr::sync_interpolator("bit_deinterleaver",
                    gr::io_signature::make(1, 1, 
                        sizeof(unsigned char) * segments *
                        d_data_carriers_mode1 * ((int)pow(2.0, mode-1))),
                   // gr::io_signature::make3(1, 1, sizeof(unsigned char)), d_total_segments * d_data_carriers_mode1 * ((int)pow(2.0, mode-1))) Original implementation
                	gr::io_signature::make(1, 1, sizeof(unsigned char)), segments * d_data_carriers_mode1 * ((int)pow(2.0, mode-1))) //Implementation that still works
					//gr::io_signature::make3(1, 3, sizeof(unsigned char), sizeof(unsigned char), sizeof(unsigned char)), d_total_segments* d_data_carriers_mode1 * ((int)pow(2.0, mode-1)))
					//gr::io_signature::make3(1, 3, sizeof(unsigned char), sizeof(unsigned char), sizeof(unsigned char)), (segments_A* d_data_carriers_mode1 * ((int)pow(2.0, mode-1)), segments_B* d_data_carriers_mode1 * ((int)pow(2.0, mode-1)), segments_C* d_data_carriers_mode1 * ((int)pow(2.0, mode-1))))
        {
            d_mode = mode; 
            d_const_size = constellation_size;
            //d_const_size_A = constellation_size_A;
			//d_const_size_B = constellation_size_B;
			//d_const_size_C = constellation_size_C;

            d_num_bits = log2(constellation_size);
            //d_num_bits_A = log2(constellation_size_A);
            //d_num_bits_B = log2(constellation_size_B);
            //d_num_bits_C = log2(constellation_size_C);

			d_nsegments = segments;
			//d_nsegments_A = segments_A;
			//d_nsegments_B = segments_B;
			//d_nsegments_C = segments_C;

			printf("Segments: %d\n", segments);
            d_carriers_per_segment = d_data_carriers_mode1 * 
                ((int)pow(2.0, mode-1)); 
            d_noutput = d_nsegments * d_carriers_per_segment; 
            //d_noutput = d_total_segments * d_carriers_per_segment; 
			printf("d_noutput: %d\n",d_noutput);


            if (d_const_size==4) {
				d_delay = d_delay_qpsk;
			} else if (d_const_size==16) {
				d_delay = d_delay_16qam;
			} else if (d_const_size==64) {
				d_delay = d_delay_64qam;
			} else {
				std::cout << "bit_deinterleaver: error in d_const_size\n";                  
			}
            // the history starts as the 120 zeros the deque started with
            d_hist_len = 120;
            for (int b = 0; b < d_num_bits; b++)
                d_hist_len = std::max(d_hist_len, d_delay[b]);
            d_buf.assign(d_hist_len, 0);


            /*if (d_const_size_A==4) {
                d_delay_A = d_delay_qpsk; 
            } else if (d_const_size_A==16) {
                d_delay_A = d_delay_16qam; 
            } else if (d_const_size_A==64) {
                d_delay_A = d_delay_64qam; 
            } else {
                std::cout << "bit_deinterleaver: error in d_const_size_A\n"; 
            }

            if (d_const_size_B==4) {
				d_delay_B = d_delay_qpsk;
			} else if (d_const_size_B==16) {
				d_delay_B = d_delay_16qam;
			} else if (d_const_size_B==64) {
				d_delay_B = d_delay_64qam;
			} else {
				std::cout << "bit_deinterleaver: error in d_const_size_B\n";                  
			}

            if (d_const_size_C==4) {
				d_delay_C = d_delay_qpsk;
			} else if (d_const_size_C==16) {
				d_delay_C = d_delay_16qam;
			} else if (d_const_size_C==64) {
				d_delay_C = d_delay_64qam;
			} else {
				std::cout << "bit_deinterleaver: error in d_const_size_C\n";                  
			}*/
	
        }

        /*
         * Our virtual destructor.
         */
        bit_deinterleaver_impl::~bit_deinterleaver_impl()
        {
        }

        namespace {
        // out[t] = OR over b of (cur[t - delay[b]] & (1 << b)): bit b of the
        // output comes from the input delay[b] carriers back. NB known at
        // compile time, so the loop over t is vectorised.
        template <int NB>
        void deinterleave(const unsigned char* cur, unsigned char* __restrict out, int n,
                          const int* delay)
        {
            const unsigned char* p[NB];
            for (int b = 0; b < NB; b++)
                p[b] = cur - delay[b];
            for (int t = 0; t < n; t++) {
                unsigned char v = 0;
                for (int b = 0; b < NB; b++)
                    v |= (unsigned char)(p[b][t] & (1u << b));
                out[t] = v;
            }
        }
        } // namespace

        /*
         * Our work function.
         */
        int
            bit_deinterleaver_impl::work(int noutput_items,
                    gr_vector_const_void_star &input_items,
                    gr_vector_void_star &output_items)
            {	
                const unsigned char *in = (const unsigned char*) input_items[0];
                unsigned char *out = (unsigned char *) output_items[0];
                //unsigned char *out_A = (unsigned char *) output_items[0];
				//unsigned char *out_B = (unsigned char *) output_items[1];
				//unsigned char *out_C = (unsigned char *) output_items[2];
               
				//bool out_B_connected = output_items.size()>=2;
				//bool out_C_connected = output_items.size()>=3;

				// Do <+signal processing+>
                // whole input vectors, as the former loop (always all of them:
                // a sync_interpolator asks for multiples of d_noutput)
                const int n = (noutput_items / d_noutput) * d_noutput;
                // the history, then this call's input
                d_buf.resize(size_t(d_hist_len) + size_t(n));
                std::memcpy(&d_buf[d_hist_len], in, size_t(n));
                const unsigned char* cur = &d_buf[d_hist_len];
                switch (d_num_bits) {
                    case 2: deinterleave<2>(cur, out, n, d_delay); break;
                    case 4: deinterleave<4>(cur, out, n, d_delay); break;
                    case 6: deinterleave<6>(cur, out, n, d_delay); break;
                    default:
                        for (int t = 0; t < n; t++) {
                            unsigned char v = 0;
                            for (int b = 0; b < d_num_bits; b++)
                                v |= (unsigned char)(cur[t - d_delay[b]] & (1u << b));
                            out[t] = v;
                        }
                }
                // keep the last d_hist_len bytes for the next call
                std::memmove(&d_buf[0], &d_buf[n], size_t(d_hist_len));
                d_buf.resize(size_t(d_hist_len));
                // Tell runtime system how many output items we produced.
                return noutput_items;
            }

    } /* namespace isdbt */
} /* namespace gr */

