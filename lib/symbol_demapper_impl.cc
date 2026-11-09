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
#include "symbol_demapper_impl.h"

#include <math.h>
#include <stdio.h>

namespace gr {
  namespace isdbt {

        // TODO shouldn't these go somewhere else??
        const int symbol_demapper_impl::d_data_carriers_mode1 = 96; 
        const int symbol_demapper_impl::d_total_segments = 13; 
        const float symbol_demapper_impl::d_th_16qam = 2.0/sqrt(10.0); 
        const float symbol_demapper_impl::d_th_64qam = 2.0/sqrt(42.0); 

        symbol_demapper::sptr
            symbol_demapper::make(int mode, int segments_A, int constellation_size_A, int segments_B, int constellation_size_B, int segments_C, int constellation_size_C)
            {
                return gnuradio::get_initial_sptr
                    (new symbol_demapper_impl(mode, segments_A, constellation_size_A, segments_B, constellation_size_B, segments_C, constellation_size_C));
            }

        /*
         * The private constructor
         */
        symbol_demapper_impl::
            symbol_demapper_impl(int mode, int segments_A, int constellation_size_A, int segments_B, int constellation_size_B, int segments_C, int constellation_size_C)
                : gr::sync_block("symbol_demapper",
                    gr::io_signature::make(1, 1, 
                        sizeof(gr_complex) * d_total_segments *
                            d_data_carriers_mode1 * ((int)pow(2.0,mode-1))),
                    gr::io_signature::make3(1, 3, sizeof(unsigned char) * segments_A * d_data_carriers_mode1 * ((int)pow(2.0,mode-1)), sizeof(unsigned char) * (segments_B?segments_B:1) * d_data_carriers_mode1 * ((int)pow(2.0,mode-1)), sizeof(unsigned char) * (segments_C?segments_C:1) * d_data_carriers_mode1 * ((int)pow(2.0,mode-1))))
                        //sizeof(unsigned char) * d_total_segments * d_data_carriers_mode1 * ((int)pow(2.0,mode-1))))
        {
            d_mode = mode; 
            d_const_size_A = constellation_size_A;
		   	d_const_size_B = constellation_size_B;
			d_const_size_C = constellation_size_C;	
            
			// We check if the total segments are what the should
			assert(segments_A + segments_B + segments_C == d_total_segments);

			d_nsegments_A = segments_A;
			d_nsegments_B = segments_B;
			d_nsegments_C = segments_C;
            // The constellation of each layer is now chosen once per layer in work()
            // (demap_layer()), not through a pointer to member function per carrier.
            if (d_const_size_A!=4 && d_const_size_A!=16 && d_const_size_A!=64) {
                std::cout << "symbol_demapper: error in d_const_size_A\n";
            }
            if (d_const_size_B!=4 && d_const_size_B!=16 && d_const_size_B!=64) {
				std::cout << "symbol_demapper: error in d_const_size_B\n";
			}
            if (d_const_size_C!=4 && d_const_size_C!=16 && d_const_size_C!=64) {
				std::cout << "symbol_demapper: error in d_const_size_C\n";
			}

            d_carriers_per_segment = d_data_carriers_mode1 * 
                ((int)pow(2.0,mode-1)); 
            
            d_noutput = d_total_segments*d_carriers_per_segment;
		   	d_noutput_A = segments_A*d_carriers_per_segment;
		   	d_noutput_B = segments_B*d_carriers_per_segment;
		   	d_noutput_C = segments_C*d_carriers_per_segment;

	
            
        }

        /*
         * Our virtual destructor.
         */
        symbol_demapper_impl::~symbol_demapper_impl()
        {
        }

        /*
         * The decision for one carrier. These are the expressions of the former
         * find_constellation_value_qpsk/16qam/64qam, unchanged (the same float
         * comparisons, combined with & and |, so a NaN gives the same bits), with
         * the thresholds passed in: work() reads them once per call, because the
         * output is an unsigned char pointer and the compiler would otherwise reload
         * the static members after every store.
         */
        static inline unsigned int
            constellation_value_qpsk(gr_complex val)
            {
                return (val.real()<0)<<1 | (val.imag()<0); 
            }

        static inline unsigned int
            constellation_value_16qam(gr_complex val, float th_16qam, float minus_th_16qam)
            {
                return ((val.real()<0)<<3) | ((val.real()<th_16qam & val.real()>minus_th_16qam)<<1) | ((val.imag()<0)<<2) | ((val.imag()<th_16qam & val.imag()>minus_th_16qam));
            }

        static inline unsigned int
            constellation_value_64qam(gr_complex val, float th_64qam, float two_th_64qam, float three_th_64qam,
                    float minus_th_64qam, float minus_two_th_64qam, float minus_three_th_64qam)
            {
                return ((val.real()<0)<<5) | ((val.real()<two_th_64qam & val.real()>minus_two_th_64qam)<<3) | (( (val.real()>th_64qam & val.real()<three_th_64qam)|(val.real()<minus_th_64qam & val.real()>minus_three_th_64qam) )<<1) \
                    | ((val.imag()<0)<<4) | ((val.imag()<two_th_64qam & val.imag()>minus_two_th_64qam)<<2) | (( (val.imag()>th_64qam & val.imag()<three_th_64qam)|(val.imag()<minus_th_64qam & val.imag()>minus_three_th_64qam) )) ;
            }

        /*
         * Demaps the ncarriers carriers of one layer of one symbol. The constellation is
         * chosen once, outside the loop over the carriers.
         */
        void
            symbol_demapper_impl::demap_layer(int const_size, const gr_complex * in, unsigned char * out, int ncarriers) const
            {
                // the same float values as the expressions of the former functions:
                // d_th_16qam, -d_th_16qam, d_th_64qam, 2*d_th_64qam, 3*d_th_64qam, -d_th_64qam,
                // -2*d_th_64qam and -3*d_th_64qam
                const float th_16qam = d_th_16qam;
                const float minus_th_16qam = -d_th_16qam;
                const float th_64qam = d_th_64qam;
                const float two_th_64qam = 2*d_th_64qam;
                const float three_th_64qam = 3*d_th_64qam;
                const float minus_th_64qam = -d_th_64qam;
                const float minus_two_th_64qam = -2*d_th_64qam;
                const float minus_three_th_64qam = -3*d_th_64qam;

                switch (const_size) {
                    case 4:
                        for (int carrier = 0; carrier<ncarriers; carrier++)
                            out[carrier] = constellation_value_qpsk(in[carrier]);
                        break;
                    case 16:
                        for (int carrier = 0; carrier<ncarriers; carrier++)
                            out[carrier] = constellation_value_16qam(in[carrier], th_16qam, minus_th_16qam);
                        break;
                    case 64:
                        for (int carrier = 0; carrier<ncarriers; carrier++)
                            out[carrier] = constellation_value_64qam(in[carrier], th_64qam, two_th_64qam, three_th_64qam,
                                    minus_th_64qam, minus_two_th_64qam, minus_three_th_64qam);
                        break;
                    default:
                        // an unknown constellation (already reported by the constructor)
                        break;
                }
            }

        int
            symbol_demapper_impl::work(int noutput_items,
                    gr_vector_const_void_star &input_items,
                    gr_vector_void_star &output_items)
            {
                const gr_complex *in = (const gr_complex *) input_items[0];
				unsigned char *out_A = (unsigned char *) output_items[0];
				// outputs B and C are optional (absent layers): do not read past output_items
				unsigned char *out_B = output_items.size()>=2 ? (unsigned char *) output_items[1] : nullptr;
				unsigned char *out_C = output_items.size()>=3 ? (unsigned char *) output_items[2] : nullptr;
				//printf("%d\t %d\t %d\n",  d_nsegments_A*d_carriers_per_segment, (d_nsegments_A + d_nsegments_B)*d_carriers_per_segment, (d_nsegments_A + d_nsegments_B+ d_nsegments_C)*d_carriers_per_segment);

                bool out_B_connected = output_items.size()>=2;
                bool out_C_connected = output_items.size()>=3;		
				//printf("output_items.size() = %lu\n", output_items.size());		
				//printf("---SYMBOL DEMAPPER-> noutput_items = %d\n",noutput_items);
				for (int i = 0; i < noutput_items; i++)
                {
                    demap_layer(d_const_size_A, &in[i*d_noutput], &out_A[i*d_noutput_A], d_noutput_A);
					if (out_B_connected)
                        demap_layer(d_const_size_B, &in[i*d_noutput+d_noutput_A], &out_B[i*d_noutput_B], d_noutput_B);
                    if (out_C_connected)
                        demap_layer(d_const_size_C, &in[i*d_noutput+d_noutput_A+d_noutput_B], &out_C[i*d_noutput_C], d_noutput_C);
                }

                // Tell runtime system how many output items we produced.
                return noutput_items;
            }

    } /* namespace isdbt */
} /* namespace gr */

