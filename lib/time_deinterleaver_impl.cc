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
#include "time_deinterleaver_impl.h"
#include <stdio.h>

// The delay-line row of the class this many classes ahead is prefetched
// while the current one is copied (see general_work).
#ifndef TDI_PREFETCH_AHEAD
#define TDI_PREFETCH_AHEAD 2
#endif

namespace gr {
    namespace isdbt {


        // TODO shouldn't these be defined somewhere else??
        const int time_deinterleaver_impl::d_data_carriers_mode1 = 96; 
        const int time_deinterleaver_impl::d_total_segments = 13; 

        time_deinterleaver::sptr
            time_deinterleaver::make(int mode, int segments_A, int length_A, int segments_B, int length_B, int segments_C, int length_C)
            {
                return gnuradio::get_initial_sptr
                    (new time_deinterleaver_impl(mode, segments_A, length_A, segments_B, length_B, segments_C, length_C));
            }

        /*
         * The private constructor
         */
        time_deinterleaver_impl::time_deinterleaver_impl(int mode, int segments_A, int length_A, int segments_B, int length_B, int segments_C, int length_C)
            : gr::sync_block("time_deinterleaver",
                    gr::io_signature::make(1, 1, sizeof(gr_complex)*d_total_segments*d_data_carriers_mode1*((int)pow(2.0,mode-1))),
                    gr::io_signature::make(1, 1, sizeof(gr_complex)*d_total_segments*d_data_carriers_mode1*((int)pow(2.0,mode-1))))
        {
            d_mode = mode; 
            d_I_A = length_A; 
            d_I_B = length_B; 
            d_I_C = length_C; 

            // I check if the total segments are what they should
            assert((segments_A + segments_B + segments_C) == d_total_segments);

            d_nsegments_A = segments_A; 
            d_nsegments_B = segments_B; 
            d_nsegments_C = segments_C; 

            d_carriers_per_segment = d_data_carriers_mode1*((int)pow(2.0,mode-1)); 
            d_noutput = d_total_segments*d_carriers_per_segment; 
            // delay of each carrier, in the order of the symbol (A, B, C)
            std::vector<int> delay(d_noutput);
            for (int g = 0; g < d_noutput; g++) {
                int segment = g / d_carriers_per_segment;
                int carrier = g % d_carriers_per_segment;
                int I = (segment < d_nsegments_A) ? d_I_A
                      : (segment < d_nsegments_A + d_nsegments_B) ? d_I_B : d_I_C;
                int mi = (5 * carrier) % d_data_carriers_mode1;
                delay[g] = I * (d_data_carriers_mode1 - 1 - mi);
            }
            // one class per distinct delay, carriers in ascending order
            std::vector<int> class_of(d_noutput, -1);
            for (int g = 0; g < d_noutput; g++) {
                int k = 0;
                while (k < (int)d_classes.size() && d_classes[k].delay != delay[g])
                    k++;
                if (k == (int)d_classes.size()) {
                    d_classes.push_back(delay_class());
                    d_classes[k].delay = delay[g];
                    d_classes[k].pos = 0;
                }
                d_classes[k].carriers.push_back(g);
            }
            for (size_t k = 0; k < d_classes.size(); k++)
                d_classes[k].rows.assign((size_t)d_classes[k].delay * d_classes[k].carriers.size(),
                                         gr_complex(0, 0));
        }

        /*
         * Our virtual destructor.
         */
        time_deinterleaver_impl::~time_deinterleaver_impl()
        {
            // the delay lines are vectors: nothing to free by hand
        }

        int
            time_deinterleaver_impl::work(int noutput_items,
                    gr_vector_const_void_star &input_items,
                    gr_vector_void_star &output_items)
            {
                const gr_complex *in = (const gr_complex *) input_items[0];
                gr_complex *out = (gr_complex *) output_items[0];

                // TODO CHECK the tag propagation policy for the frame 
                // beginnning. 

                for (int i=0; i<noutput_items; i++)
                {
                    const gr_complex *x = in + (size_t)i*d_noutput;
                    gr_complex *y = out + (size_t)i*d_noutput;
                    const size_t nclasses = d_classes.size();
                    for (size_t k = 0; k < nclasses; k++)
                    {
#if defined(__GNUC__)
                        // The rows were written 'delay' symbols ago, so on a
                        // CPU with a small cache (the 1 MB L2 and no L3 of a
                        // Raspberry Pi 4) they come from memory. Asking for
                        // the row of a class further on while this one is
                        // copied keeps several reads in flight. It is only a
                        // hint: the data and the order of the copies do not
                        // change.
                        if (k + TDI_PREFETCH_AHEAD < nclasses) {
                            const delay_class &pf = d_classes[k + TDI_PREFETCH_AHEAD];
                            if (pf.delay != 0) {
                                const char *p = reinterpret_cast<const char *>(
                                    pf.rows.data() + (size_t)pf.pos * pf.carriers.size());
                                const size_t bytes = pf.carriers.size() * sizeof(gr_complex);
                                for (size_t b = 0; b < bytes; b += 64)
                                    __builtin_prefetch(p + b, 1, 1);
                            }
                        }
#endif
                        delay_class &dc = d_classes[k];
                        const int n = dc.carriers.size();
                        const int *c = dc.carriers.data();
                        if (dc.delay == 0) {
                            for (int j = 0; j < n; j++)
                                y[c[j]] = x[c[j]];
                            continue;
                        }
                        // the row of this symbol holds what was written
                        // 'delay' symbols ago: output it, then store the input
                        gr_complex *row = dc.rows.data() + (size_t)dc.pos * n;
                        for (int j = 0; j < n; j++) {
                            y[c[j]] = row[j];
                            row[j] = x[c[j]];
                        }
                        if (++dc.pos == dc.delay)
                            dc.pos = 0;
                    }
                }
                // Tell runtime system how many output items we produced.
                return noutput_items;
            }

    } /* namespace isdbt */
} /* namespace gr */

