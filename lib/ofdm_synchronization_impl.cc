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
#include "ofdm_synchronization_impl.h"
#include <cmath>

// The loops below replace VOLK calls and must give the same bits: each product
// rounded on its own before it is added, as VOLK did. GCC fuses a multiply and
// an add into one instruction by default on ARM (one rounding less), so it is
// turned off for these loops only.
#if defined(__GNUC__) && !defined(__clang__)
#define ISDBT_NO_FMA __attribute__((optimize("fp-contract=off")))
#define ISDBT_NO_FMA_BODY
#elif defined(__clang__)
#define ISDBT_NO_FMA
#define ISDBT_NO_FMA_BODY _Pragma("clang fp contract(off)")
#else
#define ISDBT_NO_FMA
#define ISDBT_NO_FMA_BODY
#endif

namespace {

// Linear interpolation between scattered pilots 12 carriers apart: carriers
// first+1 .. first+11 of each of 'count' intervals. w1 and w2 are the real
// weights of the two pilots (the real parts of the coefficient arrays; their
// imaginary parts are 0, so the complex product VOLK made is exactly these two
// real products).
ISDBT_NO_FMA
void interpolate_between_pilots(gr_complex *g, int first, int count,
                                const float *w1, const float *w2)
{
    ISDBT_NO_FMA_BODY
    for (int i = 0; i < count; i++, first += 12) {
        const float r0 = g[first].real(), i0 = g[first].imag();
        const float r1 = g[first + 12].real(), i1 = g[first + 12].imag();
        for (int j = 0; j < 11; j++) {
            const float a = w1[j], b = w2[j];
            g[first + 1 + j] = gr_complex(a * r0 + b * r1, a * i0 + b * i1);
        }
    }
}

// out = in / h, in one pass and in the order of the four VOLK calls it
// replaces: in * conj(h), |h|^2, 1 / |h|^2, the product by it.
ISDBT_NO_FMA
void equalize(gr_complex *out, const gr_complex *in, const gr_complex *h, int n)
{
    ISDBT_NO_FMA_BODY
    for (int k = 0; k < n; k++) {
        const float ar = in[k].real(), ai = in[k].imag();
        const float hr = h[k].real(), hi = h[k].imag();
        const float pr = ar * hr + ai * hi;
        const float pi = ai * hr - ar * hi;
        const float inv = 1.0f / (hr * hr + hi * hi);
        out[k] = gr_complex(pr * inv, pi * inv);
    }
}

// |z| of each point, as VOLK's generic kernel computes it and its SSE and
// AVX kernels give it: each square rounded on its own, their sum, then the
// correctly rounded square root. The NEON kernel of VOLK 2.0 (GNU Radio
// 3.8) takes two ~8-bit estimates instead, with no refinement step: the
// error, a few hundredths of the value at the peak of the CP metric, moves
// its maximum by up to 5 samples from one symbol to the next, and the
// tracking window then loses a CP that is there.
ISDBT_NO_FMA
void magnitude(float *out, const gr_complex *in, int n)
{
    ISDBT_NO_FMA_BODY
    for (int k = 0; k < n; k++) {
        const float re = in[k].real(), im = in[k].imag();
        out[k] = std::sqrt(re * re + im * im);
    }
}

} // namespace
#include <algorithm>
#include <complex>
#include <math.h>
#include <gnuradio/math.h>
#include <gnuradio/expj.h>
#include <stdio.h>
#include <volk/volk.h>
//for debugging 
#include <ctime>
#include <cstdlib>
#include <cstring>

namespace gr {
    namespace isdbt {

        const int ofdm_synchronization_impl::d_total_segments = 13;
        const int ofdm_synchronization_impl::d_carriers_per_segment_2k = 108;  

        // TMCC carriers positions for each transmission mode
        // Mode 1 (2K)
        const int ofdm_synchronization_impl::tmcc_carriers_size_2k = 13;
        const int ofdm_synchronization_impl::tmcc_carriers_2k[] = {
            70, 133, 233, 410, 476, 587, 697, 787, \
                947, 1033, 1165, 1289, 1319
        };
        // Mode 2 (4K)
        const int ofdm_synchronization_impl::tmcc_carriers_size_4k = 26;
        const int ofdm_synchronization_impl::tmcc_carriers_4k[] = {
            70, 133, 233, 410, 476, 587, 697, 787, \
                947, 1033, 1165, 1289, 1319, 1474, 1537, 1637,\
                1814, 1880, 1991, 2101,	2191, 2351, 2437, 2569,\
                2693, 2723
        };
        // Mode 3 (8K)
        const int ofdm_synchronization_impl::tmcc_carriers_size_8k = 52;
        const int ofdm_synchronization_impl::tmcc_carriers_8k[] = {
            70, 133, 233, 410, 476, 587, 697, 787, \
                947, 1033, 1165, 1289, 1319, 1474, 1537, 1637,\
                1814, 1880, 1991, 2101, 2191, 2351, 2437, 2569,\
                2693, 2723, 2878, 2941, 3041, 3218, 3284, 3395,\
                3505, 3595, 3755, 3841, 3973, 4097, 4127, 4282,\
                4345, 4445, 4622, 4688, 4799, 4909, 4999, 5159,\
                5245, 5377, 5501, 5531
        };


        ofdm_synchronization::sptr
            ofdm_synchronization::make(int mode, float cp_length, bool interpolate)
            {
                return gnuradio::get_initial_sptr
                    (new ofdm_synchronization_impl(mode, cp_length, interpolate));
            }

        /*
         * The private constructor
         */
        ofdm_synchronization_impl::ofdm_synchronization_impl(int mode, float cp_length, bool interpolate)
            : gr::block("ofdm_synchronization",
                    gr::io_signature::make(1, 1, sizeof(gr_complex)),
                    //gr::io_signature::make(1,1,sizeof(gr_complex)*pow(2.0,10+mode))),
                    gr::io_signature::make3(1, 4, \
                            sizeof(gr_complex)*(1+d_total_segments*d_carriers_per_segment_2k*((int)pow(2.0,mode-1))),\
                            sizeof(gr_complex)*(1+d_total_segments*d_carriers_per_segment_2k*((int)pow(2.0,mode-1))),\
                            sizeof(float))

              ),
              d_fft_calculator(gr::fft::fft_complex(pow(2.0,10+mode),true,1)), 
              d_inter(gr::filter::mmse_fir_interpolator_cc())
              {
                  // TODO why must fft_complex be initialized in the constructor declaration????

                  //d_fft_length = 1+d_total_segments*d_carriers_per_segment_2k*((int)pow(2.0,mode-1)); 
                  d_fft_length = pow(2.0,10+mode); 
                  d_cp_length = (int)round(cp_length*d_fft_length); 
                  d_active_carriers = (1+d_total_segments*d_carriers_per_segment_2k*pow(2.0,mode-1)); 

                  set_relative_rate(1.0 / (double) (d_cp_length + d_fft_length));

                  //TODO set this value automatically. 
                  float d_snr = 10.0; 
                  d_snr = pow(10, d_snr / 10.0);
                  d_rho = d_snr / (d_snr + 1.0);

                  d_initial_acquired = false; 
                  d_failed_acq = 0;
                  d_fail_samples = 0;
                  d_last_peak = 0;
                  d_detector_resets = 0;
                  d_last_resync_msg = 0;
                  d_resyncs = 0;

                  //VOLK alignment as recommended by GNU Radio's Manual. It has a similar effect 
                  //than set_output_multiple(), thus we will generally get multiples of this value
                  //as noutput_items. 
                  //const int alignment_multiple = volk_get_alignment() / sizeof(gr_complex);
                  //set_alignment(std::max(1, alignment_multiple));

                  d_align = volk_get_alignment();

                  d_gamma = (gr_complex *)volk_malloc((d_fft_length + d_cp_length)*sizeof(gr_complex), d_align);
                  d_phi = (float *)volk_malloc(sizeof(float)*d_fft_length, d_align);
                  d_lambda = (float *)volk_malloc(sizeof(float)*d_fft_length, d_align);
                  d_derot = (gr_complex *)volk_malloc((d_cp_length + d_fft_length)*sizeof(gr_complex), d_align);
                  d_phaseinc = 0; 
                  d_nextphaseinc = 0; 
                  d_nextpos = 0; 
                  d_phase = 0; 
                  d_conj = (gr_complex *)volk_malloc((2 * d_fft_length + d_cp_length)*sizeof(gr_complex), d_align);
                  d_norm = (float *)volk_malloc((2 * d_fft_length + d_cp_length)*sizeof(float), d_align);
                  d_corr = (gr_complex *)volk_malloc((2 * d_fft_length + d_cp_length)*sizeof(gr_complex), d_align);
                  peak_detect_init(0.3, 0.9);

                  d_postfft = (gr_complex *)volk_malloc(d_fft_length*sizeof(gr_complex), d_align);

                  //integer frequency correction part
                  d_zeros_on_left = int(ceil((d_fft_length-d_active_carriers)/2.0)); 
                  d_freq_offset_max = 10; 
                  d_freq_offset = 0;
                  d_freq_offset_agree_count = 0;
                  d_freq_offset_acq = false; 
                  tmcc_positions(d_fft_length); 
                  d_pilot_values = (gr_complex *)volk_malloc(d_active_carriers*sizeof(gr_complex), d_align);
                  d_known_phase_diff = (float *)volk_malloc(d_tmcc_carriers_size*sizeof(float), d_align);
                  generate_prbs();
                  // Obtain phase diff for all tmcc pilots
                  // TODO eliminate d_known_phase_diff
                  for (int i = 0; i < (d_tmcc_carriers_size - 1); i++)
                  {
                      d_known_phase_diff[i] = std::norm(d_pilot_values[d_tmcc_carriers[i + 1]] - d_pilot_values[d_tmcc_carriers[i]]);
                  }

                  d_sp_carriers_size = (d_active_carriers-1)/12; 
                  d_corr_sp = (float *)volk_malloc(4*sizeof(float), d_align); 

                  d_moved_cp = true; 
                  d_current_symbol = 0; 
                  d_symbol_acq = false; 
                  d_symbol_correct_count = 0;
                  d_coarse_freq = 0;

                  d_channel_gain = (gr_complex *)volk_malloc(d_active_carriers*sizeof(gr_complex), d_align); 
                  d_channel_gain_mag_sq = (float *)volk_malloc(d_active_carriers*sizeof(float), d_align);
                  d_ones = (float *)volk_malloc(d_active_carriers*sizeof(float),d_align);
                  for(int i=0; i<d_active_carriers; i++)
                  {
                      d_ones[i] = 1.0;
                  }
                  d_channel_gain_inv = (gr_complex *)volk_malloc(d_active_carriers*sizeof(gr_complex), d_align);

                  d_coeffs_linear_estimate_first = (gr_complex *)volk_malloc(sizeof(gr_complex)*11, d_align); 
                  d_aux_linear_estimate_first = (gr_complex *)volk_malloc(sizeof(gr_complex)*11, d_align); 
                  d_coeffs_linear_estimate_last = (gr_complex *)volk_malloc(sizeof(gr_complex)*11, d_align); 
                  d_aux_linear_estimate_last = (gr_complex *)volk_malloc(sizeof(gr_complex)*11, d_align); 
                  for (int i=1; i<12; i++){
                      d_coeffs_linear_estimate_first[i-1] = gr_complex(1.0-i/12.0,0.0);
                      d_coeffs_linear_estimate_last[i-1] = gr_complex(i/12.0,0.0);
                      d_weights_linear_estimate_first[i-1] = d_coeffs_linear_estimate_first[i-1].real();
                      d_weights_linear_estimate_last[i-1] = d_coeffs_linear_estimate_last[i-1].real();
                  }

                  d_previous_channel_gain = (gr_complex *)volk_malloc(d_active_carriers*sizeof(gr_complex), d_align); 
                  d_delta_channel_gains = (gr_complex *)volk_malloc(d_active_carriers*sizeof(gr_complex), d_align); 
                  // volk_malloc does not initialise: the first estimate_fine_synchro()
                  // after construction compared the first symbol with garbage (and a
                  // NaN there would stick in d_fine_freq). Start from zero.
                  memset(d_channel_gain, 0, d_active_carriers*sizeof(gr_complex));
                  memset(d_previous_channel_gain, 0, d_active_carriers*sizeof(gr_complex));
                  memset(d_delta_channel_gains, 0, d_active_carriers*sizeof(gr_complex));
                  memset(d_channel_gain_inv, 0, d_active_carriers*sizeof(gr_complex));
                  d_samp_inc = 1; 
                  d_est_delta = 0;
                  d_delta_aux = 0;
                  d_samp_phase = 0; 
                  //d_interpolated = new gr_complex[2*d_fft_length+d_cp_length]; 
                  d_interpolated = (gr_complex *)volk_malloc((d_fft_length+d_cp_length)*sizeof(gr_complex), d_align); 
                  d_interpolate = interpolate; 
                  d_cp_start_offset = -10; 

                  float loop_bw_freq = 3.14159/100; 
                  float loop_bw_timing = 3.14159/10000; 
                  float damping = sqrtf(2.0f)/2.0f; 
                  float denom = (1.0 + 2.0*damping*loop_bw_freq + loop_bw_freq*loop_bw_freq); 
                  d_beta_freq = (4*loop_bw_freq*loop_bw_freq)/denom; 
                  d_alpha_freq = (4*damping*loop_bw_freq)/denom; 
                  denom = (1.0 + 2.0*damping*loop_bw_timing + loop_bw_timing*loop_bw_timing); 
                  d_beta_timing = (4*loop_bw_timing*loop_bw_timing)/denom; 
                  d_alpha_timing = (4*damping*loop_bw_timing)/denom; 
                  d_freq_aux = 0; 
                  d_fine_freq = 0; 
                  d_total_freq_error = 0;

              }


        /*
         * Our virtual destructor.
         */
        ofdm_synchronization_impl::~ofdm_synchronization_impl()
        {
            volk_free(d_gamma);
            volk_free(d_phi);
            volk_free(d_lambda);
            volk_free(d_derot);
            volk_free(d_conj);
            volk_free(d_norm); 
            volk_free(d_corr);

            volk_free(d_postfft); 

            volk_free(d_pilot_values); 
            volk_free(d_known_phase_diff); 

            volk_free(d_corr_sp);

            volk_free(d_channel_gain); 
            volk_free(d_channel_gain_mag_sq);
            volk_free(d_ones);
            volk_free(d_channel_gain_inv);

            volk_free(d_coeffs_linear_estimate_first); 
            volk_free(d_aux_linear_estimate_first); 
            volk_free(d_coeffs_linear_estimate_last); 
            volk_free(d_aux_linear_estimate_last); 

            volk_free(d_previous_channel_gain); 
            volk_free(d_delta_channel_gains); 

            volk_free(d_interpolated); 

        }

        void
            ofdm_synchronization_impl::forecast (int noutput_items, gr_vector_int &ninput_items_required)
            {
                int ninputs = ninput_items_required.size ();
                // make sure we receive at least (symbol_length + fft_length)
                for (int i = 0; i < ninputs; i++)
                {
                    //ninput_items_required[i] = ( d_cp_length + d_fft_length ) * (noutput_items + 1) ;
                    ninput_items_required[i] = (int)ceil(( d_cp_length + d_fft_length ) * (noutput_items + 1) * d_samp_inc) + d_inter.ntaps() ;

                }

            }


        void
            ofdm_synchronization_impl::generate_prbs()
            {
                // Generate the prbs sequence for each active carrier

                // Init PRBS register with 1s (reg_prbs = 111111111111)
                unsigned int reg_prbs = (1 << 11) - 1;
                char aux; 
                for (int k = 0; k < (d_active_carriers); k++)
                {
                    aux = (char)(reg_prbs & 0x01); // Get the LSB of the register as a character
                    int new_bit = ((reg_prbs >> 2) ^ (reg_prbs >> 0)) & 0x01; // This is the bit we will add to the register as MSB
                    reg_prbs = (reg_prbs >> 1) | (new_bit << 10); // We movo all the register to the right and add the new_bit as MSB
                    d_pilot_values[k] = gr_complex((float)(4 * 2 * (0.5 - aux)) / 3, 0);
                }
                //printf("d_pilot_value[%i]: %f\n", d_active_carriers-1, d_pilot_values[d_active_carriers-1].real());
            }

        void
            ofdm_synchronization_impl::tmcc_positions(int fft)
            {
                /*
                 * Assign to variables tmcc_carriers and tmcc_carriers_size
                 * the corresponding values according to the transmission mode
                 */
                switch (fft)
                {
                    case 2048:
                        {
                            d_tmcc_carriers = tmcc_carriers_2k;
                            d_tmcc_carriers_size = tmcc_carriers_size_2k;
                        }
                        break;
                    case 4096:
                        {
                            d_tmcc_carriers = tmcc_carriers_4k;
                            d_tmcc_carriers_size = tmcc_carriers_size_4k;
                        }
                        break;
                    case 8192:
                        {
                            d_tmcc_carriers = tmcc_carriers_8k;
                            d_tmcc_carriers_size = tmcc_carriers_size_8k;
                        }
                        break;
                    default:
                        break;
                }
            }

        int ofdm_synchronization_impl::interpolate_input(const gr_complex * in, gr_complex * out){
            int ii = 0; // input index
            int oo = 0; // output index

            double s, f; 
            int incr; 
            while(oo < d_cp_length+d_fft_length) {
                out[oo++] = d_inter.interpolate(&in[ii], d_samp_phase);

                s = d_samp_phase + d_samp_inc;
                f = floor(s);
                incr = (int)f;
                d_samp_phase = s - f;
                ii += incr;
            }

            // return how many inputs we required to generate d_cp_length+d_fft_length outputs 
            return ii;
        }


        void ofdm_synchronization_impl::advance_freq_loop(float error){
            d_freq_aux = d_freq_aux + d_beta_freq*error; 
            d_fine_freq = d_fine_freq + d_freq_aux + d_alpha_freq*error; 
        }

        void ofdm_synchronization_impl::advance_delta_loop(float error){
            d_delta_aux = d_delta_aux + d_beta_timing*error; 
            d_est_delta = d_est_delta + d_delta_aux + d_alpha_timing*error; 
        }

        void
            ofdm_synchronization_impl::estimate_fine_synchro(gr_complex * current_channel, gr_complex * previous_channel)
            {

                gr_complex result_1st = gr_complex(0.0, 0.0);  
                volk_32fc_x2_conjugate_dot_prod_32fc(&result_1st, &current_channel[0], &previous_channel[0], floor(d_active_carriers/2.0));
                gr_complex result_2nd = gr_complex(0.0, 0.0);  
                int low = (int)floor(d_active_carriers/2.0); 
                volk_32fc_x2_conjugate_dot_prod_32fc(&result_2nd, &current_channel[low], &previous_channel[low], d_active_carriers-low);
                float delta_est_error = 1.0/(1.0+((float)d_cp_length)/d_fft_length)/(2.0*3.14159*d_active_carriers/2.0)*std::arg(result_2nd*std::conj(result_1st)) ; 
                float freq_est_error  = (std::arg(result_1st)+std::arg(result_2nd))/2.0/(1.0+(float)d_cp_length/d_fft_length); 

                // if for any reason the CP position changed, the signal error is wrong and should not be fed to the loop. 
                if( !d_moved_cp )
                {
                    advance_delta_loop(delta_est_error);
                    advance_freq_loop(freq_est_error);
                }

                // Sanity limits: the sampling clock error of real hardware is a few ppm and
                // the fine frequency stays within a couple of carriers. Values beyond that
                // come from tracking noise: restart the loop.
                if (std::abs(d_est_delta) > 2e-4)
                {
                    d_est_delta = 0;
                    d_delta_aux = 0;
                }
                if (std::abs(d_fine_freq) > 4*M_PI)
                {
                    d_fine_freq = 0;
                    d_freq_aux = 0;
                    d_freq_offset_acq = false;   // let the integer estimator take it
                }

                d_samp_inc = 1.0-d_est_delta; 

            }

        void ofdm_synchronization_impl::send_symbol_index_and_resync(int current_offset)
        {
            int diff = d_current_symbol-d_previous_symbol;
            // If there is any symbol lost no longer print stuff
            if ((diff != 1) && (diff !=-3)){
                //printf("previous_symbol: %i, \n current_symbol: %i\n", d_previous_symbol, d_current_symbol);
                //printf("d_corr_sp = {%f, %f, %f, %f}\n",d_corr_sp[0], d_corr_sp[1], d_corr_sp[2], d_corr_sp[3]); 
                
                // if a symbol skip was detected, we should signal it downstream
                const uint64_t offset = this->nitems_written(0)+current_offset; 
                pmt::pmt_t key = pmt::string_to_symbol("resync"); 
                pmt::pmt_t value = pmt::string_to_symbol("generated by sync and channel estimation"); 
                this->add_item_tag(0,offset,key,value); 

                d_symbol_correct_count = 0;
            }
            else
            {
                d_symbol_correct_count++;
            }

            // if nothing weird happens for 3 consecutive times, assume
            // the symbol was correctly acquired
            d_symbol_acq = (d_symbol_correct_count > 3);

            // signal downstream the relative symbol index found here. 
            const uint64_t offset = this->nitems_written(0)+current_offset; 
            pmt::pmt_t key = pmt::string_to_symbol("relative_symbol_index"); 
            pmt::pmt_t value = pmt::from_long(d_current_symbol); 
            this->add_item_tag(0,offset,key,value);

        }

        void 
            ofdm_synchronization_impl::linearly_estimate_channel_taps(int current_symbol, gr_complex * channel_gain)
            {
                // This method interpolates scattered measurements across one OFDM symbol
                // It does not use measurements from the previous OFDM symbols (does not use history)
                // as it may have encountered a phase change for the current phase only
                // TODO interpolation is too simple, a new method(s) should be implemented
                    
                // Current sp carrier
                int current_sp_carrier = 3*current_symbol; 
                // Next sp carrier
                int next_sp_carrier = 12 + 3*current_symbol; 
                // One loop instead of two VOLK calls of 11 carriers per interval
                // (~940 calls per symbol); same products, same sums.
                interpolate_between_pilots(channel_gain, current_sp_carrier, d_sp_carriers_size-1,
                                           d_weights_linear_estimate_first, d_weights_linear_estimate_last);
                current_sp_carrier += 12*(d_sp_carriers_size-1);
                next_sp_carrier += 12*(d_sp_carriers_size-1);
                /////////////////////////////////////////////////////////////
                //take care of extreme cases: first carriers and last carriers
                /////////////////////////////////////////////////////////////
                //I did not optimize this part since they're only a few carriers
                
                gr_complex tg_alpha; 
                if (current_symbol>0){
                    //we have not updated the gain on the first carriers
                    //we now do this with a very simple linear interpolator 
                    //TODO is this a good estimation??
                    current_sp_carrier = 3*current_symbol;
                    next_sp_carrier = 12+3*current_symbol;
                    tg_alpha = (channel_gain[next_sp_carrier] - channel_gain[current_sp_carrier]) / gr_complex(next_sp_carrier-current_sp_carrier, 0.0);
                    // Calculate interpolation for all intermediate values
                    for (int j = -current_sp_carrier; j < 0; j++)
                    {
                        channel_gain[current_sp_carrier+j] = channel_gain[current_sp_carrier] + tg_alpha * gr_complex(j, 0.0);
                    }
                }

                // now the other extreme case: the last carriers. 
                // we will use the last SP and the CP
                current_sp_carrier = 12*(d_sp_carriers_size-1)+3*current_symbol;
                next_sp_carrier = d_active_carriers-1;
                float delta_carriers =(float) next_sp_carrier-current_sp_carrier;
                for (int j = 1; j < delta_carriers; j++)
                {
                    channel_gain[current_sp_carrier+j] = channel_gain[current_sp_carrier]*gr_complex(1.0-j/delta_carriers,0.0) +  channel_gain[next_sp_carrier]*gr_complex(j/delta_carriers,0.0) ;
                }
            }

        void ofdm_synchronization_impl::calculate_channel_taps_sp(const gr_complex * in, int current_symbol, gr_complex * channel_gain)
        {
            // We first calculate the channel gain on the SP carriers.
            // We get each sp carrier position. We now know which is the current symbol (0, 1, 2 or 3)
            for (int current_sp_carrier = 3*current_symbol; current_sp_carrier<d_active_carriers-1; current_sp_carrier+=12)
            {
                // The pilots are real (+-4/3): dividing each part by the pilot gives
                // the same bits as the complex division, without its libgcc call.
                const float p = d_pilot_values[current_sp_carrier].real();
                channel_gain[current_sp_carrier] = gr_complex(in[current_sp_carrier].real() / p,
                                                              in[current_sp_carrier].imag() / p);
            }
            //we then calculate the gain on the CP
            const float p_cp = d_pilot_values[d_active_carriers-1].real();
            channel_gain[d_active_carriers-1] = gr_complex(in[d_active_carriers-1].real() / p_cp,
                                                           in[d_active_carriers-1].imag() / p_cp);
       }


        int 
            ofdm_synchronization_impl::estimate_symbol_index(const gr_complex * in)
            {
                /*************************************************************/
                // Find out the OFDM symbol index (value 0 to 3) sent
                // in current block by correlating scattered symbols with
                // current block - result is (symbol index % 4)
                /*************************************************************/
                float max = 0, second_max = 0;
                gr_complex sum = 0;
                int current_symbol = 0;

                int current_sp_carrier; // The current sp carrier
                // sym_count (Symbol count) can take values 0 to 3, according to the positions of the scattered pilots
                for (int sym_count = 0; sym_count < 4; sym_count++)
                {
                    sum = 0;
                    //The position of the next and current sp carrier based on the value of sym_count
                    // For every scattered pilot but the last one...
                    for (int next_sp_carrier=12+3*sym_count; next_sp_carrier < d_active_carriers-1; next_sp_carrier+=12)
                    {
                        current_sp_carrier = next_sp_carrier-12;
                        if (d_pilot_values[next_sp_carrier]==d_pilot_values[current_sp_carrier])
                        {
                            // If the phase difference between in[next_sp_carrier] and in[current_sp_carrier] is zero,
                            // is because we expect both to be always in phase
                            sum += in[next_sp_carrier]*conj(in[current_sp_carrier]);
                        }
                        else
                        {
                            // If the phase difference between in[next_sp_carrier] and in[current_sp_carrier] is not zero,
                            // is because we expect both to be always out of phase (180 degrees)
                            sum -= in[next_sp_carrier]*conj(in[current_sp_carrier]);
                        }

                        //sum += d_pilot_values[next_sp_carrier]*d_pilot_values[current_sp_carrier]*in[next_sp_carrier]*conj(in[current_sp_carrier]);
                    }
                    d_corr_sp[sym_count] = abs(sum); 
                    if (abs(sum)>max)
                    {
                        second_max = max;
                        // When sum is maximum is because the current symbol is of type sym_count (0, 1, 2 or 3)
                        max = abs(sum);
                        current_symbol = sym_count;
                    }
                }
                return current_symbol; 
            }

        int
            ofdm_synchronization_impl::estimate_integer_freq_offset(const gr_complex * in)
            {
                // Look for maximum correlation for tmccs
                // in order to obtain postFFT integer frequency correction
                //
                // TODO use the channel taps in the correlation??

                float max = 0;
                gr_complex sum = 0;
                int start = 0;

                // for d_zeros_on_left +/- d_freq_offset_max...
                for (int i = d_zeros_on_left - d_freq_offset_max; i < d_zeros_on_left + d_freq_offset_max; i++)
                {
                    sum = 0;
                    for (int j = 0; j < (d_tmcc_carriers_size - 1); j++)
                    {

                        if (d_known_phase_diff[j] == 0)
                        {
                            // If the phase difference between tmcc_carriers[j+1] and tmcc_carriers[j] is zero, 
                            // is because we expect both to be always in phase
                            sum += in[i + d_tmcc_carriers[j + 1]]*conj(in[i + d_tmcc_carriers[j]]);
                        }
                        else
                        {
                            // If the phase difference between tmcc_carriers[j+1] and tmcc_carriers[j] is not zero, 
                            // is because we expect both to be always out of phase (180 degrees)
                            sum -= in[i + d_tmcc_carriers[j + 1]]*conj(in[i + d_tmcc_carriers[j]]);
                        }
                    }
                    if (abs(sum) > max)
                    {
                        // When sum is maximum is because in 'i' we have the first active carrier
                        max = abs(sum);
                        start = i;
                    }
                }

                // Count how many times it has consistently pointed to a new frequency offset. 
                // I will call this function only when I've this is less than a certain threshold
                // In 1-seg or 2k-mode, correlation sometimes fails. 
                int new_freq_offset = start-d_zeros_on_left; 

                if (new_freq_offset==0)
                {
                    d_freq_offset_agree_count++; 
                }
                else
                {
                    d_freq_offset_agree_count = 0; 
                }
               
                // If I got 0 integer offset several consecutive 
                // times I assume it's been acquired. 
                d_freq_offset_acq = (d_freq_offset_agree_count > 3);
                
                // We get the integer frequency offset
                return  new_freq_offset;

            }


        void
            ofdm_synchronization_impl::calculate_fft(gr_complex * out)
            {
                // I assume the input data has already been copied into the calculator's buffer
                //memcpy(d_fft_calculator.get_inbuf(), in, sizeof(gr_complex)*d_fft_length); 
                //calculate the FFT
                d_fft_calculator.execute(); 

                // I have to perform an fftshift
                // Only the carriers read afterwards are copied: the active ones,
                // shifted by up to d_freq_offset_max either way (the integer
                // frequency estimator and d_integer_freq_derotated). out[k] is
                // still outbuf[(k + len) % fft]: the same values, about 2/3 of
                // the copy in mode 3.
                const gr_complex * fft_out = d_fft_calculator.get_outbuf();
                const int len = (int)(ceil(d_fft_length/2.0)); 
                const int first = std::max(0, d_zeros_on_left - d_freq_offset_max);
                const int last = std::min(d_fft_length, d_zeros_on_left + d_freq_offset_max + d_active_carriers);
                const int split = d_fft_length - len;   // out[split] = outbuf[0]
                if (first < std::min(last, split))
                    memcpy(&out[first], &fft_out[first + len], sizeof(gr_complex)*(std::min(last, split) - first));
                if (std::max(first, split) < last)
                    memcpy(&out[std::max(first, split)], &fft_out[std::max(first, split) - split], sizeof(gr_complex)*(last - std::max(first, split)));

            }

        void
            ofdm_synchronization_impl::peak_detect_init(float threshold_factor_rise, float alpha)
            {
                d_avg_alpha = alpha;
                d_threshold_factor_rise = threshold_factor_rise;
                // d_avg = 0;
                d_avg_max = - (float)INFINITY;
                d_avg_min =   (float)INFINITY;
            }

        void
            ofdm_synchronization_impl::send_sync_start()
            {
                const uint64_t offset = this->nitems_written(0);
                pmt::pmt_t key = pmt::string_to_symbol("sync_start");
                pmt::pmt_t value = pmt::from_long(1);
                this->add_item_tag(0, offset, key, value);
            }



        bool
            ofdm_synchronization_impl::peak_detect_process(const float * datain, const int datain_length, int * peak_pos)
            {
                //#if VOLK_GT_122
                uint16_t peak_index = 0;
                uint32_t d_datain_length = (uint32_t)datain_length;
                //#else
                //unsigned int peak_index = 0;
                //int d_datain_length = datain_length;
                //#endif
                bool success = true;

                volk_32f_index_max_16u(&peak_index, &datain[0], d_datain_length); 

                if (datain_length>=d_fft_length){
                    float min = datain[(peak_index + d_fft_length/2) % d_fft_length];
                    if(d_avg_min==(float)INFINITY){
                        d_avg_min = min;
                    }
                    else 
                    {
                        d_avg_min = d_avg_alpha*min + (1-d_avg_alpha)*d_avg_min;
                    }

                }

                if (d_avg_max==-(float)INFINITY)
                {
                    // I initialize the d_avg with the first value. 
                    d_avg_max = datain[peak_index];
                }
                else if ( datain[ peak_index ] > d_avg_max - d_threshold_factor_rise*(d_avg_max-d_avg_min) ) 
                {
                    d_avg_max = d_avg_alpha * datain[ peak_index ] + (1 - d_avg_alpha) * d_avg_max;
                }
                else
                {
                    success = false; 
                    //printf("OFDM_SYNCHRO: peak under/over average! peak %f, avg_max %f, avg_min %f\n", datain[ peak_index ], d_avg_max, d_avg_min); 
                }

                //We now check whether the peak is in the border of the search interval. This would mean that 
                //the search interval is not correct, and it should be re-set. This happens for instance when the 
                //hardware dropped some samples. 
                //Our definition of "border of the search interval" depends if the search interval is "big" or not. 
                if ( datain_length < d_fft_length )
                {
                    if ( ( peak_index == 0 ) || ( peak_index == datain_length-1 ) )
                    {
                        success = false; 
                        //printf("OFDM_SYNCHRO: peak at border! peak %f, avg_max %f, avg_min %f, peak_index: %i\n", datain[ peak_index ], d_avg_max, d_avg_min, peak_index); 
                    }
                }
                else
                {
                    if ( ( peak_index < 5 ) || ( peak_index > datain_length-5 ) )
                    {
                        success = false; 
                        //printf("OFDM_SYNCHRO: peak at border! peak %f, avg_max %f, avg_min %f, peak_index: %i\n", datain[ peak_index ], d_avg_max, d_avg_min, peak_index); 
                    }
                }

                d_last_peak = datain[peak_index];
                *peak_pos = peak_index;
                return (success);
            }


        bool
            ofdm_synchronization_impl::ml_sync(const gr_complex * in, int lookup_start, int lookup_stop, int * cp_pos, float * peak_epsilon)
            {

                assert(lookup_start >= lookup_stop);
                assert(lookup_stop >= (d_cp_length + d_fft_length - 1));

                int low, size;

                // Calculate norm
                low = lookup_stop - (d_cp_length + d_fft_length - 1);
                size = lookup_start - low + 1;
                if (lookup_start - lookup_stop <= 64)
                {
                    // Tracking: the sums below read d_norm only in two windows,
                    // [lookup_stop-cp+1, lookup_start-1] and the same one fft
                    // earlier, about 1/8 of [low, lookup_start] in mode 3.
                    // Both calls start at low + a multiple of 16 points (the
                    // first window starts at low + fft, the second at low), so
                    // VOLK sees the same alignment and picks the same kernel as
                    // for the whole range; the first one ends where the whole
                    // range ends (same tail), the second one covers whole
                    // blocks of 16 (no tail, as in the middle of the whole
                    // range). Every value read is the one the whole call gives.
                    const int w1 = low + d_fft_length;   // = lookup_stop - cp + 1
                    volk_32fc_magnitude_squared_32f(&d_norm[w1], &in[w1], lookup_start - w1 + 1);
                    const int n2 = ((lookup_start - d_fft_length - low) + 15) / 16 * 16;
                    volk_32fc_magnitude_squared_32f(&d_norm[low], &in[low], n2);
                }
                else
                {
                    volk_32fc_magnitude_squared_32f(&d_norm[low], &in[low], size);
                }

                // Calculate gamma on each point
                //TODO check these boundaries!!!!!!!
                low = lookup_stop - (d_cp_length - 1);
                //low = lookup_stop - d_cp_length - 1;
                //size = lookup_start - (lookup_stop - d_cp_length - 1) + 1;
                size = lookup_start - low + 1;
                volk_32fc_x2_multiply_conjugate_32fc(&d_corr[low - d_fft_length], &in[low], &in[low - d_fft_length], size);

                // Calculate time delay and frequency correction
                float sum_aux = 0;
                if (lookup_start - lookup_stop <= 64)
                {
                    // small (tracking) window: direct sums
                    for (int i = lookup_start - 1; i >= lookup_stop; i--)
                    {
                        int k = i - lookup_stop;
                        //TODO no accumulator for complexes in VOLK for the moment (exists since April 2021, change lines when widespread).    
                        volk_32fc_32f_dot_prod_32fc(&d_gamma[k], &d_corr[i-d_cp_length+1-d_fft_length], d_ones, d_cp_length);
                        //volk_32fc_accumulator_s32fc(&d_gamma[k], &d_corr[i-d_cp_length+1-d_fft_length], d_cp_length);
                        volk_32f_accumulator_s32f(&d_phi[k], &d_norm[i-d_cp_length+1], d_cp_length);
                        volk_32f_accumulator_s32f(&sum_aux, &d_norm[i-d_cp_length+1-d_fft_length], d_cp_length);
                        d_phi[k] += sum_aux;
                    }
                }
                else
                {
                    // Full search: the same sums as running (sliding-window) sums, O(fft)
                    // instead of O(fft*cp). The direct version costs about 4x real time
                    // in mode 3; with a real receiver the source then drops samples, every
                    // search window has gaps and the receiver never re-acquires
                    // (seen live after the RF was switched off and on).
                    const int cp = d_cp_length, N = d_fft_length;
                    int i = lookup_stop;
                    std::complex<double> g(0.0, 0.0);
                    double pa = 0.0, pb = 0.0;
                    for (int j = 0; j < cp; j++)
                    {
                        g  += std::complex<double>(d_corr[i - cp + 1 - N + j]);
                        pa += d_norm[i - cp + 1 + j];
                        pb += d_norm[i - cp + 1 - N + j];
                    }
                    for (;;)
                    {
                        int k = i - lookup_stop;
                        d_gamma[k] = gr_complex((float)g.real(), (float)g.imag());
                        d_phi[k] = (float)(pa + pb);
                        if (++i > lookup_start - 1)
                            break;
                        // slide by one: add the new last element, drop the old first one
                        g  += std::complex<double>(d_corr[i - N]) - std::complex<double>(d_corr[i - cp - N]);
                        pa += (double)d_norm[i] - (double)d_norm[i - cp];
                        pb += (double)d_norm[i - N] - (double)d_norm[i - cp - N];
                    }
                }

                // Init lambda with gamma
                low = 0;
                size = lookup_start - lookup_stop;
                magnitude(&d_lambda[low], &d_gamma[low], size);

                // Calculate lambda
                low = 0;
                size = lookup_start - lookup_stop;
                volk_32f_s32f_multiply_32f(&d_phi[low], &d_phi[low], d_rho / 2.0, size);
                volk_32f_x2_subtract_32f(&d_lambda[low], &d_lambda[low], &d_phi[low], size);

                int peak = 0;
                bool found_peak = true; 

                // Find peaks of lambda
                // We have found an end of symbol at peak_pos[0] + CP + FFT
                if ((found_peak = peak_detect_process(&d_lambda[0], (lookup_start - lookup_stop), &peak)))
                {
                    *cp_pos = peak + lookup_stop;

                    // Calculate frequency correction
                    *peak_epsilon = fast_atan2f(d_gamma[peak]);
                }
                return (found_peak);
            }

        // Derotates the signal 
        void 
            ofdm_synchronization_impl::derotate(const gr_complex * in, gr_complex * out)
            {
                double sensitivity = (double)(-1) / (double)d_fft_length;
                //d_phaseinc = sensitivity * d_peak_epsilon;
                d_phaseinc = sensitivity * d_total_freq_error;

                gr_complex phase_increment = gr_complex(std::cos(d_phaseinc), std::sin(d_phaseinc)); 
                gr_complex phase_current = gr_complex(std::cos(d_phase), std::sin(d_phase)); 

                volk_32fc_s32fc_x2_rotator_32fc(&out[0], &in[0], phase_increment, &phase_current, d_fft_length) ; 
                d_phase = std::arg(phase_current); 
                d_phase = fmod(d_phase + d_phaseinc*d_cp_length, (float)2*M_PI);
           }


        int
            ofdm_synchronization_impl::general_work (int noutput_items,
                    gr_vector_int &ninput_items,
                    gr_vector_const_void_star &input_items,
                    gr_vector_void_star &output_items)
            {
                const gr_complex *in = (const gr_complex *) input_items[0];
                gr_complex *out = (gr_complex *) output_items[0];

                bool ch_output_connected = output_items.size()>=2; 
                bool freq_error_output_connected = output_items.size()>=3; 
                bool samp_error_output_connected = output_items.size()>=4; 

                gr_complex *out_channel_gain;
                float *out_freq_error;
                float *out_samp_error;
                if (ch_output_connected)
                    out_channel_gain = (gr_complex *)output_items[1]; 
                if (freq_error_output_connected)
                    out_freq_error = (float *)output_items[2]; 
                if (samp_error_output_connected)
                    out_samp_error = (float *)output_items[3]; 

                d_consumed = 0;
                d_out = 0;

                // The range in which the CP is searched, relative to the start of the
                // current symbol's input (the full search covers all of it).
                const int win_hi = 2 * d_fft_length + d_cp_length - 1;
                const int win_lo = d_cp_length + d_fft_length - 1;
                // How far from its ends the tracked CP position is kept (twice the
                // larger tracking window), and how many more samples than usual one
                // call may consume to keep it there: the forecast leaves at least a
                // CP of input beyond what the last symbol reads.
                const int cp_margin = 32;
                int extra_budget = d_cp_length / 2;

                for (int i = 0; i < noutput_items ; i++) 
                {
                    int required_for_interpolation = d_cp_length + d_fft_length; 

                    if (!d_initial_acquired)
                    {
                        // If we are here it means that we have no idea where the CP may be. We thus 
                        // search it thoroughly. We also perform a coarse frequency estimation. 
                        d_initial_acquired = ml_sync(&in[d_consumed], 2 * d_fft_length + d_cp_length - 1, d_fft_length + d_cp_length - 1, &d_cp_start, &d_coarse_freq);
                        d_cp_found = d_initial_acquired; 
                        //the interpolation should be restarted too (not the correcting factor, 
                        //which should not have changed, only the phase of the interpolator)
                        d_samp_phase = 0; 
                        //d_samp_inc = 1.0; 
                        //d_est_delta = 0; 
                        
                        //CP position may have changed
                        d_moved_cp = true; 
                        
                        // I also have not the least idea of how many samples we dropped, and thus
                        // in which symbol we are. 
                        d_symbol_acq = false;

                        // TODO is necessary to re-calculate the integer frequency?
                        d_freq_offset_acq = false;

                        // A full search re-estimates the coarse frequency, so start the
                        // integer and fine frequency estimates again. Without this they keep
                        // integrating noise while there is no signal (seen in tests: integer
                        // offset of -1887 carriers after a few seconds without RF) and the
                        // receiver never locks when the signal comes back.
                        d_freq_offset = 0;
                        d_freq_offset_agree_count = 0;
                        d_fine_freq = 0;
                        d_freq_aux = 0;

                    }
                    else
                    {
                        //If we are here it means that in the previous iteration we found the CP. We
                        //now thus only search near it. In fact, we use this only to check whether the 
                        //CP is still present (it may well happen that the USRP drops samples in which
                        //case the peak in the correlation is not present). We thus do not use the corresponding
                        //estimates of frequency and CP position. 
                        int cp_start_temp; 
                        float coarse_freq_temp; 
                        // The search window must stay inside the buffers sized for the full
                        // search (d_norm/d_corr hold 2*fft+cp samples). Without the upper limit,
                        // tracking noise lets d_cp_start creep up by up to 16 per symbol and
                        // ml_sync() writes past d_norm (heap corruption, random crashes when
                        // there is no signal).
                        if (d_cp_start > win_hi) d_cp_start = win_hi;
                        if (d_cp_start < win_lo) d_cp_start = win_lo;
                        d_cp_found = ml_sync(&in[d_consumed], std::min(d_cp_start + 8, win_hi), std::max(d_cp_start - 8, win_lo), &cp_start_temp, &coarse_freq_temp);
                        //d_cp_start = cp_start_temp; 
                        //d_coarse_freq = coarse_freq_temp; 

                        if ( !d_cp_found )
                        {
                            // We may have not found the CP because the smaller search range was too small (rare, but possible, in 
                            // particular when sampling time error are present). We thus re-try with a bigger search range and 
                            // update d_cp_start. 
                            d_cp_found = ml_sync(&in[d_consumed], std::min(d_cp_start + 16, win_hi), std::max(d_cp_start - 16, win_lo), \
                                    &d_cp_start, &coarse_freq_temp);
                            
                            //Since I'm moving the position, the interpolator's phase should be restarted too
                            d_samp_phase = 0; 
                            
                            //indicate that the CP may have moved position
                            d_moved_cp = true;
                        }

                    }

                    if ( d_cp_found )
                    {
                        d_failed_acq = 0;
                        d_fail_samples = 0;
                        // safe-margin. Using a too adjusted CP position may result in taking samples from the NEXT ofdm 
                        // symbol. It is better to stay on the safe-side (plus, 10 samples is nothing in this context). 
                        d_cp_start_offset = -10;  

                        /*
                           int low = d_consumed + d_cp_start + d_cp_start_offset - d_fft_length + 1 ;
                           derotate(&in[low], &d_prefft_synched[0]);
                           */

                        int low = d_cp_start + d_cp_start_offset - d_fft_length + 1 ;
                       
                        if (d_interpolate) {
                            // I interpolate the signal with the estimated sampling clock error. 
                            // The filter used as interpolator has non-causal output (why is beyond my understading). This -3
                            // solves this issue. TODO why does this happen? better solution?
                            required_for_interpolation = interpolate_input(&in[d_consumed+low-3], &d_interpolated[0]);
                            
                            // I derotate the signal with the estimated frequency error. 
                            derotate(d_interpolated, d_fft_calculator.get_inbuf());
                        }
                        else 
                        {
                            derotate(&in[d_consumed+low], d_fft_calculator.get_inbuf());
                        }

                        // I (naturally) calculate the FFT. 
                        calculate_fft(d_postfft);

                        // Calculate the integer frequency error (only when not already acquired)
                        int current_freq_offset = 0;
                        if (!d_freq_offset_acq)
                        {
                            current_freq_offset = estimate_integer_freq_offset(d_postfft);
                        }
                        // Since I'm compensating it in the derotator I have to add it
                        d_freq_offset += current_freq_offset;
                        // A real offset is within the estimator range; anything beyond is noise.
                        if (std::abs(d_freq_offset) > d_freq_offset_max)
                        {
                            d_freq_offset = 0;
                            d_freq_offset_agree_count = 0;
                            d_freq_offset_acq = false;
                        }

                        // correct the integer frequency offset (point to the shifted position)
                        d_integer_freq_derotated = &d_postfft[0] + current_freq_offset + d_zeros_on_left; 

                        //Estimate the current symbol index. 
                        //Only re-estimate it when the symbol was not acquired. 
                        d_previous_symbol = d_current_symbol; 
                        if (d_symbol_acq)
                        {
                            d_current_symbol = (d_current_symbol + 1) % 4;
                        }
                        else
                        {
                            d_current_symbol = estimate_symbol_index(d_integer_freq_derotated);
                        }
                        send_symbol_index_and_resync(i); 

                        // I keep the last symbol for fine-synchro. 
                        gr_complex * aux = d_previous_channel_gain; 
                        d_previous_channel_gain = d_channel_gain; 
                        d_channel_gain = aux; 

                        //I calculate the channel taps at the SPs...
                        calculate_channel_taps_sp(d_integer_freq_derotated, d_current_symbol, d_channel_gain);
                        
                        // and interpolate in the rest of the carriers. 
                        linearly_estimate_channel_taps(d_current_symbol, d_channel_gain);

                        // Equalization is applied. 
    
                        //I now perform a rather indirect complex division with VOLK (plus, I tried to minimize
                        // the usage of auxilary variables) 
                        // TODO a new VOLK kernel that makes complex division? Already implemented. 
                        // However, I'll use what follows instead for compatibility reasons. Uncomment the next line instead
                        // when its usage is widespread. 
                        //volk_32fc_x2_divide_32fc(&out[i*d_active_carriers], d_integer_freq_derotated, d_channel_gain, d_active_carriers);
                        
                        // The four VOLK passes that were here (in * conj(h), |h|^2,
                        // 1/|h|^2, the product) now in one pass over the carriers.
                        equalize(&out[i*d_active_carriers], d_integer_freq_derotated, d_channel_gain, d_active_carriers);
                        // Using what follows instead, is actually slower (seems that taking powers is worse than simply dividing).
                        //volk_32fc_s32f_power_32fc(d_channel_gain_inv, d_channel_gain, -1.0, d_active_carriers);
                        //volk_32fc_x2_multiply_32fc(&out[i*d_active_carriers], d_integer_freq_derotated, d_channel_gain_inv, d_active_carriers);

                        if (ch_output_connected){
                            // the channel taps output is connected
                            memcpy(&out_channel_gain[i*d_active_carriers], d_channel_gain, d_active_carriers*sizeof(gr_complex));
                        }

                        if(freq_error_output_connected)
                        {
                            out_freq_error[i] = d_total_freq_error/(2*3.14159); 
                        }
                        if(samp_error_output_connected)
                        {
                            out_samp_error[i] = d_est_delta; 
                        }

                        // This is the value used for derotation. Attention should be payed, since 
                        // it includes coarse frequency, fine frequency AND integer frequency offset. 
                        d_total_freq_error = d_fine_freq + d_coarse_freq + 3.14159265359*2*d_freq_offset; 

                        // I update the fine timing and frequency estimations. 
                        estimate_fine_synchro(d_channel_gain, d_previous_channel_gain); 

                        d_out += 1; 

                    }
                    else
                    {
                        // If we are here it means that we could not find the CP in the current observation period. 
                        // Signal it downstream, consume some samples, exit and hope for the best in the next call to work. 
                        
                        // Send sync_start downstream
                        send_sync_start();
                        d_initial_acquired = false;

                        // Restart with a half number so that we'll not endup with the same situation (in the case when 
                        // the CP was in a weird position, like too near the border). 
                        // This will prevent peak_detect to not detect anything
                        int skip = (d_cp_length+d_fft_length)/2;

                        // Recovery: the full CP search costs far more than real time, so after a
                        // sync loss the block falls behind, the hardware drops samples and the
                        // search keeps failing on the gaps (seen live: it never recovered).
                        // After a few failures, jump to the newest input so that the next search
                        // works on contiguous samples. (The peak detector is NOT reset: its
                        // averages keep it from locking on noise.)
                        if (++d_failed_acq >= 4)
                        {
                            int keep = (int)ceil((d_cp_length + d_fft_length) * 2 * d_samp_inc) + d_inter.ntaps();
                            int avail = ninput_items[0] - d_consumed - keep;
                            if (avail > skip)
                                skip = avail;
                            d_failed_acq = 0;
                            d_resyncs++;
                            // If the search has failed for about one second of signal, the
                            // peak detector averages are probably stuck (they only move on a
                            // success, so a level jump can leave the threshold above every
                            // real peak; seen live after the RF came back). Start them again.
                            bool reset_detector = d_fail_samples > 1000L * (d_cp_length + d_fft_length);
                            float old_max = d_avg_max, old_min = d_avg_min;
                            if (reset_detector)
                            {
                                peak_detect_init(0.3, 0.9);
                                d_fail_samples = 0;
                                d_detector_resets++;
                            }
                            // Definite loss: restart the sampling clock loop as well.
                            d_est_delta = 0;
                            d_delta_aux = 0;
                            d_samp_inc = 1;
                            double now = (double)std::time(nullptr);
                            if (reset_detector || now - d_last_resync_msg > 1.0 || d_resyncs == 1)
                            {
                                fprintf(stderr, "OFDM_SYNCHRO: sync lost, re-acquiring (skipped %d samples, %ld times;"
                                        " peak %.3g avg_max %.3g avg_min %.3g%s, detector resets %ld)\n",
                                        skip, d_resyncs, d_last_peak, old_max, old_min,
                                        reset_detector ? " -> detector reset" : "", d_detector_resets);
                                d_last_resync_msg = now;
                            }
                        }
                        d_consumed += skip;
                        d_fail_samples += skip;
                        consume_each(d_consumed);
                        // Tell runtime system how many output items we produced.
                        // bye!
                        return (d_out);
                    }
                    d_consumed += required_for_interpolation;

                    int delta_pos = required_for_interpolation - (d_fft_length+d_cp_length);
                    d_moved_cp = (delta_pos!=0);

                    // Without interpolation the CP drifts through the input at the rate of
                    // the clock difference between transmitter and receiver (~1 sample per
                    // second at 0.1 ppm), and the tracking above follows it 8 samples at a
                    // time. Left alone, d_cp_start reaches an end of the search range within
                    // hours; both windows are then clamped there, miss the CP, and a good
                    // signal is lost (full search, resync). Move the start of the next symbol
                    // instead: consuming 'shift' more samples puts the same input sample at
                    // d_cp_start - shift, so every later search and FFT reads the samples it
                    // would have read, from a position away from the ends.
                    int shift = 0;
                    if (d_cp_start < win_lo + cp_margin)
                        shift = d_cp_start - (win_lo + cp_margin);
                    else if (d_cp_start > win_hi - cp_margin)
                        shift = std::min(d_cp_start - (win_hi - cp_margin), extra_budget);
                    if (shift > 0)
                        extra_budget -= shift;
                    d_consumed += shift;
                    d_cp_start -= shift;
               }

                // Tell runtime system how many input items we consumed on
                // each input stream.
                consume_each(d_consumed);

               // Tell runtime system how many output items we produced.
                return (d_out);

            }

    } /* namespace isdbt */
} /* namespace gr */

