// cuda_accel.h
#ifndef CUDA_ACCEL_H
#define CUDA_ACCEL_H

#include <stdbool.h>
#include "globals.h"

#ifdef __cplusplus
extern "C" {
#endif

bool cuda_accel_init(void);
void cuda_accel_shutdown(void);
bool cuda_accel_is_available(void);

/* Batched Range-Doppler FFT across all LAGS for a single SDR.
 * Returns true if computed on GPU; false if caller should use CPU FFTW fallback. */
bool cuda_accel_range_doppler_ffts(int lag_count,
                                   int doppler_len,
                                   int integration_len,
                                   int doppler_center,
                                   int notch_half_bins,
                                   const double *window,
                                   double norm_factor,
                                   const short *xi_A,
                                   const short *xq_A,
                                   const float *clean_xi_B,
                                   const float *clean_xq_B,
                                   float out_matrix[LAGS][DOPPLERS]);

/* Evaluates 360x90 MUSIC pseudospectrum on GPU.
 * Returns true if computed on GPU; false if caller should use CPU fallback. */
bool cuda_accel_music_spectrum(int num_ant,
                               unsigned int noise_start,
                               int resolution,
                               const double steering_sv[360][90][MAX_DEVICES * 2][2],
                               const double *evec_re,
                               const double *evec_im,
                               double *azimuth_spectrum,
                               double *elevation_spectrum);

#ifdef __cplusplus
}
#endif

#endif // CUDA_ACCEL_H