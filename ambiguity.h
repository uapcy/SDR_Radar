// ambiguity.h
#ifndef AMBIGUITY_H
#define AMBIGUITY_H

#include "globals.h"
int direct_path_lag_raw(int sdr_index);

/* Extended variant that also reports the normalized correlation peak value
 * (0..1) at the chosen lag. Used by the calibration quality gate. */
int direct_path_lag_raw_ex(int sdr_index, double *out_max_corr);

double get_effective_sample_rate(void);

// Calculates the 2D Range-Doppler map for a single SDR.
void calculate_range_doppler_map(int sdr_index, float out_matrix[LAGS][DOPPLERS]);

// Refines a Range-Doppler peak location to sub-bin precision using 1D parabolic interpolation.
void refine_rd_peak_subbin(const float matrix[LAGS][DOPPLERS],
                           int range_bin, int doppler_bin,
                           double *out_refined_range_bin,
                           double *out_refined_doppler_bin);

// Finds the velocity for a specific range bin by looking up the doppler peak in the 2D map.
void find_velocity_for_range_bin(int range_bin, int sdr_index, const float matrix[LAGS][DOPPLERS], double* out_velocity);

// Computes a windowed Fast Fourier Transform on I/Q data.
void compute_fft_windowed(short *xi, short *xq, int n, double *out_magnitude);

/* Diagnostic: compiled value of DIRECT_PATH_MASK_LAGS, exposed so
 * modules2DS2.c can print it. Defined in ambiguity3.c. */
extern const int g_direct_path_mask_lags_compiled;

#endif