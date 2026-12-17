#ifndef MUSIC_ALGORITHM_H
#define MUSIC_ALGORITHM_H

#include <stdbool.h> // For the 'bool' type
#include "globals.h"

// FIX: Include the GSL header that fully defines gsl_matrix_complex.
#include <gsl/gsl_matrix.h>

// Forward-declare project-specific structs if needed, but not library types.
struct Config;
struct TargetPosition;

// --- Function Prototypes ---

void precompute_steering_vectors(void);
void precompute_steering_vectors_for_freq(double freq_hz);
void precompute_steering_vectors_per_element(void);

// FIX: Use the correct typedef 'gsl_matrix_complex' from the GSL header.
bool check_matrix_conditioning(const gsl_matrix_complex *R);

void music_algorithm(short xi_in[MAX_DEVICES * 2][MAX_SAMPLES],
                     short xq_in[MAX_DEVICES * 2][MAX_SAMPLES],
                     int n,
                     double *azimuth_spectrum,
                     double *elevation_spectrum);

#endif // MUSIC_ALGORITHM_H