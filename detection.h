#ifndef DETECTION_H
#define DETECTION_H

#include "globals.h"

// A helper function for sorting, required by OS-CFAR
int compare_doubles(const void *a, const void *b);

// The 1D OS-CFAR detection function
void os_cfar_detection(double *range_profile, index_t length, index_t *detected_indices, int* target_count);

// --- ADDED ---
// Declaration for the 2D CFAR function, making it public.
void detect_targets_2d_cfar(const float matrix[LAGS][DOPPLERS], index_t detected_peaks[MAX_TARGETS][2], int* target_count);


#endif // DETECTION_H
