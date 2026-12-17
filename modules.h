#ifndef MODULES_H
#define MODULES_H

#include "globals.h"

unsigned __stdcall run_module_3(void *arg);
unsigned __stdcall run_module_1(void *arg);
unsigned __stdcall run_module_2(void *arg);

int trilaterate_bistatic(const double R_bistatic[3],
                         const double az_hint_deg[3],
                         double music_elevation_deg,
                         double *out_lat, double *out_lon, double *out_alt_m,
                         double *out_residual_m);

int process_aggregated_frame(const float rd_matrices[MAX_DEVICES][LAGS][DOPPLERS],
                             const double az_hint_deg,
                             double music_elevation_deg,
                             bool music_valid_flag,
                             TrackedTarget *out,
                             int *out_count);

#endif // MODULES_H