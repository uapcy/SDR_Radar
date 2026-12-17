#ifndef MUSIC_CALIBRATION_H
#define MUSIC_CALIBRATION_H

#include <stdbool.h>
#include "globals.h"

int calibrate_music_offset(int tx_index, int num_frames,
                           double *out_offset,
                           double *out_az_music,
                           double *out_az_true);

int calibrate_all_sdrs_offset(int num_frames, double *out_avg_offset);

int calibrate_range_bias_per_sdr(int reference_tx_index, int num_frames,
                                 double out_bias_m[MAX_DEVICES],
                                 double out_corr_lag[MAX_DEVICES],
                                 double out_geom_lag[MAX_DEVICES],
                                 int    out_valid_frames[MAX_DEVICES]);

int save_music_calibration(const char *filename);
int load_music_calibration(const char *filename);
double apply_music_offset(double az_music_deg);
double apply_music_offset_for_sdr(double az_music_deg, int sdr_index);

#endif // MUSIC_CALIBRATION_H