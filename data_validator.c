#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "globals.h"
#include "ambiguity.h"
#include "detection.h"   /* for compare_doubles */

#define EPSILON 1e-9f

void validate_iq_block() {
    bool alloc_ok = true;
    for (int i = 0; i < MAX_DEVICES * 2; i++) {
        if (signal_metrics[i].spectrum == NULL) {
            signal_metrics[i].spectrum = malloc(SPECTRUM_SIZE * sizeof(float));
            if (signal_metrics[i].spectrum == NULL) {
                alloc_ok = false;
            }
        }
    }
    data_is_valid = alloc_ok;
    if (!alloc_ok) {
        printf("[VAL-DBG] ERROR: failed to allocate spectrum buffer in validate_iq_block\n");
        fflush(stdout);
        return;
    }

    int fft_len = 512;
    if (fft_len > MAX_SAMPLES) fft_len = MAX_SAMPLES;

    static short snap_xi[MAX_SAMPLES];
    static short snap_xq[MAX_SAMPLES];
    int clamped_samples = 0;

    for (int i = 0; i < MAX_DEVICES * 2; i++) {
        EnterCriticalSection(&cs);
        memcpy(snap_xi, xi_all[i], MAX_SAMPLES * sizeof(short));
        memcpy(snap_xq, xq_all[i], MAX_SAMPLES * sizeof(short));
        LeaveCriticalSection(&cs);

        double temp_spectrum[SPECTRUM_SIZE] = {0};
        compute_fft_windowed(snap_xi, snap_xq, fft_len, temp_spectrum);

        /* FIX (§3): clamp non-finite BEFORE it reaches cJSON. */
        double total_power = 0.0;
        double max_power = 0.0;
        for (int j = 0; j < SPECTRUM_SIZE; j++) {
            double v = temp_spectrum[j];
            if (!isfinite(v)) {
                v = 0.0;
                clamped_samples++;
            }
            signal_metrics[i].spectrum[j] = (float)v;
            total_power += v;
            if (v > max_power) max_power = v;
        }

        int active_bins = fft_len / 2;
        if (active_bins < 1) active_bins = 1;
        if (active_bins > SPECTRUM_SIZE) active_bins = SPECTRUM_SIZE;

        double avg_power = total_power / (double)active_bins;

        /* FIX (§3): noise floor = 25th percentile over active FFT bins, not mean
         * (mean is dominated by direct-path peak and makes SNR meaningless). */
        double sorted[SPECTRUM_SIZE];
        for (int j = 0; j < active_bins; j++) sorted[j] = signal_metrics[i].spectrum[j];
        qsort(sorted, (size_t)active_bins, sizeof(double), compare_doubles);
        double noise_floor = sorted[active_bins / 4];
        if (noise_floor < 1e-12) noise_floor = 1e-12;

        float sig_str = 10.0f * log10f((float)max_power + 1e-9f);
        float snr_db  = 10.0f * log10f((float)(max_power / noise_floor));
        float avg_db  = 10.0f * log10f((float)avg_power + 1e-9f);
        float nf_db   = 10.0f * log10f((float)noise_floor);

        signal_metrics[i].signal_strength = isfinite(sig_str) ? sig_str : -120.0f;
        signal_metrics[i].snr             = isfinite(snr_db)  ? snr_db  : 0.0f;
        signal_metrics[i].avg_power       = isfinite(avg_db)  ? avg_db  : -120.0f;
        signal_metrics[i].peak_power      = signal_metrics[i].signal_strength;
        signal_metrics[i].noise_floor     = isfinite(nf_db)   ? nf_db   : -120.0f;
        signal_metrics[i].phase_stability = 1.0f;
    }

    if (clamped_samples > 0) {
        printf("[VAL-DBG] Clamped %d non-finite spectrum bins across channels\n", clamped_samples);
        fflush(stdout);
    }
}