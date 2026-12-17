// simulated_data8.c
#include "globals.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <windows.h>
#include "configuration.h"

#ifndef M_PI_F
#define M_PI_F 3.14159265358979323846f
#endif

// FIX: Targets are placed at lag 30-80 (6-16 km bistatic excess).
// This accurately models an aircraft at Larnaca (21 km) relative to TXs at 45-60 km.
// This ensures the trilateration receives the real-world geometry without a singularity.
static float doppler_shifts_1[] = { 280.0f };
static float delay_offsets_1[] = { 50.0f / 1500000.0f };
static float amplitudes_1[] = { 0.8f };

static float doppler_shifts_2[] = { 320.0f, -260.0f };
static float delay_offsets_2[] = { 40.0f / 1500000.0f, 60.0f / 1500000.0f };
static float amplitudes_2[] = { 0.5f, 0.5f };

static float doppler_shifts_3[] = { 220.0f };
static float delay_offsets_3[] = { 50.0f / 1500000.0f };
static float amplitudes_3[] = { 0.3f };

static float doppler_shifts_4[] = { 250.0f, -310.0f, 410.0f };
static float delay_offsets_4[] = { 30.0f / 1500000.0f, 50.0f / 1500000.0f, 70.0f / 1500000.0f };
static float amplitudes_4[] = { 0.5f, 0.5f, 0.5f };

static float doppler_shifts_5[] = { 450.0f };
static float delay_offsets_5[] = { 50.0f / 1500000.0f };
static float amplitudes_5[] = { 0.8f };

static float doppler_shifts_6[] = { -340.0f };
static float delay_offsets_6[] = { 40.0f / 1500000.0f };
static float amplitudes_6[] = { 1.0f };

static float doppler_shifts_7[] = { 140.0f, 240.0f, 350.0f };
static float delay_offsets_7[] = { 30.0f / 1500000.0f, 50.0f / 1500000.0f, 70.0f / 1500000.0f };
static float amplitudes_7[] = { 0.5f, 0.5f, 0.5f };

unsigned __stdcall RunSimulator(void *arg) {
    int dataset_choice = (int)(intptr_t)arg;
    float* base_doppler_shifts = NULL;
    float* base_amplitudes = NULL;
    float* delay_offsets = NULL;
    int num_targets = 0;

    srand((unsigned int)GetTickCount());
    printf("[SIM] Using dataset #%d\n", dataset_choice);

    switch (dataset_choice) {
        case 2: base_doppler_shifts = doppler_shifts_2; delay_offsets = delay_offsets_2; base_amplitudes = amplitudes_2; num_targets = sizeof(doppler_shifts_2) / sizeof(float); break;
        case 3: base_doppler_shifts = doppler_shifts_3; delay_offsets = delay_offsets_3; base_amplitudes = amplitudes_3; num_targets = sizeof(doppler_shifts_3) / sizeof(float); break;
        case 4: base_doppler_shifts = doppler_shifts_4; delay_offsets = delay_offsets_4; base_amplitudes = amplitudes_4; num_targets = sizeof(doppler_shifts_4) / sizeof(float); break;
        case 5: base_doppler_shifts = doppler_shifts_5; delay_offsets = delay_offsets_5; base_amplitudes = amplitudes_5; num_targets = sizeof(doppler_shifts_5) / sizeof(float); break;
        case 6: base_doppler_shifts = doppler_shifts_6; delay_offsets = delay_offsets_6; base_amplitudes = amplitudes_6; num_targets = sizeof(doppler_shifts_6) / sizeof(float); break;
        case 7: base_doppler_shifts = doppler_shifts_7; delay_offsets = delay_offsets_7; base_amplitudes = amplitudes_7; num_targets = sizeof(doppler_shifts_7) / sizeof(float); break;
        case 1:
        default: base_doppler_shifts = doppler_shifts_1; delay_offsets = delay_offsets_1; base_amplitudes = amplitudes_1; num_targets = sizeof(doppler_shifts_1) / sizeof(float); break;
    }

    int sr_val = (cfg.sample_rate > 0) ? cfg.sample_rate : 1500000;
    double eff_sr = (sr_val == 1500000) ? (double)sr_val : ((double)sr_val / (double)DECIMATION_FACTOR);
    if (eff_sr <= 0.0) eff_sr = 1500000.0;
    double sr_scale = eff_sr / 1500000.0;

    printf("[SIM] Starting simulator with %d targets, sample rate: %d Hz (eff: %.1f Hz)\n",
           num_targets, sr_val, eff_sr);

    int* delay_samples = (int*)malloc(num_targets * sizeof(int));
    float* current_amplitudes = (float*)malloc(num_targets * sizeof(float));
    float* current_dopplers = (float*)malloc(num_targets * sizeof(float));

    for (int t = 0; t < num_targets; t++) {
        double scaled_delay_offset = (double)delay_offsets[t] / sr_scale;
        delay_samples[t] = (int)llround(scaled_delay_offset * eff_sr);
        if (delay_samples[t] < 3) delay_samples[t] = 3;
        if (delay_samples[t] >= LAGS) delay_samples[t] = LAGS - 1;
    }

    while (running) {
        for (int t = 0; t < num_targets; t++) {
            float scaled_base_doppler = (float)((double)base_doppler_shifts[t] * sr_scale);
            if (dataset_choice == 1) {
                current_amplitudes[t] = base_amplitudes[t];
                current_dopplers[t] = scaled_base_doppler;
            } else {
                float amp_fluctuation = (base_amplitudes[t] * 0.1f) * ((rand() % 200) / 100.0f - 1.0f);
                current_amplitudes[t] = base_amplitudes[t] + amp_fluctuation;
                float doppler_fluctuation = (float)((rand() % 31) - 15);
                current_dopplers[t] = scaled_base_doppler + doppler_fluctuation;
            }
        }

        float ref_i[MAX_SAMPLES];
        float ref_q[MAX_SAMPLES];
        for (int i = 0; i < MAX_SAMPLES; i++) {
            ref_i[i] = cosf(2.0f * M_PI_F * 1000.0f * (float)i / (float)eff_sr);
            ref_q[i] = sinf(2.0f * M_PI_F * 1000.0f * (float)i / (float)eff_sr);
        }

        for (int sdr = 0; sdr < MAX_DEVICES; sdr++) {
            int index_A = sdr * 2;
            int index_B = sdr * 2 + 1;
            float antenna_phase_shift = (float)sdr * (M_PI_F / 4.0f);
            float sdr_gain = 1.0f - 0.08f * (float)sdr;

            for (int i = 0; i < MAX_SAMPLES; i++) {
                float noise_ai = (float)((rand() % 51) - 25);
                float noise_aq = (float)((rand() % 51) - 25);
                xi_all[index_A][i] = (short)(ref_i[i] * 100.0f * sdr_gain + noise_ai);
                xq_all[index_A][i] = (short)(ref_q[i] * 100.0f * sdr_gain + noise_aq);
            }

            for (int i = 0; i < MAX_SAMPLES; i++) {
                double total_i = (double)ref_i[i] * 0.15;
                double total_q = (double)ref_q[i] * 0.15;

                for (int t = 0; t < num_targets; t++) {
                    int sample_index = i - delay_samples[t];
                    if (sample_index < 0 || sample_index >= MAX_SAMPLES) continue;

                    float phase = 2.0f * M_PI_F * current_dopplers[t] * (float)sample_index / (float)eff_sr;
                    float echo_i = ref_i[sample_index] * cosf(phase) - ref_q[sample_index] * sinf(phase);
                    float echo_q = ref_i[sample_index] * sinf(phase) + ref_q[sample_index] * cosf(phase);

                    float shifted_i = echo_i * cosf(antenna_phase_shift) - echo_q * sinf(antenna_phase_shift);
                    float shifted_q = echo_i * sinf(antenna_phase_shift) + echo_q * cosf(antenna_phase_shift);

                    total_i += (double)(shifted_i * current_amplitudes[t] * 8.0f * sdr_gain);
                    total_q += (double)(shifted_q * current_amplitudes[t] * 8.0f * sdr_gain);
                }

                float noise_bi = (float)((rand() % 51) - 25);
                float noise_bq = (float)((rand() % 51) - 25);
                xi_all[index_B][i] = (short)(total_i * 100.0f + noise_bi);
                xq_all[index_B][i] = (short)(total_q * 100.0f + noise_bq);
            }
        }

        EnterCriticalSection(&cs);
        for (int i = 0; i < MAX_DEVICES * 2; i++) seen[i] = 1;
        for (int d = 0; d < MAX_DEVICES; d++) sdr_started[d] = 1;
        data_is_valid = true;
        LeaveCriticalSection(&cs);

        Sleep(10);
    }

    free(delay_samples);
    free(current_amplitudes);
    free(current_dopplers);
    printf("[SIM] Simulator thread exiting\n");
    return 0;
}