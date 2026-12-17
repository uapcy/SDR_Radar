// ambiguity3.c - FFT-based cross-ambiguity with Multi-Tap DPC & Block-wise ECA for CFO/Phase resilience
#include <math.h>
#include <stdio.h>
#include <stdlib.h>   /* qsort */
#include <string.h>
#include <windows.h>
#include "globals.h"
#include "ambiguity.h"
#include "Geodetic_ECEF.h"
#include "detection.h"   /* for compare_doubles */
#include "cuda_accel.h"
#include <fftw3.h>

extern bool use_simulated_data;

#ifndef M_PI_F
#define M_PI_F 3.14159265358979323846f
#endif

#define DIRECT_PATH_MASK_LAGS  25
const int g_direct_path_mask_lags_compiled = DIRECT_PATH_MASK_LAGS;
#define DC_MASK_LAGS           5
#define NEAR_CLUTTER_MASK_LAGS 50
#define MIN_NOTCH_HALF_BINS    4
#define DPC_NUM_TAPS           128          /* widened from 32 (Fix B) */
#define ECA_BLOCK_SIZE         2048

/* Fix C: jitter guard - if correlation-peak lag differs from geometric lag
 * by more than this, prefer the geometric lag (stable) and log it. */
#define DPC_LAG_JITTER_GUARD_LAGS  10

/* Quality-gate thresholds for range-bias calibration. Exposed here so the
 * calibration module can reference them if needed; the actual gate lives in
 * music_calibration.c. */
#define CALIB_RANGE_MAX_LAG_DELTA   20      /* samples; 20 @ 1.5 MSPS = 4 km */
#define CALIB_RANGE_MIN_MAX_CORR    0.30    /* normalized correlation, 0..1 */
#define CALIB_RANGE_MIN_VALID_FRAMES 3      /* need at least this many good frames */

/* Fix B: widen direct-path correlation search window */
#define DIRECT_PATH_SEARCH_WINDOW  60      /* widened from 24 (Fix B) */

#define AMPLITUDE_FLOOR_FRACTION 0.00001f

static double g_ema_alpha_i[3][DPC_NUM_TAPS] = {0};
static double g_ema_alpha_q[3][DPC_NUM_TAPS] = {0};
static int    g_last_center_lag[3] = {-1, -1, -1};
static double g_dpc_work_i[MAX_DEVICES][MAX_SAMPLES];
static double g_dpc_work_q[MAX_DEVICES][MAX_SAMPLES];
static float  g_clean_xi_B[MAX_DEVICES][MAX_SAMPLES];
static float  g_clean_xq_B[MAX_DEVICES][MAX_SAMPLES];
static DWORD  g_last_rd_dbg_ms = 0;
static DWORD  g_last_dpc_dbg_ms = 0;
static DWORD  g_last_dpc_fix_dbg_ms = 0;
static DWORD  g_last_rd_norm_dbg_ms = 0;
static DWORD  g_last_vel_dbg_ms = 0;
static DWORD  g_last_sdr1_mag_dbg_ms = 0;
static DWORD  g_last_iq_rms_dbg_ms = 0;
static DWORD  g_last_gnorm_scale_dbg_ms = 0;
static DWORD  g_last_gnorm_unified_dbg_ms = 0;
static DWORD  g_last_step3_gnorm_dbg_ms = 0;
static DWORD  g_last_rd_snr_est_dbg_ms = 0;
static DWORD  g_last_rd_extra_dbg_ms = 0;
static DWORD  g_last_dpc_dc_dbg_ms = 0;       /* Fix D debug throttle */
static DWORD  g_last_dpc_lag_dbg_ms = 0;      /* Fix C debug throttle */
static DWORD  g_last_dpc_alpha_dbg_ms = 0;    /* alpha spread diagnostic throttle */
static DWORD  g_last_dpc_buf_dbg_ms = 0;

static double get_configured_max_speed_mps(void) {
    return cfg.max_speed_mps;
}

static double get_tx_freq_hz(int sdr_index) {
    int safe_sdr = (sdr_index >= 0 && sdr_index < MAX_DEVICES) ? sdr_index : 0;
    return cfg.transmitters[safe_sdr].freq_hz;
}

static double get_light_speed(void) {
    return cfg.c;
}

static double refine_peak_parabolic_1d(double y0, double y1, double y2) {
    double denom = y0 - 2.0 * y1 + y2;
    if (!isfinite(denom) || fabs(denom) <= 1e-12) return 0.0;
    double delta = 0.5 * (y0 - y2) / denom;
    if (delta > 0.5) delta = 0.5;
    if (delta < -0.5) delta = -0.5;
    return isfinite(delta) ? delta : 0.0;
}

void refine_rd_peak_subbin(const float matrix[LAGS][DOPPLERS],
                           int range_bin, int doppler_bin,
                           double *out_refined_range_bin,
                           double *out_refined_doppler_bin) {
    double r_ref = (double)range_bin;
    double d_ref = (double)doppler_bin;

    if (matrix && range_bin >= 0 && range_bin < LAGS && doppler_bin >= 0 && doppler_bin < DOPPLERS) {
        if (range_bin > 0 && range_bin < LAGS - 1) {
            r_ref += refine_peak_parabolic_1d((double)matrix[range_bin - 1][doppler_bin],
                                              (double)matrix[range_bin][doppler_bin],
                                              (double)matrix[range_bin + 1][doppler_bin]);
        }
        if (doppler_bin > 0 && doppler_bin < DOPPLERS - 1) {
            d_ref += refine_peak_parabolic_1d((double)matrix[range_bin][doppler_bin - 1],
                                              (double)matrix[range_bin][doppler_bin],
                                              (double)matrix[range_bin][doppler_bin + 1]);
        }
    }

    if (out_refined_range_bin) *out_refined_range_bin = r_ref;
    if (out_refined_doppler_bin) *out_refined_doppler_bin = d_ref;
}

double get_effective_sample_rate(void) {
    return (double)cfg.sample_rate / (double)DECIMATION_FACTOR;
}

int direct_path_lag_raw_ex(int sdr_index, double *out_max_corr) {
    int safe_sdr = (sdr_index >= 0 && sdr_index < MAX_DEVICES) ? sdr_index : 0;
    double rx_e[3], tx_e[3];

    lla_to_ecef(cfg.sdr_position.lat, cfg.sdr_position.lon, cfg.sdr_position.height,
                &rx_e[0], &rx_e[1], &rx_e[2]);
    lla_to_ecef(cfg.transmitters[safe_sdr].lat, cfg.transmitters[safe_sdr].lon,
                cfg.transmitters[safe_sdr].height,
                &tx_e[0], &tx_e[1], &tx_e[2]);
    double d_tx_rx = sqrt(pow(rx_e[0]-tx_e[0], 2)
                        + pow(rx_e[1]-tx_e[1], 2)
                        + pow(rx_e[2]-tx_e[2], 2));
    double fs = get_effective_sample_rate();
    double c_val = get_light_speed();
    int geom_lag = (int)(d_tx_rx * fs / c_val + 0.5);

    short* xi_A = xi_all[safe_sdr * 2];
    short* xq_A = xq_all[safe_sdr * 2];
    short* xi_B = xi_all[safe_sdr * 2 + 1];
    short* xq_B = xq_all[safe_sdr * 2 + 1];

    if (!xi_A || !xi_B) {
        if (out_max_corr) *out_max_corr = NAN;
        return geom_lag;
    }

    int search_window = DIRECT_PATH_SEARCH_WINDOW;
    int start_lag = geom_lag - search_window;
    int end_lag = geom_lag + search_window;
    if (start_lag < 0) start_lag = 0;
    if (end_lag >= MAX_SAMPLES / 2) end_lag = MAX_SAMPLES / 2 - 1;

    int n_test = MAX_SAMPLES;

    /* Require every lag to integrate over at least this many samples. This prevents
     * the largest lags (smallest overlap) from producing spurious normalised peaks
     * due to tiny denominator energy. */
    const int MIN_OVERLAP_SAMPLES = 4096;

    double max_corr = -1.0;
    int best_lag = geom_lag;

    for (int lag = start_lag; lag <= end_lag; lag++) {
        int overlap = n_test - lag;
        if (overlap < MIN_OVERLAP_SAMPLES) continue;

        double num   = 0.0;
        double den_a = 0.0;
        double den_b = 0.0;
        for (int k = 0; k < overlap; k++) {
            double ra = (double)xi_A[k];
            double rb = (double)xq_A[k];
            double sa = (double)xi_B[k + lag];
            double sb = (double)xq_B[k + lag];
            num   += ra * sa + rb * sb;
            den_a += ra * ra + rb * rb;
            den_b += sa * sa + sb * sb;
        }

        double denom = sqrt(den_a * den_b);
        if (!isfinite(denom) || denom < 1e-9) continue;

        double normalized = num / denom;

        if (normalized > max_corr) {
            max_corr = normalized;
            best_lag = lag;
        }
    }

    if (out_max_corr) *out_max_corr = max_corr;

    printf("[DPC-LAG-DBG] sdr=%d geom_lag=%d corr_peak_lag=%d delta=%d window=[%d..%d] n_test=%d max_corr=%.6f\n",
           safe_sdr, geom_lag, best_lag, best_lag - geom_lag, start_lag, end_lag, n_test, max_corr);
    fflush(stdout);

    return best_lag;
}

int direct_path_lag_raw(int sdr_index) {
    return direct_path_lag_raw_ex(sdr_index, NULL);
}

static int g_integration_len = 0;
static fftw_complex *g_fft_in  = NULL;
static fftw_complex *g_fft_out = NULL;
static fftw_plan     g_fft_plan = NULL;
static double       *g_window = NULL;
static double        g_norm = 1.0;
static double        g_sdr_gnorm[MAX_DEVICES] = {1.0};

static void ensure_fft_plan(void) {
    int n = MAX_SAMPLES;
    if (n > DOPPLER_INTEGRATION_LEN) n = DOPPLER_INTEGRATION_LEN;
    if (n > DOPPLERS) n = DOPPLERS;

    if (g_fft_plan != NULL && g_integration_len == n) return;

    if (g_fft_plan) { fftw_destroy_plan(g_fft_plan); g_fft_plan = NULL; }
    if (g_fft_in)  { fftw_free(g_fft_in);  g_fft_in  = NULL; }
    if (g_fft_out) { fftw_free(g_fft_out); g_fft_out = NULL; }
    if (g_window)  { free(g_window);       g_window  = NULL; }

    g_integration_len = n;

    g_fft_in  = (fftw_complex*)fftw_malloc(sizeof(fftw_complex) * DOPPLERS);
    g_fft_out = (fftw_complex*)fftw_malloc(sizeof(fftw_complex) * DOPPLERS);
    g_fft_plan = fftw_plan_dft_1d(DOPPLERS, g_fft_in, g_fft_out,
                                  FFTW_FORWARD, FFTW_ESTIMATE);

    /* 4-term Blackman-Harris window for low Doppler sidelobes (~ -92 dB) */
    g_window = (double*)malloc(sizeof(double) * n);
    double w_sum = 0.0;
    for (int i = 0; i < n; i++) {
        double p = 2.0 * M_PI * (double)i / (double)((n > 1) ? (n - 1) : 1);
        double w = 0.35875 - 0.48829 * cos(p) + 0.14128 * cos(2.0 * p) - 0.01168 * cos(3.0 * p);
        if (w < 0.0) w = 0.0;
        g_window[i] = w;
        w_sum += w;
    }
    if (w_sum > 1e-9) {
        double scale = (double)n / w_sum;
        for (int i = 0; i < n; i++) g_window[i] *= scale;
    }

    g_norm = 1.0 / (32768.0 * 32768.0);
    for (int d = 0; d < MAX_DEVICES; d++) {
        g_sdr_gnorm[d] = g_norm;
    }
}

static void apply_adaptive_dpc(int sdr_index, const short *xi_A, const short *xq_A,
                               const short *xi_B, const short *xq_B,
                               float *clean_xi_B, float *clean_xq_B,
                               int n, int center_lag,
                               double *out_pre_pwr, double *out_post_pwr,
                               double *out_atten_db) {
    int safe_sdr_dev = (sdr_index >= 0 && sdr_index < MAX_DEVICES) ? sdr_index : 0;
    if (n > MAX_SAMPLES) n = MAX_SAMPLES;

    double pre_power = 0.0;
    double ref_power = 0.0;
    for (int k = 0; k < n; k++) {
        double sa = (double)xi_B[k];
        double sb = (double)xq_B[k];
        pre_power += sa * sa + sb * sb;

        double ra = (double)xi_A[k];
        double rb = (double)xq_A[k];
        ref_power += ra * ra + rb * rb;
    }

    DWORD now_buf = GetTickCount();
    if (now_buf - g_last_dpc_buf_dbg_ms >= 2000) {
        printf("[DPC-BUF-DBG] sdr=%d safe_sdr=%d n=%d MAX_SAMPLES=%d\n",
               sdr_index, safe_sdr_dev, n, MAX_SAMPLES);
        fflush(stdout);
        g_last_dpc_buf_dbg_ms = now_buf;
    }

    if (ref_power <= 1e-6 || pre_power <= 1e-6) {
        DWORD now = GetTickCount();
        if (sdr_index == 0 && (now - g_last_dpc_dbg_ms >= 2000)) {
            printf("[DPC-DBG] sdr=%d bypass low_pwr ref=%.2e surv=%.2e\n",
                   sdr_index, ref_power, pre_power);
            fflush(stdout);
            g_last_dpc_dbg_ms = now;
        }
        if (sdr_index == 1 && (now - g_last_sdr1_mag_dbg_ms >= 2000)) {
            printf("[SDR1-DPC-DBG] sdr=1 bypass low_pwr ref=%.2e surv=%.2e\n",
                   ref_power, pre_power);
            fflush(stdout);
        }
        for (int k = 0; k < n; k++) {
            clean_xi_B[k] = (float)xi_B[k];
            clean_xq_B[k] = (float)xq_B[k];
        }
        *out_pre_pwr = pre_power;
        *out_post_pwr = pre_power;
        *out_atten_db = 0.0;
        return;
    }

    double *work_i = g_dpc_work_i[safe_sdr_dev];
    double *work_q = g_dpc_work_q[safe_sdr_dev];

    /* Fix D: remove DC offset from surveillance before LS projection.
     * DC can dominate at low surveillance RMS and bias the LS fit. */
    double dc_mean_i = 0.0, dc_mean_q = 0.0;
    for (int k = 0; k < n; k++) {
        dc_mean_i += (double)xi_B[k];
        dc_mean_q += (double)xq_B[k];
    }
    dc_mean_i /= (double)n;
    dc_mean_q /= (double)n;
    double dc_pwr = (double)n * (dc_mean_i * dc_mean_i + dc_mean_q * dc_mean_q);
    for (int k = 0; k < n; k++) {
        work_i[k] = (double)xi_B[k] - dc_mean_i;
        work_q[k] = (double)xq_B[k] - dc_mean_q;
    }

    DWORD now_dc = GetTickCount();
    if (now_dc - g_last_dpc_dc_dbg_ms >= 2000) {
        printf("[DPC-DC-DBG] sdr=%d dc_mean_i=%.3f dc_mean_q=%.3f dc_pwr=%.3e pre_pwr=%.3e dc_frac=%.4f\n",
               sdr_index, dc_mean_i, dc_mean_q, dc_pwr, pre_power,
               (pre_power > 1e-9) ? (dc_pwr / pre_power) : 0.0);
        fflush(stdout);
        g_last_dpc_dc_dbg_ms = now_dc;
    }

    int d_lag = center_lag % n;
    if (d_lag < 0) d_lag += n;

    int tap_offsets[DPC_NUM_TAPS];
    int num_offsets = 0;
    for (int t = -DPC_NUM_TAPS / 2; t < DPC_NUM_TAPS / 2; t++) {
        int cand_lag = d_lag + t;
        if (cand_lag >= 0 && cand_lag < n / 2) {
            tap_offsets[num_offsets++] = cand_lag;
        }
    }

    int safe_sdr = (sdr_index >= 0 && sdr_index < 3) ? sdr_index : 0;
    if (g_last_center_lag[safe_sdr] != -1 && abs(g_last_center_lag[safe_sdr] - center_lag) > 5) {
        memset(g_ema_alpha_i[safe_sdr], 0, sizeof(g_ema_alpha_i[safe_sdr]));
        memset(g_ema_alpha_q[safe_sdr], 0, sizeof(g_ema_alpha_q[safe_sdr]));
    }
    g_last_center_lag[safe_sdr] = center_lag;

    int blocks_applied = 0;
    int blocks_total = 0;
    double alpha_mag_sum = 0.0;
    double alpha_mag_min = 1e30;
    double alpha_mag_max = -1e30;
    int alpha_mag_count = 0;

    /* Two-pass block-least-squares projection over ECA_BLOCK_SIZE (2048 samples) */
    for (int pass = 0; pass < 2; pass++) {
        for (int b_start = 0; b_start < n; b_start += ECA_BLOCK_SIZE) {
            int b_end = b_start + ECA_BLOCK_SIZE;
            if (b_end > n) b_end = n;
            if (pass == 0) blocks_total++;

            for (int m = 0; m < num_offsets && m < DPC_NUM_TAPS; m++) {
                int tau = tap_offsets[m];
                double sum_sr_i = 0.0, sum_sr_q = 0.0, sum_rr = 0.0;

                int k_start = b_start - tau;
                int k_end   = b_end - tau;
                if (k_start < 0) k_start = 0;
                if (k_end > n) k_end = n;
                if (k_end - k_start <= 8) continue;

                for (int k = k_start; k < k_end; k++) {
                    int idx_b = k + tau;
                    if (idx_b < b_start || idx_b >= b_end) continue;

                    double ra = (double)xi_A[k];
                    double rb = (double)xq_A[k];
                    double sa = work_i[idx_b];
                    double sb = work_q[idx_b];

                    sum_sr_i += sa * ra + sb * rb;
                    sum_sr_q += sb * ra - sa * rb;
                    sum_rr   += ra * ra + rb * rb;
                }

                if (sum_rr > 1e-6) {
                    double ls_alpha_i = sum_sr_i / sum_rr;
                    double ls_alpha_q = sum_sr_q / sum_rr;

                    double smooth_i = (pass == 0)
                        ? (0.20 * g_ema_alpha_i[safe_sdr][m] + 0.80 * ls_alpha_i)
                        : ls_alpha_i;
                    double smooth_q = (pass == 0)
                        ? (0.20 * g_ema_alpha_q[safe_sdr][m] + 0.80 * ls_alpha_q)
                        : ls_alpha_q;

                    if (isfinite(smooth_i) && isfinite(smooth_q)) {
                        if (pass == 0) {
                            g_ema_alpha_i[safe_sdr][m] = smooth_i;
                            g_ema_alpha_q[safe_sdr][m] = smooth_q;
                        }

                        double alpha_mag = sqrt(smooth_i * smooth_i + smooth_q * smooth_q);
                        alpha_mag_sum += alpha_mag;
                        if (alpha_mag < alpha_mag_min) alpha_mag_min = alpha_mag;
                        if (alpha_mag > alpha_mag_max) alpha_mag_max = alpha_mag;
                        alpha_mag_count++;

                        double before_pwr = 0.0, after_pwr = 0.0;
                        for (int k = k_start; k < k_end; k++) {
                            int idx_b = k + tau;
                            if (idx_b < b_start || idx_b >= b_end) continue;

                            double ra = (double)xi_A[k];
                            double rb = (double)xq_A[k];
                            double pred_i = smooth_i * ra - smooth_q * rb;
                            double pred_q = smooth_i * rb + smooth_q * ra;
                            double ni = work_i[idx_b] - pred_i;
                            double nq = work_q[idx_b] - pred_q;

                            before_pwr += work_i[idx_b] * work_i[idx_b] + work_q[idx_b] * work_q[idx_b];
                            after_pwr  += ni * ni + nq * nq;
                        }

                        if (after_pwr <= before_pwr) {
                            for (int k = k_start; k < k_end; k++) {
                                int idx_b = k + tau;
                                if (idx_b < b_start || idx_b >= b_end) continue;

                                double ra = (double)xi_A[k];
                                double rb = (double)xq_A[k];
                                double pred_i = smooth_i * ra - smooth_q * rb;
                                double pred_q = smooth_i * rb + smooth_q * ra;
                                work_i[idx_b] -= pred_i;
                                work_q[idx_b] -= pred_q;
                            }
                            if (pass == 0) blocks_applied++;
                        }
                    }
                }
            }
        }
    }

    double post_power = 0.0;
    for (int k = 0; k < n; k++) {
        clean_xi_B[k] = isfinite(work_i[k]) ? (float)work_i[k] : 0.0f;
        clean_xq_B[k] = isfinite(work_q[k]) ? (float)work_q[k] : 0.0f;
        post_power += clean_xi_B[k] * clean_xi_B[k] + clean_xq_B[k] * clean_xq_B[k];
    }

    *out_pre_pwr  = pre_power;
    *out_post_pwr = post_power;
    *out_atten_db = 10.0 * log10((pre_power + 1e-9) / (post_power + 1e-9));

    DWORD now = GetTickCount();
    if (sdr_index == 0 && (now - g_last_dpc_dbg_ms >= 2000)) {
        printf("[DPC-DBG] sdr=%d lag=%d taps=%d ref=%.2e pre=%.2e post=%.2e atten=%.1fdB\n",
               sdr_index, center_lag, num_offsets, ref_power, pre_power, post_power, *out_atten_db);
        fflush(stdout);
        g_last_dpc_dbg_ms = now;
    }
    if (now - g_last_dpc_fix_dbg_ms >= 2000) {
        printf("[DPC-FIX-DBG] sdr=%d blk=%d passes=2 applied=%d/%d atten=%.1fdB\n",
               sdr_index, ECA_BLOCK_SIZE, blocks_applied, blocks_total, *out_atten_db);
        fflush(stdout);
        g_last_dpc_fix_dbg_ms = now;
    }
    if (now - g_last_rd_extra_dbg_ms >= 2000) {
        printf("[DPC-EXTRA-DBG] sdr=%d center_lag=%d d_lag=%d taps=%d tap_steps=%d blocks=%d ref=%.3e pre=%.3e post=%.3e atten=%.2fdB\n",
               sdr_index, center_lag, d_lag, num_offsets, blocks_applied, blocks_total,
               ref_power, pre_power, post_power, *out_atten_db);
        fflush(stdout);
    }
    if (sdr_index == 1 && (now - g_last_sdr1_mag_dbg_ms >= 2000)) {
        printf("[SDR1-DPC-DBG] sdr=1 lag=%d taps=%d ref=%.2e pre=%.2e post=%.2e atten=%.1fdB\n",
               center_lag, num_offsets, ref_power, pre_power, post_power, *out_atten_db);
        fflush(stdout);
    }

    /* Alpha-spread diagnostic: if |alpha| varies wildly across taps, the
     * LS is fitting noise, not a coherent direct path. A narrow spread
     * around a steady value indicates a good fit. */
    if (now - g_last_dpc_alpha_dbg_ms >= 2000 && alpha_mag_count > 0) {
        double alpha_mag_mean = alpha_mag_sum / (double)alpha_mag_count;
        printf("[DPC-ALPHA-DBG] sdr=%d taps=%d |alpha| mean=%.3e min=%.3e max=%.3e spread=%.3f\n",
               sdr_index, alpha_mag_count, alpha_mag_mean, alpha_mag_min, alpha_mag_max,
               (alpha_mag_mean > 1e-12) ? (alpha_mag_max / alpha_mag_mean) : 0.0);
        fflush(stdout);
        g_last_dpc_alpha_dbg_ms = now;
    }
}

void calculate_range_doppler_map(int sdr_index, float out_matrix[LAGS][DOPPLERS]) {
    DWORD t_start = GetTickCount();
    int safe_sdr = (sdr_index >= 0 && sdr_index < MAX_DEVICES) ? sdr_index : 0;
    printf("[RD-STEP] sdr=%d (safe=%d) enter calculate_range_doppler_map\n", sdr_index, safe_sdr);
    fflush(stdout);

    memset(out_matrix, 0, sizeof(float) * LAGS * DOPPLERS);
    ensure_fft_plan();

    short* xi_A = xi_all[safe_sdr * 2];
    short* xq_A = xq_all[safe_sdr * 2];
    short* xi_B = xi_all[safe_sdr * 2 + 1];
    short* xq_B = xq_all[safe_sdr * 2 + 1];

    int n = g_integration_len;
    if (n > MAX_SAMPLES) n = MAX_SAMPLES;
    float *clean_xi_B = g_clean_xi_B[safe_sdr];
    float *clean_xq_B = g_clean_xq_B[safe_sdr];

    /* Fix C: prefer geometric lag when correlation peak is implausible.
     * This stabilizes center_lag against frame-to-frame jitter. */
    double rx_e[3], tx_e[3];
    lla_to_ecef(cfg.sdr_position.lat, cfg.sdr_position.lon, cfg.sdr_position.height,
                &rx_e[0], &rx_e[1], &rx_e[2]);
    lla_to_ecef(cfg.transmitters[safe_sdr].lat, cfg.transmitters[safe_sdr].lon,
                cfg.transmitters[safe_sdr].height,
                &tx_e[0], &tx_e[1], &tx_e[2]);
    double d_tx_rx_calc = sqrt(pow(rx_e[0]-tx_e[0], 2)
                             + pow(rx_e[1]-tx_e[1], 2)
                             + pow(rx_e[2]-tx_e[2], 2));
    double fs_eff = get_effective_sample_rate();
    int geom_lag = (int)(d_tx_rx_calc * fs_eff / get_light_speed() + 0.5);
    int lag_direct_raw = direct_path_lag_raw(safe_sdr);
    int lag_delta = lag_direct_raw - geom_lag;
    int center_lag_used = lag_direct_raw;
    const char *lag_reason = "corr_peak";
    if (abs(lag_delta) > DPC_LAG_JITTER_GUARD_LAGS) {
        center_lag_used = geom_lag;
        lag_reason = "geom_anchor";
    }

    DWORD now_lag = GetTickCount();
    if (now_lag - g_last_dpc_lag_dbg_ms >= 2000) {
        printf("[DPC-LAG-FIX-DBG] sdr=%d geom_lag=%d corr_peak=%d delta=%d guard=%d used=%d reason=%s\n",
               sdr_index, geom_lag, lag_direct_raw, lag_delta,
               DPC_LAG_JITTER_GUARD_LAGS, center_lag_used, lag_reason);
        fflush(stdout);
        g_last_dpc_lag_dbg_ms = now_lag;
    }

    printf("[RD-STEP] sdr=%d direct_path_lag=%d (%lums) -> apply_adaptive_dpc\n",
           sdr_index, center_lag_used, (unsigned long)(GetTickCount() - t_start));
    fflush(stdout);

    double pre_dpc_power = 0.0, post_dpc_power = 0.0, dpc_attenuation_db = 0.0;
    apply_adaptive_dpc(safe_sdr, xi_A, xq_A, xi_B, xq_B, clean_xi_B, clean_xq_B,
                       n, center_lag_used,
                       &pre_dpc_power, &post_dpc_power, &dpc_attenuation_db);

    double raw_ref_pwr = 0.0, raw_surv_pwr = 0.0;
    for (int k = 0; k < n; k++) {
        double ra = (double)xi_A[k], qa = (double)xq_A[k];
        double rb = (double)xi_B[k], qb = (double)xq_B[k];
        raw_ref_pwr += ra * ra + qa * qa;
        raw_surv_pwr += rb * rb + qb * qb;
    }
    double raw_ref_rms = sqrt(raw_ref_pwr / (double)(n > 0 ? n : 1));
    double raw_surv_rms = sqrt(raw_surv_pwr / (double)(n > 0 ? n : 1));

    /* Smooth dynamic RMS scaling per channel/SDR using reference RMS & post-DPC surveillance RMS */
    double ref_rms = sqrt((raw_ref_pwr > 1.0 ? raw_ref_pwr : 1.0) / (double)(n > 0 ? n : 1));
    double surv_rms = sqrt((post_dpc_power > 1.0 ? post_dpc_power : 1.0) / (double)(n > 0 ? n : 1));
    double denom_rms = ref_rms * surv_rms;
    const double smooth_floor_denom = 16.0;
    int used_fallback_gnorm = (denom_rms > smooth_floor_denom) ? 0 : 1;
    double eff_denom = sqrt(denom_rms * denom_rms + smooth_floor_denom * smooth_floor_denom);
    double local_gnorm = (isfinite(eff_denom) && eff_denom > 0.0)
                         ? (1.0 / eff_denom)
                         : (1.0 / smooth_floor_denom);
    g_sdr_gnorm[safe_sdr] = local_gnorm;
    g_norm = local_gnorm;

    DWORD now_iq = GetTickCount();
    if (now_iq - g_last_iq_rms_dbg_ms >= 2000) {
        printf("[DBG-IQ-RMS] sdr=%d n=%d raw_ref_rms=%.2f raw_surv_rms=%.2f ref_rms=%.2f surv_rms=%.2f denom_rms=%.2f g_norm=%.3e\n",
               sdr_index, n, raw_ref_rms, raw_surv_rms, ref_rms, surv_rms, denom_rms, g_norm);
        fflush(stdout);
        g_last_iq_rms_dbg_ms = now_iq;
    }
    if (now_iq - g_last_gnorm_scale_dbg_ms >= 2000) {
        printf("[DBG-GNORM-SCALE] sdr=%d denom_rms=%.3f fallback_low_rms=%d g_norm=%.3e\n",
               sdr_index, denom_rms, used_fallback_gnorm, g_norm);
        fflush(stdout);
        g_last_gnorm_scale_dbg_ms = now_iq;
    }
    if (now_iq - g_last_gnorm_unified_dbg_ms >= 2000) {
        printf("[DBG-GNORM-UNIFIED] sdr=%d raw_denom=%.3f eff_denom=%.3f clamped=%d g_norm=%.3e\n",
               sdr_index, denom_rms, eff_denom, 0, g_norm);
        fflush(stdout);
        g_last_gnorm_unified_dbg_ms = now_iq;
    }
    if (now_iq - g_last_step3_gnorm_dbg_ms >= 2000) {
        printf("[STEP3-GNORM-DBG] sdr=%d freq_MHz=%.1f raw_ref_rms=%.2f post_surv_rms=%.2f denom=%.3f smooth_eff_denom=%.3f g_norm=%.3e\n",
               sdr_index, get_tx_freq_hz(safe_sdr) / 1e6, raw_ref_rms, surv_rms,
               denom_rms, eff_denom, g_norm);
        fflush(stdout);
        g_last_step3_gnorm_dbg_ms = now_iq;
    }

    printf("[RD-STEP] sdr=%d dpc done (%lums, atten=%.1fdB) -> rd_fft\n",
           sdr_index, (unsigned long)(GetTickCount() - t_start), dpc_attenuation_db);
    fflush(stdout);

    double sr_eff = get_effective_sample_rate();
    double dop_bin_hz = sr_eff / (double)DOPPLERS;
    double effective_notch_hz = cfg.doppler_notch_hz;
    int requested_notch_half_bins = (int)ceil(effective_notch_hz / dop_bin_hz);
    int notch_half_bins = requested_notch_half_bins;
    bool notch_floor_bound = false;
    bool notch_ceil_bound = false;
    if (notch_half_bins < MIN_NOTCH_HALF_BINS) {
        notch_half_bins = MIN_NOTCH_HALF_BINS;
        notch_floor_bound = true;
    }
    if (notch_half_bins > DOPPLERS / 8) {
        notch_half_bins = DOPPLERS / 8;
        notch_ceil_bound = true;
    }
    {
        DWORD now_n = GetTickCount();
        if (now_n - g_last_rd_extra_dbg_ms >= 2000) {
            printf("[RD-NOTCH-DBG] sdr=%d dop_bin_hz=%.4f requested_hz=%.2f requested_half_bins=%d used_half_bins=%d floor_bound=%d ceil_bound=%d effective_hz=%.2f\n",
                   sdr_index, dop_bin_hz, effective_notch_hz, requested_notch_half_bins,
                   notch_half_bins, notch_floor_bound ? 1 : 0, notch_ceil_bound ? 1 : 0,
                   (double)notch_half_bins * dop_bin_hz);
            fflush(stdout);
        }
    }

    int doppler_center = DOPPLERS / 2;
    bool used_gpu = cuda_accel_range_doppler_ffts(LAGS, DOPPLERS, n,
                                                  doppler_center, notch_half_bins,
                                                  g_window, g_norm,
                                                  xi_A, xq_A, clean_xi_B, clean_xq_B,
                                                  out_matrix);

    if (!used_gpu) {
        for (int lag = 0; lag < LAGS; lag++) {
            int integration_len = n - lag;
            if (integration_len <= 1) continue;
            if (integration_len > DOPPLERS) integration_len = DOPPLERS;

            for (int k = 0; k < integration_len; k++) {
                double ia = (double)xi_A[k];
                double qa = (double)xq_A[k];
                double ib = (double)clean_xi_B[k + lag];
                double qb = (double)clean_xq_B[k + lag];
                double cr = ia * ib + qa * qb;
                double ci = qa * ib - ia * qb;
                double w = g_window[k];
                g_fft_in[k][0] = cr * w * g_norm;
                g_fft_in[k][1] = ci * w * g_norm;
            }
            for (int k = integration_len; k < DOPPLERS; k++) {
                g_fft_in[k][0] = 0.0;
                g_fft_in[k][1] = 0.0;
            }

            fftw_execute(g_fft_plan);

            for (int dop = 0; dop < DOPPLERS; dop++) {
                if (dop >= doppler_center - notch_half_bins &&
                    dop <= doppler_center + notch_half_bins) {
                    out_matrix[lag][dop] = 0.0f;
                    continue;
                }
                int fft_idx = (dop + DOPPLERS / 2) % DOPPLERS;
                double re = g_fft_out[fft_idx][0];
                double im = g_fft_out[fft_idx][1];
                double mag = sqrt(re * re + im * im);
                out_matrix[lag][dop] = isfinite(mag) ? (float)mag : 0.0f;
            }
        }
    }

    float max_val = 0.0f;
    int max_lag = -1, max_dop = -1;
    for (int lag = 0; lag < LAGS; lag++)
        for (int dop = 0; dop < DOPPLERS; dop++)
            if (out_matrix[lag][dop] > max_val) {
                max_val = out_matrix[lag][dop];
                max_lag = lag;
                max_dop = dop;
            }

    if (isnan(max_val) || isinf(max_val) || max_val > 1e12f) {
        printf("[RD-DBG] sdr=%d reset invalid max_val=%.3e\n", sdr_index, (double)max_val);
        memset(out_matrix, 0, sizeof(float) * LAGS * DOPPLERS);
        max_val = 0.0f;
        max_lag = -1;
        max_dop = -1;
    }

    memcpy(ambiguity_matrix_global, out_matrix, sizeof(float) * LAGS * DOPPLERS);

    DWORD now = GetTickCount();
    printf("[RD-STEP] sdr=%d rd done (%lums, exec=%s, peak=%.4f [%.3e])\n",
           sdr_index, (unsigned long)(now - t_start), used_gpu ? "GPU-cuFFT" : "CPU-FFTW",
           max_val, (double)max_val);
    fflush(stdout);

    if (now - g_last_rd_extra_dbg_ms >= 2000) {
        printf("[RD-EXTRA-DBG] sdr=%d n=%d lag0=%d sr_eff=%.1f dop_bin_hz=%.4f notch_bins=%d peak=%.4e at=(r=%d,d=%d) g_norm=%.3e eff_denom=%.2f\n",
               sdr_index, n, lag_direct_raw, sr_eff, dop_bin_hz, notch_half_bins,
               (double)max_val, max_lag, max_dop, g_norm, eff_denom);
        fflush(stdout);
        g_last_rd_extra_dbg_ms = now;
    }

    if (now - g_last_rd_snr_est_dbg_ms >= 2000) {
        double est_ratio = (eff_denom > 1e-12) ? ((double)max_val * eff_denom) : 0.0;
        printf("[DBG-RD-SNR-EST] sdr=%d peak=%.4e eff_denom=%.2f scaled_peak_prod=%.3e at=(r=%d,d=%d)\n",
               sdr_index, (double)max_val, eff_denom, est_ratio, max_lag, max_dop);
        fflush(stdout);
        g_last_rd_snr_est_dbg_ms = now;
    }

    if (now - g_last_rd_norm_dbg_ms >= 2000) {
        printf("[RD-NORM-DBG] sdr=%d g_norm=%.3e ref_rms=%.1f surv_rms=%.1f peak=%.4e at=(%d,%d)\n",
               sdr_index, g_norm, ref_rms, surv_rms, (double)max_val, max_lag, max_dop);
        fflush(stdout);
        g_last_rd_norm_dbg_ms = now;
    }

    if (sdr_index == 1 && (now - g_last_sdr1_mag_dbg_ms >= 2000)) {
        printf("[SDR1-MAG-DBG] sdr=1 exec=%s lag0=%d max_val=%.4e at=(r=%d,d=%d) g_norm=%.3e n=%d\n",
               used_gpu ? "GPU-cuFFT" : "CPU-FFTW", lag_direct_raw, (double)max_val,
               max_lag, max_dop, g_norm, n);
        fflush(stdout);
        g_last_sdr1_mag_dbg_ms = now;
    }

    if (sdr_index == 0 && (now - g_last_rd_dbg_ms >= 2000)) {
        printf("[RD-DBG] sdr=%d exec=%s lag0=%d notch_bins=%d dpc_atten=%.1fdB peak=%.4f (%.3e) ms=%lu\n",
               sdr_index, used_gpu ? "GPU-cuFFT" : "CPU-FFTW",
               lag_direct_raw, notch_half_bins, dpc_attenuation_db, max_val, (double)max_val,
               (unsigned long)(now - t_start));
        fflush(stdout);
        g_last_rd_dbg_ms = now;
    }
}

void find_velocity_for_range_bin(int range_bin, int sdr_index,
                                 const float matrix[LAGS][DOPPLERS],
                                 double* out_velocity) {
    if (!out_velocity) return;
    if (range_bin < 0 || range_bin >= LAGS) { *out_velocity = 0.0; return; }

    double tx_freq_hz = get_tx_freq_hz(sdr_index);
    double c_val = get_light_speed();
    double max_speed_mps = get_configured_max_speed_mps();

    float effective_sample_rate = (float)get_effective_sample_rate();
    float doppler_freq_resolution = effective_sample_rate / DOPPLERS;

    double effective_notch_hz = cfg.doppler_notch_hz;
    int requested_notch_half_bins = (int)ceil(effective_notch_hz / doppler_freq_resolution);
    int notch_half_bins = requested_notch_half_bins;
    bool notch_floor_bound = false;
    bool notch_ceil_bound = false;
    if (notch_half_bins < MIN_NOTCH_HALF_BINS) {
        notch_half_bins = MIN_NOTCH_HALF_BINS;
        notch_floor_bound = true;
    }
    if (notch_half_bins > DOPPLERS / 8) {
        notch_half_bins = DOPPLERS / 8;
        notch_ceil_bound = true;
    }
    {
        DWORD now_n = GetTickCount();
        if (now_n - g_last_vel_dbg_ms >= 2000) {
            printf("[VEL-NOTCH-DBG] sdr=%d doppler_freq_resolution=%.4f requested_hz=%.2f requested_half_bins=%d used_half_bins=%d floor_bound=%d ceil_bound=%d effective_hz=%.2f\n",
                   sdr_index, doppler_freq_resolution, effective_notch_hz,
                   requested_notch_half_bins, notch_half_bins,
                   notch_floor_bound ? 1 : 0, notch_ceil_bound ? 1 : 0,
                   (double)notch_half_bins * doppler_freq_resolution);
            fflush(stdout);
        }
    }

    const int NOTCH_LO = DOPPLERS / 2 - notch_half_bins;
    const int NOTCH_HI = DOPPLERS / 2 + notch_half_bins;

    double max_doppler_hz = (2.0 * max_speed_mps * tx_freq_hz) / c_val;
    int max_doppler_bin_offset = (int)ceil(max_doppler_hz / doppler_freq_resolution);
    if (max_doppler_bin_offset < notch_half_bins + 1) max_doppler_bin_offset = notch_half_bins + 1;

    float max_val = -1.0f;
    int doppler_peak_bin = -1;
    for (int j = 0; j < DOPPLERS; j++) {
        if (j >= NOTCH_LO && j <= NOTCH_HI) continue;
        int dop_offset = abs(j - (DOPPLERS / 2));
        if (dop_offset > max_doppler_bin_offset) continue;
        if (matrix[range_bin][j] > max_val) { max_val = matrix[range_bin][j]; doppler_peak_bin = j; }
    }
    if (doppler_peak_bin != -1) {
        double refined_range_bin = (double)range_bin;
        double refined_doppler_bin = (double)doppler_peak_bin;
        refine_rd_peak_subbin(matrix, range_bin, doppler_peak_bin,
                              &refined_range_bin, &refined_doppler_bin);
        float doppler_shift = (float)((refined_doppler_bin - (DOPPLERS / 2.0)) * (double)doppler_freq_resolution);
        *out_velocity = (doppler_shift * c_val) / (2.0 * tx_freq_hz);
        DWORD now = GetTickCount();
        if (sdr_index == 0 && (now - g_last_vel_dbg_ms >= 2000)) {
            printf("[VEL-DBG] sdr=%d r_bin=%d d_bin=%d(%.2f) fd=%.1fHz v=%.1fm/s\n",
                   sdr_index, range_bin, doppler_peak_bin, refined_doppler_bin,
                   (double)doppler_shift, *out_velocity);
            fflush(stdout);
            g_last_vel_dbg_ms = now;
        }
    } else {
        *out_velocity = 0.0;
    }
}

void compute_fft_windowed(short *xi, short *xq, int n, double *out_magnitude) {
    if (n <= 0) return;
    fftw_complex *in = (fftw_complex*)fftw_malloc(sizeof(fftw_complex) * n);
    fftw_complex *out = (fftw_complex*)fftw_malloc(sizeof(fftw_complex) * n);
    fftw_plan p = fftw_plan_dft_1d(n, in, out, FFTW_FORWARD, FFTW_ESTIMATE);
    for (int i = 0; i < n; i++) {
        double window = 0.5 * (1 - cos(2 * M_PI * i / (n - 1)));
        in[i][0] = (double)xi[i] * window;
        in[i][1] = (double)xq[i] * window;
    }
    fftw_execute(p);
    for (int i = 0; i < n / 2; i++) {
        double mag = sqrt(out[i][0] * out[i][0] + out[i][1] * out[i][1]);
        out_magnitude[i] = isfinite(mag) ? mag : 0.0;
    }
    fftw_destroy_plan(p); fftw_free(in); fftw_free(out);
}