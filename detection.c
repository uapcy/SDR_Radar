// detection.c
#include "detection.h"
#include <stdlib.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <windows.h>
#ifdef _OPENMP
#include <omp.h>
#endif

extern bool use_simulated_data;

#define MAX_CANDIDATES 4096
#define ROW_CFAR_CAP 16
#define COL_CFAR_CAP 16
#define MIN_NOTCH_HALF_BINS 4
#define MIN_PEAK_SNR_LINEAR 1.0
#define MAX_PEAKS_PER_DOPPLER_RIDGE 2

static double g_cfar_noise_floor = 1e-4;
static DWORD  g_last_cfar_dbg_ms = 0;
static DWORD  g_last_col_cfar_dbg_ms = 0;
static DWORD  g_last_col_cfar_win_dbg_ms = 0;
static DWORD  g_last_cfar_fix_dbg_ms = 0;
static DWORD  g_last_cfar_fix2_dbg_ms = 0;
static DWORD  g_last_cfar_fix3_dbg_ms = 0;
static DWORD  g_last_cfar_fix4_dbg_ms = 0;
static DWORD  g_last_cfar_fast_dbg_ms = 0;
static DWORD  g_last_cfar_cand_dbg_ms = 0;
static DWORD  g_last_extra_cfar_dbg_ms = 0;
static DWORD  g_last_os_seq_dbg_ms = 0;
static DWORD  g_last_row_roi_dbg_ms = 0;
static DWORD  g_last_cfar_peak_detail_dbg_ms = 0;
static DWORD  g_last_col_cfar_detail_dbg_ms = 0;
static DWORD  g_last_cfar_extra_detail_dbg_ms = 0;
static DWORD  g_last_cfar_fix5_dbg_ms = 0;
static DWORD  g_last_extra_cfar_2d_dbg_ms = 0;
static DWORD  g_last_omp_best_col_dbg_ms = 0;

int compare_doubles(const void *a, const void *b) {
    double diff = *(double*)a - *(double*)b;
    return (diff > 0) ? 1 : ((diff < 0) ? -1 : 0);
}

static int compare_candidates_desc(const void *a, const void *b) {
    typedef struct { int r; int c; float power; } CandidateTarget;
    const CandidateTarget *ca = (const CandidateTarget*)a;
    const CandidateTarget *cb = (const CandidateTarget*)b;
    if (cb->power > ca->power) return 1;
    if (cb->power < ca->power) return -1;
    return 0;
}

static void sort_doubles_insertion(double *arr, index_t n) {
    for (index_t i = 1; i < n; i++) {
        double key = arr[i];
        index_t j = i;
        while (j > 0 && arr[j - 1] > key) {
            arr[j] = arr[j - 1];
            j--;
        }
        arr[j] = key;
    }
}

static void os_cfar_detection_internal(double *range_profile, index_t length,
                                       index_t eval_start, index_t eval_end,
                                       int dop_notch_lo, int dop_notch_hi,
                                       double threshold_scale,
                                       double percentile_fraction,
                                       index_t *detected_indices, int* target_count) {
    index_t guard_cells = (index_t)cfg.cfar_guard_cells;
    index_t training_cells = (index_t)cfg.cfar_training_cells;

    index_t eff_len = length;
    if (eval_end > eval_start && eval_end <= length) {
        index_t span = eval_end - eval_start;
        if (span < eff_len) eff_len = span;
    }

    if (eff_len < training_cells * 2 + guard_cells * 2 + 1) {
        if (eff_len >= 16) {
            guard_cells = (guard_cells > 1) ? 1 : guard_cells;
            index_t avail_train = (eff_len > guard_cells * 2 + 1) ? ((eff_len - guard_cells * 2 - 1) / 2) : 4;
            if (avail_train < 4) avail_train = 4;
            if (avail_train < training_cells) training_cells = avail_train;
        }
    }

    const double threshold_ratio = pow(10.0, cfg.cfar_threshold_db / 20.0) * threshold_scale;
    const index_t window_size = training_cells * 2 + guard_cells * 2 + 1;
    const index_t max_targets_to_find = (index_t)MAX_TARGETS;

    *target_count = 0;
    if (length < window_size || !range_profile || !detected_indices) return;

    index_t max_train = training_cells * 2;
    if (max_train < 8) max_train = 8;
    double *sorted_window = (double*)malloc(max_train * sizeof(double));
    if (!sorted_window) return;

    const index_t half_window = window_size / 2;
    index_t start_pos = half_window;
    index_t end_pos = (length > half_window) ? length - half_window : 0;
    if (eval_start > start_pos) start_pos = eval_start;
    if (eval_end < end_pos) end_pos = eval_end;

    int seq_train_evals = 0;
    int seq_thr_evals = 0;
    int seq_low_k = 0;
    double sum_noise_est = 0.0;
    double max_noise_est = 0.0;

    for (index_t i = start_pos; i < end_pos; i++) {
        if (dop_notch_lo >= 0 && dop_notch_hi >= dop_notch_lo &&
            (int)i >= dop_notch_lo && (int)i <= dop_notch_hi) {
            continue;
        }

        double cut_val = range_profile[i];
        if (!isfinite(cut_val) || cut_val <= 0.0) continue;

        /* Step A: collect and sort training cells first (excluding Doppler notch bins) */
        index_t k = 0;
        index_t left_start = (i > half_window) ? (i - half_window) : 0;
        index_t left_end = (i > guard_cells) ? (i - guard_cells) : 0;
        index_t right_start = i + guard_cells + 1;
        index_t right_end = (i + half_window + 1 < length) ? (i + half_window + 1) : length;

        for (index_t j = left_start; j < left_end && k < max_train; j++) {
            if (dop_notch_lo >= 0 && dop_notch_hi >= dop_notch_lo &&
                (int)j >= dop_notch_lo && (int)j <= dop_notch_hi) {
                continue;
            }
            double v = range_profile[j];
            if (isfinite(v) && v > 0.0) sorted_window[k++] = v;
        }
        for (index_t j = right_start; j < right_end && k < max_train; j++) {
            if (dop_notch_lo >= 0 && dop_notch_hi >= dop_notch_lo &&
                (int)j >= dop_notch_lo && (int)j <= dop_notch_hi) {
                continue;
            }
            double v = range_profile[j];
            if (isfinite(v) && v > 0.0) sorted_window[k++] = v;
        }

        if (k < 4) {
            seq_low_k++;
            continue;
        }

        if (k > 32) {
            qsort(sorted_window, (size_t)k, sizeof(double), compare_doubles);
        } else {
            sort_doubles_insertion(sorted_window, k);
        }

        index_t stat_idx = (index_t)((double)k * percentile_fraction);
        if (stat_idx >= k) stat_idx = k - 1;
        double noise_estimate = sorted_window[stat_idx];
        seq_train_evals++;

        if (noise_estimate < g_cfar_noise_floor)
            noise_estimate = g_cfar_noise_floor;

        sum_noise_est += noise_estimate;
        if (noise_estimate > max_noise_est) max_noise_est = noise_estimate;

        /* Step B: evaluate threshold after ordered-statistic noise estimate is computed */
        double threshold = noise_estimate * threshold_ratio;
        seq_thr_evals++;
        if (cut_val > threshold && *target_count < (int)max_targets_to_find) {
            detected_indices[*target_count] = i;
            (*target_count)++;
        }
    }

    DWORD now_os = GetTickCount();
    if (now_os - g_last_os_seq_dbg_ms >= 2000) {
        double mean_ne = (seq_train_evals > 0) ? (sum_noise_est / (double)seq_train_evals) : 0.0;
        printf("[DBG-OS-SEQ] len=%zu range=[%zu,%zu) train_evals=%d thr_evals=%d low_k=%d hits=%d floor=%.3e mean_ne=%.3e max_ne=%.3e\n",
               (size_t)length, (size_t)start_pos, (size_t)end_pos,
               seq_train_evals, seq_thr_evals, seq_low_k,
               *target_count, g_cfar_noise_floor, mean_ne, max_noise_est);
        fflush(stdout);
        g_last_os_seq_dbg_ms = now_os;
    }

    free(sorted_window);
}

void os_cfar_detection(double *range_profile, index_t length,
                       index_t *detected_indices, int* target_count) {
    os_cfar_detection_internal(range_profile, length, 0, length, -1, -1,
                               1.0, 0.5, detected_indices, target_count);
}

void detect_targets_2d_cfar(const float matrix[LAGS][DOPPLERS],
                            index_t detected_peaks[MAX_TARGETS][2],
                            int* target_count) {
    DWORD t0 = GetTickCount();
    printf("[CFAR-STEP] enter detect_targets_2d_cfar\n");
    fflush(stdout);

    *target_count = 0;
    if (!matrix || !detected_peaks) return;

    const size_t total_elems = (size_t)LAGS * DOPPLERS;
    double *power_matrix = (double*)malloc(total_elems * sizeof(double));
    bool *row_hits = (bool*)calloc(total_elems, sizeof(bool));
    bool *col_hits = (bool*)calloc(total_elems, sizeof(bool));
    typedef struct { int r; int c; float power; } CandidateTarget;
    CandidateTarget *candidates = (CandidateTarget*)malloc((size_t)MAX_CANDIDATES * sizeof(CandidateTarget));

    if (!power_matrix || !row_hits || !col_hits || !candidates) {
        printf("[CFAR-STEP] malloc failed\n");
        fflush(stdout);
        free(power_matrix); free(row_hits); free(col_hits); free(candidates);
        return;
    }

    const int MIN_RANGE_BIN = 45;
    const int MAX_RANGE_BIN = (LAGS > 47) ? (LAGS - 2) : (LAGS - 1);

    double sr_eff = (double)cfg.sample_rate / (double)DECIMATION_FACTOR;
    double dop_bin_hz = sr_eff / (double)DOPPLERS;
    double effective_notch_hz = cfg.doppler_notch_hz;
    int notch_half_bins = (int)ceil(effective_notch_hz / dop_bin_hz);
    if (notch_half_bins < MIN_NOTCH_HALF_BINS) notch_half_bins = MIN_NOTCH_HALF_BINS;
    if (notch_half_bins > DOPPLERS / 8) notch_half_bins = DOPPLERS / 8;

    const int dop_center = DOPPLERS / 2;
    const int DOPPLER_NOTCH_LO = dop_center - notch_half_bins;
    const int DOPPLER_NOTCH_HI = dop_center + notch_half_bins;

    int max_doppler_bin_offset = DOPPLERS / 2;
    if (dop_bin_hz != 0.0 && cfg.c != 0.0 && cfg.max_speed_mps > 0.0) {
        double max_f = cfg.transmitters[0].freq_hz;
        for (int s = 1; s < MAX_DEVICES; s++) {
            double fs = cfg.transmitters[s].freq_hz;
            if (fs > max_f) max_f = fs;
        }
        double max_dop_hz = (2.0 * cfg.max_speed_mps * max_f) / cfg.c;
        int bins_from_spd = (int)ceil(max_dop_hz / dop_bin_hz) + 1;
        if (bins_from_spd > notch_half_bins + 1 && bins_from_spd < max_doppler_bin_offset) {
            max_doppler_bin_offset = bins_from_spd;
        }
    }

    double global_max = 0.0;
    double sum_valid_pwr = 0.0;
    long cnt_valid_pwr = 0;
#ifdef _OPENMP
    #pragma omp parallel for reduction(max:global_max) reduction(+:sum_valid_pwr,cnt_valid_pwr)
#endif
    for (int idx = 0; idx < (int)total_elems; idx++) {
        int r = idx / DOPPLERS;
        int c = idx % DOPPLERS;
        double v = (double)matrix[r][c];
        if (!isfinite(v) || v < 0.0) v = 0.0;
        power_matrix[idx] = v;
        if (r <= MAX_RANGE_BIN && v > global_max) global_max = v;
        if (r <= MAX_RANGE_BIN && v > 0.0 && abs(c - dop_center) > notch_half_bins && abs(c - dop_center) <= max_doppler_bin_offset) {
            sum_valid_pwr += v;
            cnt_valid_pwr++;
        }
    }

    /* Robust lower-quartile floor estimate to prevent high-clutter / high-gmax floor inflation */
    double p25_floor = 0.0;
    size_t sample_cap = 32768;
    double *floor_samples = (double*)malloc(sample_cap * sizeof(double));
    size_t floor_cnt = 0;
    if (floor_samples) {
        for (int r = MIN_RANGE_BIN; r <= MAX_RANGE_BIN && floor_cnt < sample_cap; r += 2) {
            for (int c = 0; c < DOPPLERS && floor_cnt < sample_cap; c += 8) {
                int off = abs(c - dop_center);
                if (off > notch_half_bins && off <= max_doppler_bin_offset) {
                    double v = power_matrix[(size_t)r * DOPPLERS + c];
                    if (isfinite(v) && v > 0.0) {
                        floor_samples[floor_cnt++] = v;
                    }
                }
            }
        }
        if (floor_cnt >= 16) {
            qsort(floor_samples, floor_cnt, sizeof(double), compare_doubles);
            p25_floor = floor_samples[floor_cnt / 4];
        }
        free(floor_samples);
    }

    double mean_dop_pwr_est = (cnt_valid_pwr > 0) ? (sum_valid_pwr / (double)cnt_valid_pwr) : 0.0;
    int floor_src_mode = 0;
    if (p25_floor > 0.0) {
        if (cnt_valid_pwr > 0 && mean_dop_pwr_est > 0.0 && p25_floor > mean_dop_pwr_est * 1.15) {
            g_cfar_noise_floor = mean_dop_pwr_est * 0.65;
            floor_src_mode = 5;
        } else {
            g_cfar_noise_floor = p25_floor;
            floor_src_mode = 1;
        }
        if (g_cfar_noise_floor < 1e-12) g_cfar_noise_floor = 1e-12;
    } else if (cnt_valid_pwr > 0) {
        g_cfar_noise_floor = mean_dop_pwr_est * 0.25;
        floor_src_mode = 2;
        if (g_cfar_noise_floor < 1e-12) g_cfar_noise_floor = 1e-12;
    } else if (global_max > 0.0) {
        g_cfar_noise_floor = 0.001 * global_max;
        floor_src_mode = 3;
    } else {
        g_cfar_noise_floor = 1e-12;
        floor_src_mode = 4;
    }

    printf("[CFAR-STEP] gmax=%.4e floor=%.2e (%lums) -> row_cfar\n",
           global_max, g_cfar_noise_floor, (unsigned long)(GetTickCount() - t0));
    fflush(stdout);

    int col_lo = dop_center - max_doppler_bin_offset;
    int col_hi = dop_center + max_doppler_bin_offset;
    if (col_lo < 0) col_lo = 0;
    if (col_hi >= DOPPLERS) col_hi = DOPPLERS - 1;

    index_t row_eval_start = (col_lo > 4) ? (index_t)(col_lo - 4) : 0;
    index_t row_eval_end = (col_hi + 5 < DOPPLERS) ? (index_t)(col_hi + 5) : (index_t)DOPPLERS;

    DWORD t_row0 = GetTickCount();
    int total_row_hits = 0;
#ifdef _OPENMP
    #pragma omp parallel for schedule(dynamic) reduction(+:total_row_hits)
#endif
    for (int r = MIN_RANGE_BIN; r <= MAX_RANGE_BIN; r++) {
        index_t cfar_indices[MAX_TARGETS] = {0};
        int cfar_count = 0;
        os_cfar_detection_internal(&power_matrix[(size_t)r * DOPPLERS], DOPPLERS,
                                   row_eval_start, row_eval_end,
                                   DOPPLER_NOTCH_LO, DOPPLER_NOTCH_HI,
                                   1.0, 0.5, cfar_indices, &cfar_count);
        if (cfar_count > ROW_CFAR_CAP) cfar_count = ROW_CFAR_CAP;
        for (int i = 0; i < cfar_count; i++) {
            row_hits[(size_t)r * DOPPLERS + cfar_indices[i]] = true;
            total_row_hits++;
        }
    }
    DWORD row_ms = GetTickCount() - t_row0;

    printf("[CFAR-STEP] row_cfar done (%lums, hits=%d) -> col_cfar\n",
           (unsigned long)(GetTickCount() - t0), total_row_hits);
    fflush(stdout);

    DWORD t_col0 = GetTickCount();
    int total_col_hits = 0;
    int active_cols = 0;
    int skipped_low_cols = 0;
    int skipped_out_of_dop_cols = 0;
    double best_col_val = 0.0;
    int best_col_c = -1, best_col_r = -1;
    const double base_thr_ratio = pow(10.0, cfg.cfar_threshold_db / 20.0);
    const double col_thr_scale = 0.50;
    const double col_thr_ratio = base_thr_ratio * col_thr_scale;
    const double col_min_peak_req = g_cfar_noise_floor * col_thr_ratio * 0.50;
    const double col_os_percentile = 0.25;

#ifdef _OPENMP
    #pragma omp parallel for schedule(dynamic) reduction(+:total_col_hits,active_cols,skipped_low_cols,skipped_out_of_dop_cols)
#endif
    for (int c = 0; c < DOPPLERS; c++) {
        if (c < col_lo || c > col_hi || (c >= DOPPLER_NOTCH_LO && c <= DOPPLER_NOTCH_HI)) {
            skipped_out_of_dop_cols++;
            continue;
        }
        double col_max = 0.0;
        int col_max_r = -1;
        for (int r = MIN_RANGE_BIN; r <= MAX_RANGE_BIN; r++) {
            double v = power_matrix[(size_t)r * DOPPLERS + c];
            if (v > col_max) { col_max = v; col_max_r = r; }
        }
        if (col_max <= col_min_peak_req) {
            skipped_low_cols++;
            continue;
        }
        active_cols++;
#ifdef _OPENMP
        #pragma omp critical(best_col_update)
#endif
        {
            if (col_max > best_col_val) { best_col_val = col_max; best_col_c = c; best_col_r = col_max_r; }
        }

        double temp_col[LAGS];
        for (int r = 0; r < LAGS; r++) {
            temp_col[r] = (r >= MIN_RANGE_BIN && r <= MAX_RANGE_BIN) ? power_matrix[(size_t)r * DOPPLERS + c] : 0.0;
        }
        index_t cfar_indices[MAX_TARGETS] = {0};
        int cfar_count = 0;
        /* Use 25th-percentile OS-CFAR along range columns so extended range ridges do not self-mask */
        os_cfar_detection_internal(temp_col, (index_t)(MAX_RANGE_BIN + 1),
                                   (index_t)MIN_RANGE_BIN, (index_t)(MAX_RANGE_BIN + 1),
                                   -1, -1, col_thr_scale, col_os_percentile,
                                   cfar_indices, &cfar_count);
        if (cfar_count > COL_CFAR_CAP) cfar_count = COL_CFAR_CAP;
        for (int i = 0; i < cfar_count; i++) {
            col_hits[(size_t)cfar_indices[i] * DOPPLERS + c] = true;
            total_col_hits++;
        }
    }
    DWORD col_ms = GetTickCount() - t_col0;

    DWORD now_col = GetTickCount();
    if (now_col - g_last_omp_best_col_dbg_ms >= 2000) {
        printf("[CFAR-OMP-BESTCOL-DBG] best_col=(r=%d,c=%d,v=%.4e) active_cols=%d col_ms=%lu\n",
               best_col_r, best_col_c, best_col_val, active_cols, (unsigned long)col_ms);
        fflush(stdout);
        g_last_omp_best_col_dbg_ms = now_col;
    }

    if (now_col - g_last_col_cfar_dbg_ms >= 2000) {
        printf("[COL-CFAR-DBG] gmax=%.4e floor=%.2e thr_ratio=%.3f active_cols=%d best_col=(r=%d,c=%d,v=%.4e) hits=%d\n",
               global_max, g_cfar_noise_floor, col_thr_ratio, active_cols,
               best_col_r, best_col_c, best_col_val, total_col_hits);
        fflush(stdout);
        g_last_col_cfar_dbg_ms = now_col;
    }

    if (now_col - g_last_col_cfar_detail_dbg_ms >= 2000) {
        double snr_over_floor = (g_cfar_noise_floor > 1e-18) ? (best_col_val / g_cfar_noise_floor) : 0.0;
        printf("[DBG-COL-CFAR-DETAIL] col_lo=%d col_hi=%d skipped_low=%d active=%d best_v=%.3e floor=%.3e best_snr_x=%.2f hits=%d\n",
               col_lo, col_hi, skipped_low_cols, active_cols, best_col_val,
               g_cfar_noise_floor, snr_over_floor, total_col_hits);
        fflush(stdout);
        g_last_col_cfar_detail_dbg_ms = now_col;
    }

    if (now_col - g_last_col_cfar_win_dbg_ms >= 2000 && best_col_c >= 0 && best_col_r >= 0) {
        index_t gc = (index_t)cfg.cfar_guard_cells;
        index_t tc = (index_t)cfg.cfar_training_cells;
        if ((index_t)LAGS < tc * 2 + gc * 2 + 1 && LAGS >= 32) {
            gc = 2;
            tc = ((index_t)LAGS - 5) / 4;
            if (tc < 4) tc = 4;
        }
        const index_t ws = tc * 2 + gc * 2 + 1;
        const index_t hw = ws / 2;
        index_t mt = tc * 2;
        if (mt < 8) mt = 8;
        double *win_buf = (double*)malloc(mt * sizeof(double));
        if (win_buf) {
            index_t idx_r = (index_t)best_col_r;
            index_t k = 0;
            index_t ls = (idx_r > hw) ? (idx_r - hw) : 0;
            index_t le = (idx_r > gc) ? (idx_r - gc) : 0;
            index_t rs = idx_r + gc + 1;
            index_t re = (idx_r + hw + 1 < (index_t)LAGS) ? (idx_r + hw + 1) : (index_t)LAGS;

            for (index_t j = ls; j < le && k < mt; j++) {
                double v = (j >= (index_t)MIN_RANGE_BIN && (int)j <= MAX_RANGE_BIN) ? power_matrix[(size_t)j * DOPPLERS + best_col_c] : 0.0;
                if (v > 0.0) win_buf[k++] = v;
            }
            for (index_t j = rs; j < re && k < mt; j++) {
                double v = (j >= (index_t)MIN_RANGE_BIN && (int)j <= MAX_RANGE_BIN) ? power_matrix[(size_t)j * DOPPLERS + best_col_c] : 0.0;
                if (v > 0.0) win_buf[k++] = v;
            }
            double med = 0.0;
            if (k > 0) {
                qsort(win_buf, (size_t)k, sizeof(double), compare_doubles);
                index_t p_idx = (index_t)((double)k * col_os_percentile);
                if (p_idx >= k) p_idx = k - 1;
                med = win_buf[p_idx];
            }
            double req_thr = ((med < g_cfar_noise_floor) ? g_cfar_noise_floor : med) * col_thr_ratio;
            printf("[COL-CFAR-WIN-DBG] c=%d r=%d v=%.4e k=%zu med=%.4e req_thr=%.4e pass=%d\n",
                   best_col_c, best_col_r, best_col_val, (size_t)k, med, req_thr,
                   (best_col_val > req_thr && k >= 4) ? 1 : 0);
            fflush(stdout);
            free(win_buf);
            g_last_col_cfar_win_dbg_ms = now_col;
        }
    }

    printf("[CFAR-STEP] col_cfar done (%lums, hits=%d) -> candidates\n",
           (unsigned long)(GetTickCount() - t0), total_col_hits);
    fflush(stdout);

    double min_snr_ratio = base_thr_ratio * MIN_PEAK_SNR_LINEAR;
    bool sparse_col_hits = (total_row_hits > 0 && total_col_hits > 0 && total_col_hits < 4);
    bool require_both_nb = (total_row_hits > 0 && total_col_hits > 0 && !sparse_col_hits);
    bool allow_row_only_fallback = (total_row_hits > 0 && (total_col_hits == 0 || sparse_col_hits));
    bool allow_col_only_fallback = (total_row_hits == 0 && total_col_hits > 0);

    int candidate_count = 0;
    int skip_snr = 0, skip_neigh = 0, skip_locmax = 0;
    int skip_notch_rng = 0;
    int pass_both_nb = 0, pass_single_nb = 0;
    int edge_r_evals = 0;
    int plateau_kept_cnt = 0;
    int r_max_c_cnt = 0;
    int r_max_roi_best_cnt = 0;
    int nb_ok_above_snr_cnt = 0;
    int lm_rejected_above_snr_cnt = 0;
    double active_eff_snr_req_used = g_cfar_noise_floor * min_snr_ratio;

    /* Per-frame diagnostic trackers to expose exact rejection causes when peaks=0 */
    int roi_best_r = -1, roi_best_c = -1;
    double roi_best_val = -1.0;
    bool roi_best_row_nb = false, roi_best_col_nb = false;
    double roi_best_nb3_max = -1.0;

    int nb_best_r = -1, nb_best_c = -1;
    double nb_best_val = -1.0;
    double nb_best_nb3_max = -1.0;

    int any_nb_best_r = -1, any_nb_best_c = -1;
    double any_nb_best_val = -1.0;

    for (int r = MIN_RANGE_BIN; r <= MAX_RANGE_BIN && candidate_count < MAX_CANDIDATES; r++) {
        bool is_range_edge = (r == MIN_RANGE_BIN || r == MAX_RANGE_BIN);
        for (int c = 0; c < DOPPLERS && candidate_count < MAX_CANDIDATES; c++) {
            int dop_offset = abs(c - dop_center);
            if ((c >= DOPPLER_NOTCH_LO && c <= DOPPLER_NOTCH_HI) || dop_offset > max_doppler_bin_offset) {
                skip_notch_rng++;
                continue;
            }

            double cell_val = (double)matrix[r][c];
            double eff_snr_req = g_cfar_noise_floor * min_snr_ratio;
            if ((allow_row_only_fallback || allow_col_only_fallback) && !require_both_nb) {
                eff_snr_req = g_cfar_noise_floor * min_snr_ratio;
            }
            active_eff_snr_req_used = eff_snr_req;

            bool has_row_neighborhood = false;
            bool has_col_neighborhood = false;

            for (int dr = -3; dr <= 3; dr++) {
                int nr = r + dr;
                if (nr >= 0 && nr <= MAX_RANGE_BIN && row_hits[(size_t)nr * DOPPLERS + c]) { has_row_neighborhood = true; break; }
            }
            for (int dc = -3; dc <= 3; dc++) {
                int nc = c + dc;
                if (nc >= 0 && nc < DOPPLERS && col_hits[(size_t)r * DOPPLERS + nc]) { has_col_neighborhood = true; break; }
            }

            bool passes_nb_rule = false;
            if (require_both_nb) {
                passes_nb_rule = (has_row_neighborhood && has_col_neighborhood);
            } else if (allow_row_only_fallback) {
                passes_nb_rule = (has_row_neighborhood || has_col_neighborhood);
            } else if (allow_col_only_fallback) {
                passes_nb_rule = has_col_neighborhood;
            } else {
                passes_nb_rule = (has_row_neighborhood || has_col_neighborhood);
            }

            if (isfinite(cell_val) && cell_val > roi_best_val) {
                roi_best_val = cell_val;
                roi_best_r = r;
                roi_best_c = c;
                roi_best_row_nb = has_row_neighborhood;
                roi_best_col_nb = has_col_neighborhood;
                double mx3 = -1.0;
                for (int dr = -1; dr <= 1; dr++) {
                    int nr = r + dr;
                    if (nr < 0 || nr >= LAGS) continue;
                    for (int dc = -1; dc <= 1; dc++) {
                        int nc = c + dc;
                        if (nc < 0 || nc >= DOPPLERS || (dr == 0 && dc == 0)) continue;
                        double v3 = (double)matrix[nr][nc];
                        if (v3 > mx3) mx3 = v3;
                    }
                }
                roi_best_nb3_max = mx3;
            }

            if ((has_row_neighborhood || has_col_neighborhood) && isfinite(cell_val) && cell_val > any_nb_best_val) {
                any_nb_best_val = cell_val;
                any_nb_best_r = r;
                any_nb_best_c = c;
            }

            if (passes_nb_rule && isfinite(cell_val) && cell_val > nb_best_val) {
                nb_best_val = cell_val;
                nb_best_r = r;
                nb_best_c = c;
                double mx3 = -1.0;
                for (int dr = -1; dr <= 1; dr++) {
                    int nr = r + dr;
                    if (nr < 0 || nr >= LAGS) continue;
                    for (int dc = -1; dc <= 1; dc++) {
                        int nc = c + dc;
                        if (nc < 0 || nc >= DOPPLERS || (dr == 0 && dc == 0)) continue;
                        double v3 = (double)matrix[nr][nc];
                        if (v3 > mx3) mx3 = v3;
                    }
                }
                nb_best_nb3_max = mx3;
            }

            if (!isfinite(cell_val) || cell_val < eff_snr_req) {
                skip_snr++;
                continue;
            }

            if (!passes_nb_rule) {
                skip_neigh++;
                continue;
            }

            nb_ok_above_snr_cnt++;
            if (r == MAX_RANGE_BIN) r_max_c_cnt++;

            if (has_row_neighborhood && has_col_neighborhood) pass_both_nb++;
            else pass_single_nb++;

            /* Non-strict 3x3 peak check: only reject if a neighbor has strictly greater power */
            bool is_local_max = true;
            bool has_equal_neighbor = false;
            for (int dr = -1; dr <= 1 && is_local_max; dr++) {
                int nr = r + dr;
                if (nr < 0 || nr >= LAGS) continue;
                for (int dc = -1; dc <= 1; dc++) {
                    int nc = c + dc;
                    if (nc < 0 || nc >= DOPPLERS || (dr == 0 && dc == 0)) continue;
                    double nb_val = (double)matrix[nr][nc];
                    if (nb_val > cell_val) {
                        is_local_max = false;
                        break;
                    } else if (nb_val == cell_val) {
                        has_equal_neighbor = true;
                    }
                }
            }
            if (is_range_edge && is_local_max) {
                edge_r_evals++;
            }
            if (!is_local_max) {
                skip_locmax++;
                lm_rejected_above_snr_cnt++;
                continue;
            }
            if (has_equal_neighbor) {
                plateau_kept_cnt++;
            }

            candidates[candidate_count].r = r;
            candidates[candidate_count].c = c;
            candidates[candidate_count].power = matrix[r][c];
            candidate_count++;
        }
    }

    if (roi_best_r == MAX_RANGE_BIN) r_max_roi_best_cnt = 1;

    if (candidate_count > 1) {
        qsort(candidates, (size_t)candidate_count, sizeof(CandidateTarget), compare_candidates_desc);
    }

    int out_peaks = 0;
    int skipped_ridge_cap = 0;
    for (int i = 0; i < candidate_count && out_peaks < MAX_TARGETS; i++) {
        int same_dop_cnt = 0;
        bool too_close_2d = false;
        for (int j = 0; j < out_peaks; j++) {
            int dr_abs = abs((int)detected_peaks[j][0] - candidates[i].r);
            int dc_abs = abs((int)detected_peaks[j][1] - candidates[i].c);
            if (dc_abs <= 2) {
                same_dop_cnt++;
            }
            if (dr_abs <= 2 && dc_abs <= 2) {
                too_close_2d = true;
                break;
            }
        }
        if (too_close_2d || same_dop_cnt >= MAX_PEAKS_PER_DOPPLER_RIDGE) {
            skipped_ridge_cap++;
            continue;
        }
        detected_peaks[out_peaks][0] = candidates[i].r;
        detected_peaks[out_peaks][1] = candidates[i].c;
        out_peaks++;
    }
    *target_count = out_peaks;

    DWORD now = GetTickCount();

    /* Unthrottled per-frame CFAR diagnostic lines so every frame's failure/success mode is visible */
    const char *roi_reason = "OK";
    if (roi_best_r < 0) roi_reason = "NO_ROI_CELL";
    else if (roi_best_val < active_eff_snr_req_used) roi_reason = "FAIL_SNR";
    else if (require_both_nb && !(roi_best_row_nb && roi_best_col_nb)) roi_reason = "FAIL_NEIGH_BOTH";
    else if (!require_both_nb && !(roi_best_row_nb || roi_best_col_nb)) roi_reason = "FAIL_NEIGH_SINGLE";
    else if (roi_best_nb3_max > roi_best_val) roi_reason = "FAIL_LOCMAX";

    const char *nb_reason = "OK";
    if (nb_best_r < 0) nb_reason = "NO_NB_CELL";
    else if (nb_best_val < active_eff_snr_req_used) nb_reason = "FAIL_SNR";
    else if (nb_best_nb3_max > nb_best_val) nb_reason = "FAIL_LOCMAX";

    printf("[CFAR-FRAME-DBG] fmode=%d p25=%.3e mean_dop=%.3e gmax=%.3e eff_req=%.3e req_both=%d r_hits=%d c_hits=%d skip(snr=%d,nb=%d,lm=%d) pass_nb=(both=%d,single=%d) cands=%d peaks=%d\n",
           floor_src_mode, p25_floor, mean_dop_pwr_est, global_max, active_eff_snr_req_used,
           require_both_nb ? 1 : 0, total_row_hits, total_col_hits,
           skip_snr, skip_neigh, skip_locmax, pass_both_nb, pass_single_nb,
           candidate_count, *target_count);
    printf("[CFAR-TOP-NB-DBG] roi_best=(r=%d,c=%d,v=%.3e,rnb=%d,cnb=%d,nb3=%.3e,why=%s) nb_best=(r=%d,c=%d,v=%.3e,nb3=%.3e,why=%s) any_nb=(r=%d,c=%d,v=%.3e)\n",
           roi_best_r, roi_best_c, roi_best_val, roi_best_row_nb ? 1 : 0, roi_best_col_nb ? 1 : 0,
           roi_best_nb3_max, roi_reason,
           nb_best_r, nb_best_c, nb_best_val, nb_best_nb3_max, nb_reason,
           any_nb_best_r, any_nb_best_c, any_nb_best_val);
    printf("[CFAR-EXTRA-FRAME-DBG] nb_ok_snr=%d lm_rej_snr=%d rmax_cands=%d rmax_roi=%d col_hi_v=%.3e plateau=%d ridge_skip=%d\n",
           nb_ok_above_snr_cnt, lm_rejected_above_snr_cnt, r_max_c_cnt, r_max_roi_best_cnt,
           best_col_val, plateau_kept_cnt, skipped_ridge_cap);
    fflush(stdout);

    printf("[CFAR-STEP] done (%lums, peaks=%d)\n",
           (unsigned long)(now - t0), *target_count);
    fflush(stdout);

    if (now - g_last_extra_cfar_2d_dbg_ms >= 2000) {
        printf("[EXTRA-CFAR-DBG] floor_mode=%d p25=%.3e mean_dop=%.3e gmax=%.3e eff_req=%.3e plateau_kept=%d ridge_skip=%d\n",
               floor_src_mode, p25_floor, mean_dop_pwr_est, global_max,
               active_eff_snr_req_used, plateau_kept_cnt, skipped_ridge_cap);
        fflush(stdout);
        g_last_extra_cfar_2d_dbg_ms = now;
    }

    if (now - g_last_cfar_fix5_dbg_ms >= 2000) {
        printf("[CFAR-FIX5-DBG] allow_row_fb=%d allow_col_fb=%d edge_r_evals=%d col_thr_ratio=%.3f cands=%d peaks=%d\n",
               allow_row_only_fallback ? 1 : 0,
               allow_col_only_fallback ? 1 : 0,
               edge_r_evals,
               col_thr_ratio,
               candidate_count,
               *target_count);
        fflush(stdout);
        g_last_cfar_fix5_dbg_ms = now;
    }

    if (now - g_last_cfar_extra_detail_dbg_ms >= 2000) {
        double mean_dop_pwr = (cnt_valid_pwr > 0) ? (sum_valid_pwr / (double)cnt_valid_pwr) : 0.0;
        printf("[DBG-CFAR-EXTRA-DETAIL] samples=%zu mean_dop_pwr=%.3e p25=%.3e thr_db=%.1f ratio=%.3f ridge_skip=%d\n",
               floor_cnt, mean_dop_pwr, p25_floor, cfg.cfar_threshold_db, base_thr_ratio, skipped_ridge_cap);
        fflush(stdout);
        g_last_cfar_extra_detail_dbg_ms = now;
    }

    if (now - g_last_row_roi_dbg_ms >= 2000) {
        printf("[DBG-CFAR-ROW-ROI] r_range=[%d..%d] dop_range=[%zu..%zu) row_ms=%lu col_ms=%lu row_hits=%d col_hits=%d\n",
               MIN_RANGE_BIN, MAX_RANGE_BIN, (size_t)row_eval_start, (size_t)row_eval_end,
               (unsigned long)row_ms, (unsigned long)col_ms, total_row_hits, total_col_hits);
        fflush(stdout);
        g_last_row_roi_dbg_ms = now;
    }

    if (now - g_last_extra_cfar_dbg_ms >= 2000) {
        double mean_dop_ref = (cnt_valid_pwr > 0) ? ((sum_valid_pwr / (double)cnt_valid_pwr) * 0.25) : 0.0;
        printf("[DBG-CFAR-FLOOR-P25] p25_floor=%.3e mean_025_ref=%.3e active_floor=%.3e row_fb=%d gmax=%.3e\n",
               p25_floor, mean_dop_ref, g_cfar_noise_floor, allow_row_only_fallback ? 1 : 0, global_max);
        fflush(stdout);
        g_last_extra_cfar_dbg_ms = now;
    }

    if (now - g_last_cfar_cand_dbg_ms >= 2000) {
        double c0_pwr = (candidate_count > 0) ? (double)candidates[0].power : 0.0;
        int c0_r = (candidate_count > 0) ? candidates[0].r : -1;
        int c0_c = (candidate_count > 0) ? candidates[0].c : -1;
        printf("[DBG-CFAR-CAND] req_both=%d cands=%d peaks=%d c0=(r=%d,c=%d,p=%.3e) floor=%.3e\n",
               require_both_nb ? 1 : 0, candidate_count, *target_count, c0_r, c0_c, c0_pwr, g_cfar_noise_floor);
        fflush(stdout);
        g_last_cfar_cand_dbg_ms = now;
    }

    if (now - g_last_cfar_fast_dbg_ms >= 2000) {
        printf("[CFAR-FAST-DBG] skipped_dop_cols=%d active_cols=%d floor=%.2e row_ms=%lu col_ms=%lu\n",
               skipped_out_of_dop_cols, active_cols, g_cfar_noise_floor,
               (unsigned long)row_ms, (unsigned long)col_ms);
        fflush(stdout);
        g_last_cfar_fast_dbg_ms = now;
    }

    if (now - g_last_cfar_dbg_ms >= 2000) {
        int top_r = (*target_count > 0) ? (int)detected_peaks[0][0] : -1;
        int top_c = (*target_count > 0) ? (int)detected_peaks[0][1] : -1;
        printf("[CFAR-DBG] gmax=%.4f floor=%.2e row_hits=%d col_hits=%d skip(snr=%d,nb=%d,lm=%d) cands=%d peaks=%d top=(r=%d,c=%d) ms=%lu\n",
               global_max, g_cfar_noise_floor, total_row_hits, total_col_hits,
               skip_snr, skip_neigh, skip_locmax, candidate_count, *target_count,
               top_r, top_c, (unsigned long)(now - t0));
        fflush(stdout);
        g_last_cfar_dbg_ms = now;
    }

    if (now - g_last_cfar_fix_dbg_ms >= 2000) {
        printf("[CFAR-FIX-DBG] row_ms=%lu col_ms=%lu total_ms=%lu min_snr_thr=%.3e max_dop_bin_off=%d peaks=%d\n",
               (unsigned long)row_ms, (unsigned long)col_ms, (unsigned long)(now - t0),
               g_cfar_noise_floor * min_snr_ratio, max_doppler_bin_offset, *target_count);
        fflush(stdout);
        g_last_cfar_fix_dbg_ms = now;
    }

    if (now - g_last_cfar_fix2_dbg_ms >= 2000) {
        printf("[CFAR-FIX2-DBG] skipped_low_cols=%d active_cols=%d both_nb=%d single_nb=%d cands=%d peaks=%d\n",
               skipped_low_cols, active_cols, pass_both_nb, pass_single_nb, candidate_count, *target_count);
        fflush(stdout);
        g_last_cfar_fix2_dbg_ms = now;
    }

    if (now - g_last_cfar_fix3_dbg_ms >= 2000) {
        printf("[CFAR-FIX3-DBG] col_cut=%.3e skipped_low_cols=%d active_cols=%d row_ms=%lu col_ms=%lu peaks=%d\n",
               col_min_peak_req, skipped_low_cols, active_cols,
               (unsigned long)row_ms, (unsigned long)col_ms, *target_count);
        fflush(stdout);
        g_last_cfar_fix3_dbg_ms = now;
    }

    if (now - g_last_cfar_fix4_dbg_ms >= 2000) {
        printf("[CFAR-FIX4-DBG] notch_lo=%d notch_hi=%d skip_notch_rng=%d pass_single=%d peaks=%d\n",
               DOPPLER_NOTCH_LO, DOPPLER_NOTCH_HI, skip_notch_rng, pass_single_nb, *target_count);
        fflush(stdout);
        g_last_cfar_fix4_dbg_ms = now;
    }

    if (now - g_last_cfar_peak_detail_dbg_ms >= 2000) {
        int p0_r = (*target_count > 0) ? (int)detected_peaks[0][0] : -1;
        int p0_c = (*target_count > 0) ? (int)detected_peaks[0][1] : -1;
        double p0_v = (p0_r >= 0 && p0_c >= 0) ? (double)matrix[p0_r][p0_c] : 0.0;
        double p0_lin_snr = (g_cfar_noise_floor > 1e-18) ? (p0_v / g_cfar_noise_floor) : 0.0;
        printf("[DBG-CFAR-PEAK-DETAIL] peaks=%d p0=(r=%d,c=%d,val=%.3e,lin_snr=%.2f) floor=%.3e eff_req=%.3e\n",
               *target_count, p0_r, p0_c, p0_v, p0_lin_snr,
               g_cfar_noise_floor, g_cfar_noise_floor * min_snr_ratio);
        fflush(stdout);
        g_last_cfar_peak_detail_dbg_ms = now;
    }

    free(power_matrix);
    free(row_hits);
    free(col_hits);
    free(candidates);
}