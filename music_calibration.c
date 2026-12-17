// music_calibration.c - Direct-path TX azimuth calibration for MUSIC DOA (Coherent Single-Frequency)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <cJSON.h>

#include "globals.h"
#include "music_calibration.h"
#include "MUSIC_algorithm.h"
#include "Geodetic_ECEF.h"
#include "ambiguity.h"   /* direct_path_lag_raw, get_effective_sample_rate, refine_rd_peak_subbin */

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Quality gate for range-bias calibration.
 * A frame is accepted only if the correlation peak is within
 * CALIB_RANGE_MAX_LAG_DELTA samples of the geometric lag AND
 * max_corr is at least CALIB_RANGE_MIN_MAX_CORR.
 * Frames that fail are skipped; if too few pass, calibration fails. */
#define CALIB_RANGE_MAX_LAG_DELTA    20      /* samples; 20 @ 1.5 MSPS = 4 km */
#define CALIB_RANGE_MIN_MAX_CORR     0.30    /* normalized correlation, 0..1 */
#define CALIB_RANGE_MIN_VALID_FRAMES 3       /* need at least this many good frames */

extern int sdr_manager_retune_all(double target_freq_hz);
extern int sdr_manager_restore_tx_freqs(void);

typedef struct {
    bool valid;
    double az_true_deg;
    double az_music_deg;
    double offset_deg;
    double freq_hz;
} SdrCalibRecord;

static SdrCalibRecord g_sdr_calib[MAX_DEVICES];
static bool g_calib_loaded = false;
static DWORD g_last_cal_dbg_ms = 0;
static DWORD g_last_cal_range_dbg_ms = 0;
static DWORD g_last_cal_range_frame_dbg_ms = 0;

static double wrap_deg_360(double deg) {
    double r = fmod(deg, 360.0);
    if (r < 0.0) r += 360.0;
    return r;
}

static double wrap_deg_180(double deg) {
    double r = fmod(deg + 180.0, 360.0);
    if (r < 0.0) r += 360.0;
    return r - 180.0;
}

static double compute_true_tx_azimuth_deg(int tx_index) {
    double rx_ecef[3], tx_ecef[3];
    lla_to_ecef(cfg.sdr_position.lat, cfg.sdr_position.lon, cfg.sdr_position.height,
                &rx_ecef[0], &rx_ecef[1], &rx_ecef[2]);
    lla_to_ecef(cfg.transmitters[tx_index].lat, cfg.transmitters[tx_index].lon, cfg.transmitters[tx_index].height,
                &tx_ecef[0], &tx_ecef[1], &tx_ecef[2]);

    double dx = tx_ecef[0] - rx_ecef[0];
    double dy = tx_ecef[1] - rx_ecef[1];
    double dz = tx_ecef[2] - rx_ecef[2];

    double lat_rad = deg2rad(cfg.sdr_position.lat);
    double lon_rad = deg2rad(cfg.sdr_position.lon);

    double sin_lat = sin(lat_rad), cos_lat = cos(lat_rad);
    double sin_lon = sin(lon_rad), cos_lon = cos(lon_rad);

    double east  = -sin_lon * dx + cos_lon * dy;
    double north = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz;

    return wrap_deg_360(rad2deg(atan2(east, north)));
}

static double compute_true_tx_range_m(int tx_index) {
    double rx_ecef[3], tx_ecef[3];
    lla_to_ecef(cfg.sdr_position.lat, cfg.sdr_position.lon, cfg.sdr_position.height,
                &rx_ecef[0], &rx_ecef[1], &rx_ecef[2]);
    lla_to_ecef(cfg.transmitters[tx_index].lat, cfg.transmitters[tx_index].lon, cfg.transmitters[tx_index].height,
                &tx_ecef[0], &tx_ecef[1], &tx_ecef[2]);
    double dx = tx_ecef[0] - rx_ecef[0];
    double dy = tx_ecef[1] - rx_ecef[1];
    double dz = tx_ecef[2] - rx_ecef[2];
    return sqrt(dx * dx + dy * dy + dz * dz);
}

static int sync_calibration_to_pradar_json(const char *pradar_path) {
    if (!pradar_path) pradar_path = "PRadar.json";

    FILE *fp = fopen(pradar_path, "r");
    if (!fp) {
        printf("[CALIB-WARN] Could not open '%s' for calibration sync\n", pradar_path);
        fflush(stdout);
        return -1;
    }

    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz <= 0 || sz > 4194304) {
        fclose(fp);
        printf("[CALIB-WARN] Invalid file size for '%s'\n", pradar_path);
        fflush(stdout);
        return -1;
    }

    char *buf = (char *)malloc((size_t)sz + 1);
    if (!buf) {
        fclose(fp);
        return -1;
    }
    size_t nread = fread(buf, 1, (size_t)sz, fp);
    fclose(fp);
    buf[nread] = '\0';

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) {
        printf("[CALIB-WARN] Failed to parse '%s' for calibration sync\n", pradar_path);
        fflush(stdout);
        return -1;
    }

    cJSON *j_az_off = cJSON_GetObjectItem(root, "music_az_offset_deg");
    if (cJSON_IsNumber(j_az_off)) {
        cJSON_ReplaceItemInObject(root, "music_az_offset_deg", cJSON_CreateNumber(cfg.music_az_offset_deg));
    } else {
        cJSON_AddNumberToObject(root, "music_az_offset_deg", cfg.music_az_offset_deg);
    }

    cJSON *tx_arr = cJSON_GetObjectItem(root, "transmitters");
    if (cJSON_IsArray(tx_arr)) {
        int cnt = cJSON_GetArraySize(tx_arr);
        for (int i = 0; i < cnt && i < MAX_DEVICES; i++) {
            cJSON *tx_item = cJSON_GetArrayItem(tx_arr, i);
            if (!cJSON_IsObject(tx_item)) continue;
            cJSON *j_rb = cJSON_GetObjectItem(tx_item, "range_bias_m");
            if (cJSON_IsNumber(j_rb)) {
                cJSON_ReplaceItemInObject(tx_item, "range_bias_m", cJSON_CreateNumber(cfg.transmitters[i].range_bias_m));
            } else {
                cJSON_AddNumberToObject(tx_item, "range_bias_m", cfg.transmitters[i].range_bias_m);
            }
        }
    }

    char *out_str = cJSON_Print(root);
    cJSON_Delete(root);
    if (!out_str) {
        return -1;
    }

    char tmp_path[MAX_PATH];
    snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", pradar_path);

    FILE *out_fp = fopen(tmp_path, "w");
    if (!out_fp) {
        free(out_str);
        printf("[CALIB-WARN] Failed to open temp file '%s'\n", tmp_path);
        fflush(stdout);
        return -1;
    }
    fputs(out_str, out_fp);
    fclose(out_fp);
    free(out_str);

    if (MoveFileExA(tmp_path, pradar_path, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) == 0) {
        remove(pradar_path);
        if (rename(tmp_path, pradar_path) != 0) {
            remove(tmp_path);
            printf("[CALIB-WARN] Failed to replace '%s' with updated calibration\n", pradar_path);
            fflush(stdout);
            return -1;
        }
    }

    printf("[CALIB-INFO] Synced calibration to %s (music_az_offset_deg=%.2f)\n",
           pradar_path, cfg.music_az_offset_deg);
    fflush(stdout);
    return 0;
}

int calibrate_music_offset(int tx_index, int num_frames,
                           double *out_offset,
                           double *out_az_music,
                           double *out_az_true) {
    if (tx_index < 0 || tx_index >= MAX_DEVICES) {
        printf("[CALIB-ERR] Invalid tx_index=%d (must be 0..%d)\n", tx_index, MAX_DEVICES - 1);
        fflush(stdout);
        return -1;
    }

    if (num_frames <= 0) num_frames = 20;

    double target_freq_hz = cfg.transmitters[tx_index].freq_hz;
    if (!isfinite(target_freq_hz) || target_freq_hz <= 0.0) {
        printf("[CALIB-ERR] TX %d has invalid freq_hz=%.2f\n", tx_index, target_freq_hz);
        fflush(stdout);
        return -1;
    }

    double az_true = compute_true_tx_azimuth_deg(tx_index);
    printf("[CALIB-INFO] Calibrating MUSIC offset for TX %d (Serial=%s, Freq=%.3f MHz, TrueAz=%.2f deg, Frames=%d)\n",
           tx_index, cfg.transmitters[tx_index].serial,
           target_freq_hz / 1e6,
           az_true, num_frames);
    fflush(stdout);

    /* Step 1: Coherently retune ALL active SDRs to TX[tx_index] frequency so all 6 channels
     * observe the exact same CW/DVB-T wavefront without cross-frequency phase corruption */
    bool retuned = false;
    if (!use_simulated_data) {
        if (sdr_manager_retune_all(target_freq_hz) != 0) {
            printf("[CALIB-ERR] Failed to coherently retune all SDRs to %.3f MHz for TX %d\n",
                   target_freq_hz / 1e6, tx_index);
            fflush(stdout);
            return -1;
        }
        retuned = true;
    }

    /* Step 2: Recompute steering vectors for this exact TX frequency */
    precompute_steering_vectors_for_freq(target_freq_hz);

    /* Step 3: Wait for fresh post-retune samples on all started SDRs */
    int wait_ms = 0;
    while (wait_ms < 5000 && running) {
        EnterCriticalSection(&cs);
        bool ready = data_is_valid;
        LeaveCriticalSection(&cs);
        if (ready) break;
        Sleep(25);
        wait_ms += 25;
    }

    /* Settle PLL / ring buffer fill for one full MAX_SAMPLES window */
    Sleep(150);

    static double az_spec[360];
    static double el_spec[90];

    double sin_sum = 0.0;
    double cos_sum = 0.0;
    int valid_frames = 0;
    int n_samples = (MAX_SAMPLES < DOPPLER_INTEGRATION_LEN) ? MAX_SAMPLES : DOPPLER_INTEGRATION_LEN;

    for (int f = 0; f < num_frames && running; f++) {
        if (f > 0) Sleep(50);

        EnterCriticalSection(&cs);
        bool ok = data_is_valid;
        LeaveCriticalSection(&cs);
        if (!ok) {
            printf("[CALIB-DBG] TX %d frame %d/%d skipped (data_is_valid=0)\n", tx_index, f + 1, num_frames);
            fflush(stdout);
            continue;
        }

        music_algorithm(xi_all, xq_all, n_samples, az_spec, el_spec);

        int best_az = 0;
        double best_p = -1.0;
        double sum_p = 0.0;
        for (int a = 0; a < 360; a++) {
            sum_p += az_spec[a];
            if (az_spec[a] > best_p) {
                best_p = az_spec[a];
                best_az = a;
            }
        }
        double mean_p = sum_p / 360.0;
        double peak_ratio = (mean_p > 1e-12) ? (best_p / mean_p) : 0.0;

        /* Per-frame offset logging for UKF measurement-noise estimation (item 4).
         * Do not circular-mean here; the per-frame value is what feeds sigma_az. */
        double frame_offset_deg = wrap_deg_180(az_true - (double)best_az);

        printf("[CALIB-FRAME-DBG] TX %d frame %d/%d freq=%.3fMHz peak_az=%d deg P=%.2f ratio=%.2f offset_deg=%.3f\n",
               tx_index, f + 1, num_frames, target_freq_hz / 1e6, best_az, best_p, peak_ratio, frame_offset_deg);
        fflush(stdout);

        if (best_p > 0.0 && peak_ratio > 1.25) {
            double rad = deg2rad((double)best_az);
            sin_sum += sin(rad);
            cos_sum += cos(rad);
            valid_frames++;
        }
    }

    /* Step 4: Always restore SDRs to their configured individual TX frequencies and default steering vectors */
    if (retuned) {
        if (sdr_manager_restore_tx_freqs() != 0) {
            printf("[CALIB-WARN] Some SDRs reported warnings during frequency restore after TX %d calibration\n", tx_index);
            fflush(stdout);
        }
        Sleep(100);
    }
    precompute_steering_vectors();

    if (valid_frames == 0) {
        printf("[CALIB-ERR] No valid coherent MUSIC frames collected for TX %d at %.3f MHz\n",
               tx_index, target_freq_hz / 1e6);
        fflush(stdout);
        return -1;
    }

    double mean_music_az = wrap_deg_360(rad2deg(atan2(sin_sum, cos_sum)));
    double offset_deg = wrap_deg_180(az_true - mean_music_az);

    g_sdr_calib[tx_index].valid = true;
    g_sdr_calib[tx_index].az_true_deg = az_true;
    g_sdr_calib[tx_index].az_music_deg = mean_music_az;
    g_sdr_calib[tx_index].offset_deg = offset_deg;
    g_sdr_calib[tx_index].freq_hz = target_freq_hz;
    g_calib_loaded = true;

    if (out_offset)   *out_offset   = offset_deg;
    if (out_az_music) *out_az_music = mean_music_az;
    if (out_az_true)  *out_az_true  = az_true;

    printf("[CALIB-RESULT] TX %d (%.3f MHz): ValidFrames=%d/%d | TrueAz=%.2f deg | CoherentMusicAz=%.2f deg | Offset=%.2f deg\n",
           tx_index, target_freq_hz / 1e6, valid_frames, num_frames, az_true, mean_music_az, offset_deg);
    fflush(stdout);

    return 0;
}

int calibrate_range_bias_per_sdr(int reference_tx_index, int num_frames,
                                 double out_bias_m[MAX_DEVICES],
                                 double out_corr_lag[MAX_DEVICES],
                                 double out_geom_lag[MAX_DEVICES],
                                 int    out_valid_frames[MAX_DEVICES]) {
    if (reference_tx_index < 0 || reference_tx_index >= MAX_DEVICES) {
        printf("[CALIB-RANGE-ERR] Invalid reference_tx_index=%d (must be 0..%d)\n",
               reference_tx_index, MAX_DEVICES - 1);
        fflush(stdout);
        return -1;
    }
    if (num_frames <= 0) {
        printf("[CALIB-RANGE-ERR] num_frames=%d must be > 0\n", num_frames);
        fflush(stdout);
        return -1;
    }
    if (num_frames > 128) {
        printf("[CALIB-RANGE-ERR] num_frames=%d exceeds max supported (128); clamp to 128\n", num_frames);
        fflush(stdout);
        num_frames = 128;
    }

    double target_freq_hz = cfg.transmitters[reference_tx_index].freq_hz;
    if (!isfinite(target_freq_hz) || target_freq_hz <= 0.0) {
        printf("[CALIB-RANGE-ERR] Reference TX %d has invalid freq_hz=%.2f\n",
               reference_tx_index, target_freq_hz);
        fflush(stdout);
        return -1;
    }

    double c_val = cfg.c;
    if (!isfinite(c_val) || c_val <= 0.0) {
        printf("[CALIB-RANGE-ERR] cfg.c=%.6f is invalid; cannot convert lags to metres\n", c_val);
        fflush(stdout);
        return -1;
    }

    double fs_eff = get_effective_sample_rate();
    if (!isfinite(fs_eff) || fs_eff <= 0.0) {
        printf("[CALIB-RANGE-ERR] get_effective_sample_rate()=%.6f is invalid; cannot convert lags to metres\n", fs_eff);
        fflush(stdout);
        return -1;
    }

    printf("[CALIB-RANGE-INFO] Starting range-bias calibration: reference TX=%d (%.3f MHz), frames=%d, fs_eff=%.3f Hz, c=%.3f m/s\n",
           reference_tx_index, target_freq_hz / 1e6, num_frames, fs_eff, c_val);
    fflush(stdout);

    for (int i = 0; i < MAX_DEVICES; i++) {
        if (out_bias_m)        out_bias_m[i]        = NAN;
        if (out_corr_lag)      out_corr_lag[i]      = NAN;
        if (out_geom_lag)      out_geom_lag[i]      = NAN;
        if (out_valid_frames)  out_valid_frames[i]  = 0;
    }

    int   geom_lag_int[MAX_DEVICES];
    double geom_lag_dbl[MAX_DEVICES];
    for (int i = 0; i < MAX_DEVICES; i++) {
        geom_lag_int[i] = -1;
        geom_lag_dbl[i] = NAN;
        if (cfg.transmitters[i].serial[0] == '\0') {
            printf("[CALIB-RANGE-DBG] sdr=%d skipped: empty transmitter serial\n", i);
            fflush(stdout);
            continue;
        }
        if (!sdr_started[i]) {
            printf("[CALIB-RANGE-DBG] sdr=%d skipped: sdr_started=0\n", i);
            fflush(stdout);
            continue;
        }
        double d_tx_rx = compute_true_tx_range_m(i);
        if (!isfinite(d_tx_rx) || d_tx_rx <= 0.0) {
            printf("[CALIB-RANGE-ERR] sdr=%d invalid d_tx_rx=%.3f (check TX coordinates)\n", i, d_tx_rx);
            fflush(stdout);
            continue;
        }
        geom_lag_dbl[i] = d_tx_rx * fs_eff / c_val;
        geom_lag_int[i] = (int)(geom_lag_dbl[i] + 0.5);
        printf("[CALIB-RANGE-DBG] sdr=%d d_tx_rx=%.3f m fs_eff=%.3f Hz geom_lag=%.6f (int=%d)\n",
               i, d_tx_rx, fs_eff, geom_lag_dbl[i], geom_lag_int[i]);
        fflush(stdout);
        if (out_geom_lag) out_geom_lag[i] = geom_lag_dbl[i];
    }

    bool retuned = false;
    if (!use_simulated_data) {
        if (sdr_manager_retune_all(target_freq_hz) != 0) {
            printf("[CALIB-RANGE-ERR] sdr_manager_retune_all(%.3f MHz) failed\n", target_freq_hz / 1e6);
            fflush(stdout);
            return -1;
        }
        retuned = true;
    }

    precompute_steering_vectors_for_freq(target_freq_hz);

    int wait_ms = 0;
    while (wait_ms < 5000 && running) {
        EnterCriticalSection(&cs);
        bool ready = data_is_valid;
        LeaveCriticalSection(&cs);
        if (ready) break;
        Sleep(25);
        wait_ms += 25;
    }
    Sleep(150);

    double corr_lag_sum[MAX_DEVICES];
    int    corr_lag_cnt[MAX_DEVICES];
    int    corr_lag_vals[MAX_DEVICES][128];
    for (int i = 0; i < MAX_DEVICES; i++) {
        corr_lag_sum[i] = 0.0;
        corr_lag_cnt[i] = 0;
    }

    for (int f = 0; f < num_frames && running; f++) {
        if (f > 0) Sleep(50);

        EnterCriticalSection(&cs);
        bool ok = data_is_valid;
        LeaveCriticalSection(&cs);
        if (!ok) {
            DWORD now_f = GetTickCount();
            if (now_f - g_last_cal_range_frame_dbg_ms >= 2000) {
                printf("[CALIB-RANGE-DBG] frame %d/%d skipped (data_is_valid=0)\n", f + 1, num_frames);
                fflush(stdout);
                g_last_cal_range_frame_dbg_ms = now_f;
            }
            continue;
        }

        for (int i = 0; i < MAX_DEVICES; i++) {
            if (geom_lag_int[i] < 0) continue;

            double max_corr = 0.0;
            int corr_peak_lag = direct_path_lag_raw_ex(i, &max_corr);
            if (corr_peak_lag < 0) {
                printf("[CALIB-RANGE-DBG] sdr=%d frame %d/%d: direct_path_lag_raw returned %d (skip)\n",
                       i, f + 1, num_frames, corr_peak_lag);
                fflush(stdout);
                continue;
            }

            int    delta_lag     = corr_peak_lag - geom_lag_int[i];
            double abs_delta_lag = fabs((double)delta_lag);

            printf("[CALIB-RANGE-FRAME-DBG] sdr=%d frame %d/%d corr_peak_lag=%d geom_lag=%.6f(=%d) delta=%d max_corr=%.6f\n",
                   i, f + 1, num_frames, corr_peak_lag, geom_lag_dbl[i], geom_lag_int[i],
                   delta_lag, max_corr);
            fflush(stdout);

            if (abs_delta_lag > CALIB_RANGE_MAX_LAG_DELTA) {
                printf("[CALIB-RANGE-REJECT] sdr=%d frame %d/%d: |delta_lag|=%.1f > %.1f (multipath, not direct path)\n",
                       i, f + 1, num_frames, abs_delta_lag,
                       (double)CALIB_RANGE_MAX_LAG_DELTA);
                fflush(stdout);
                continue;
            }
            if (!isfinite(max_corr) || max_corr < CALIB_RANGE_MIN_MAX_CORR) {
                printf("[CALIB-RANGE-REJECT] sdr=%d frame %d/%d: max_corr=%.6f < %.4f (weak/inverted correlation)\n",
                       i, f + 1, num_frames, max_corr,
                       (double)CALIB_RANGE_MIN_MAX_CORR);
                fflush(stdout);
                continue;
            }

            corr_lag_sum[i] += (double)corr_peak_lag;
            if (corr_lag_cnt[i] < 128) {
                corr_lag_vals[i][corr_lag_cnt[i]] = corr_peak_lag;
            }
            corr_lag_cnt[i] += 1;
        }
    }

    if (retuned) {
        if (sdr_manager_restore_tx_freqs() != 0) {
            printf("[CALIB-RANGE-WARN] Some SDRs reported warnings during frequency restore after range-bias calibration\n");
            fflush(stdout);
        }
        Sleep(100);
    }
    precompute_steering_vectors();

    int ok_count = 0;
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (geom_lag_int[i] < 0) continue;
        if (corr_lag_cnt[i] <= 0) {
            printf("[CALIB-RANGE-WARN] sdr=%d: no valid corr-lag frames (0/%d); bias not written\n",
                   i, num_frames);
            fflush(stdout);
            continue;
        }

        int n = corr_lag_cnt[i];
        if (n > 128) n = 128;

        if (n < CALIB_RANGE_MIN_VALID_FRAMES) {
            printf("[CALIB-RANGE-WARN] sdr=%d: only %d frame(s) passed quality gate (need >= %d); bias NOT written\n",
                   i, n, CALIB_RANGE_MIN_VALID_FRAMES);
            fflush(stdout);
            continue;
        }

        int sorted[128];
        for (int k = 0; k < n; k++) sorted[k] = corr_lag_vals[i][k];
        for (int a = 1; a < n; a++) {
            int key = sorted[a];
            int b = a - 1;
            while (b >= 0 && sorted[b] > key) {
                sorted[b + 1] = sorted[b];
                b--;
            }
            sorted[b + 1] = key;
        }

        double median_corr_lag;
        if (n % 2 == 1) {
            median_corr_lag = (double)sorted[n / 2];
        } else {
            median_corr_lag = 0.5 * ((double)sorted[n / 2 - 1] + (double)sorted[n / 2]);
        }

        double mean_corr_lag = corr_lag_sum[i] / (double)corr_lag_cnt[i];
        double delta_lags = median_corr_lag - geom_lag_dbl[i];
        double bias_m = delta_lags * c_val / fs_eff;

        if (!isfinite(bias_m)) {
            printf("[CALIB-RANGE-ERR] sdr=%d non-finite bias_m (delta_lags=%.6f c=%.3f fs_eff=%.3f)\n",
                   i, delta_lags, c_val, fs_eff);
            fflush(stdout);
            continue;
        }

        printf("[CALIB-RANGE-RESULT] sdr=%d frames=%d/%d median_corr_lag=%.6f mean_corr_lag=%.6f geom_lag=%.6f delta_lags=%.6f bias_m=%.6f\n",
               i, corr_lag_cnt[i], num_frames, median_corr_lag, mean_corr_lag,
               geom_lag_dbl[i], delta_lags, bias_m);
        fflush(stdout);

        if (out_bias_m)       out_bias_m[i]       = bias_m;
        if (out_corr_lag)     out_corr_lag[i]     = median_corr_lag;
        if (out_valid_frames) out_valid_frames[i] = corr_lag_cnt[i];
        cfg.transmitters[i].range_bias_m = bias_m;
        ok_count++;
    }

    if (ok_count == 0) {
        printf("[CALIB-RANGE-ERR] Range-bias calibration produced no valid SDR result after quality gate "
               "(thresholds: |delta_lag|<=%d samples, max_corr>=%.2f, min_valid_frames=%d). "
               "Calibration REJECTED; range_bias_m NOT saved.\n",
               CALIB_RANGE_MAX_LAG_DELTA, (double)CALIB_RANGE_MIN_MAX_CORR,
               CALIB_RANGE_MIN_VALID_FRAMES);
        fflush(stdout);
        return -1;
    }

    sync_calibration_to_pradar_json("PRadar.json");

    printf("[CALIB-RANGE-SUMMARY] Valid SDRs=%d/%d (reference TX=%d @ %.3f MHz)\n",
           ok_count, MAX_DEVICES, reference_tx_index, target_freq_hz / 1e6);
    fflush(stdout);
    return 0;
}

int calibrate_all_sdrs_offset(int num_frames, double *out_avg_offset) {
    double sin_sum = 0.0;
    double cos_sum = 0.0;
    int ok_count = 0;

    printf("[CALIB-INFO] Starting full coherent single-frequency calibration across %d SDRs...\n", MAX_DEVICES);
    fflush(stdout);

    for (int i = 0; i < MAX_DEVICES; i++) {
        if (cfg.transmitters[i].freq_hz <= 0.0) {
            printf("[CALIB-INFO] Skipping TX %d (freq_hz <= 0)\n", i);
            fflush(stdout);
            continue;
        }
        double off = 0.0, az_m = 0.0, az_t = 0.0;
        if (calibrate_music_offset(i, num_frames, &off, &az_m, &az_t) == 0) {
            double rad = deg2rad(off);
            sin_sum += sin(rad);
            cos_sum += cos(rad);
            ok_count++;
        }
    }

    if (ok_count == 0) {
        printf("[CALIB-ERR] Calibration failed for all TX transmitters.\n");
        fflush(stdout);
        return -1;
    }

    double avg_offset = wrap_deg_180(rad2deg(atan2(sin_sum, cos_sum)));
    cfg.music_az_offset_deg = avg_offset;
    if (out_avg_offset) *out_avg_offset = avg_offset;

    sync_calibration_to_pradar_json("PRadar.json");

    printf("[CALIB-SUMMARY] Calibrated %d/%d SDRs | CircularMeanOffset=%.2f deg\n",
           ok_count, MAX_DEVICES, avg_offset);
    fflush(stdout);
    return 0;
}

int save_music_calibration(const char *filename) {
    if (!filename) filename = "music_calib.json";

    cJSON *root = cJSON_CreateObject();
    if (!root) return -1;

    cJSON_AddNumberToObject(root, "music_az_offset_deg", cfg.music_az_offset_deg);
    cJSON *arr = cJSON_CreateArray();
    for (int i = 0; i < MAX_DEVICES; i++) {
        cJSON *item = cJSON_CreateObject();
        cJSON_AddNumberToObject(item, "sdr_index", i);
        cJSON_AddStringToObject(item, "serial", cfg.transmitters[i].serial);
        cJSON_AddNumberToObject(item, "freq_mhz", cfg.transmitters[i].freq_hz / 1e6);
        cJSON_AddBoolToObject(item, "valid", g_sdr_calib[i].valid);
        cJSON_AddNumberToObject(item, "az_true_deg", g_sdr_calib[i].az_true_deg);
        cJSON_AddNumberToObject(item, "az_music_deg", g_sdr_calib[i].az_music_deg);
        cJSON_AddNumberToObject(item, "offset_deg", g_sdr_calib[i].offset_deg);
        cJSON_AddNumberToObject(item, "range_bias_m", cfg.transmitters[i].range_bias_m);
        cJSON_AddItemToArray(arr, item);
    }
    cJSON_AddItemToObject(root, "sdr_calibrations", arr);

    char *json_str = cJSON_Print(root);
    cJSON_Delete(root);
    if (!json_str) return -1;

    FILE *fp = fopen(filename, "w");
    if (!fp) {
        free(json_str);
        return -1;
    }
    fputs(json_str, fp);
    fclose(fp);
    free(json_str);

    sync_calibration_to_pradar_json("PRadar.json");

    printf("[CALIB-INFO] Saved calibration to %s (avg_offset=%.2f deg)\n",
           filename, cfg.music_az_offset_deg);
    fflush(stdout);
    return 0;
}

int load_music_calibration(const char *filename) {
    if (!filename) filename = "music_calib.json";

    FILE *fp = fopen(filename, "r");
    if (!fp) {
        printf("[CALIB-DBG] No calibration file found at '%s'\n", filename);
        fflush(stdout);
        return -1;
    }

    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz <= 0 || sz > 1048576) {
        fclose(fp);
        return -1;
    }

    char *buf = (char *)malloc((size_t)sz + 1);
    if (!buf) {
        fclose(fp);
        return -1;
    }
    size_t nread = fread(buf, 1, (size_t)sz, fp);
    fclose(fp);
    buf[nread] = '\0';

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) {
        printf("[CALIB-ERR] Failed to parse '%s'\n", filename);
        fflush(stdout);
        return -1;
    }

    cJSON *j_off = cJSON_GetObjectItem(root, "music_az_offset_deg");
    if (cJSON_IsNumber(j_off)) {
        cfg.music_az_offset_deg = j_off->valuedouble;
    }

    memset(g_sdr_calib, 0, sizeof(g_sdr_calib));
    int valid_entries = 0;
    cJSON *arr = cJSON_GetObjectItem(root, "sdr_calibrations");
    if (cJSON_IsArray(arr)) {
        int cnt = cJSON_GetArraySize(arr);
        for (int i = 0; i < cnt; i++) {
            cJSON *item = cJSON_GetArrayItem(arr, i);
            cJSON *j_idx = cJSON_GetObjectItem(item, "sdr_index");
            if (!cJSON_IsNumber(j_idx)) continue;
            int idx = j_idx->valueint;
            if (idx < 0 || idx >= MAX_DEVICES) continue;

            cJSON *j_val = cJSON_GetObjectItem(item, "valid");
            cJSON *j_tru = cJSON_GetObjectItem(item, "az_true_deg");
            cJSON *j_mus = cJSON_GetObjectItem(item, "az_music_deg");
            cJSON *j_sof = cJSON_GetObjectItem(item, "offset_deg");
            cJSON *j_frq = cJSON_GetObjectItem(item, "freq_mhz");
            cJSON *j_rbm = cJSON_GetObjectItem(item, "range_bias_m");

            g_sdr_calib[idx].valid = cJSON_IsBool(j_val) ? cJSON_IsTrue(j_val) : false;
            if (cJSON_IsNumber(j_tru)) g_sdr_calib[idx].az_true_deg = j_tru->valuedouble;
            if (cJSON_IsNumber(j_mus)) g_sdr_calib[idx].az_music_deg = j_mus->valuedouble;
            if (cJSON_IsNumber(j_sof)) g_sdr_calib[idx].offset_deg = j_sof->valuedouble;
            if (cJSON_IsNumber(j_frq)) g_sdr_calib[idx].freq_hz = j_frq->valuedouble * 1e6;
            if (cJSON_IsNumber(j_rbm)) {
                cfg.transmitters[idx].range_bias_m = j_rbm->valuedouble;
                printf("[CALIB-LOAD-DBG] sdr=%d range_bias_m=%.6f m from calibration file\n",
                       idx, cfg.transmitters[idx].range_bias_m);
                fflush(stdout);
            } else {
                printf("[CALIB-LOAD-DBG] sdr=%d no range_bias_m in calibration file; keeping cfg value=%.6f m\n",
                       idx, cfg.transmitters[idx].range_bias_m);
                fflush(stdout);
            }

            if (g_sdr_calib[idx].valid) {
                valid_entries++;
                printf("[CALIB-LOAD-DBG] sdr=%d freq=%.3fMHz true=%.2f music=%.2f offset=%.2f deg\n",
                       idx, g_sdr_calib[idx].freq_hz / 1e6,
                       g_sdr_calib[idx].az_true_deg,
                       g_sdr_calib[idx].az_music_deg,
                       g_sdr_calib[idx].offset_deg);
            }
        }
    }

    cJSON_Delete(root);
    g_calib_loaded = true;
    printf("[CALIB-INFO] Loaded calibration from %s (avg_offset=%.2f deg, valid_sdrs=%d/%d)\n",
           filename, cfg.music_az_offset_deg, valid_entries, MAX_DEVICES);
    fflush(stdout);
    return 0;
}

double apply_music_offset_for_sdr(double az_music_deg, int sdr_index) {
    double off = cfg.music_az_offset_deg;
    bool used_per_sdr = false;
    if (g_calib_loaded && sdr_index >= 0 && sdr_index < MAX_DEVICES && g_sdr_calib[sdr_index].valid) {
        off = g_sdr_calib[sdr_index].offset_deg;
        used_per_sdr = true;
    }
    double corrected = wrap_deg_360(az_music_deg + off);
    DWORD now = GetTickCount();
    if (now - g_last_cal_dbg_ms >= 2000) {
        printf("[CALIB-APPLY-SDR-DBG] sdr=%d per_sdr=%d raw_az=%.2f + off=%.2f -> corrected=%.2f deg (loaded=%d)\n",
               sdr_index, used_per_sdr ? 1 : 0, az_music_deg, off, corrected, g_calib_loaded ? 1 : 0);
        fflush(stdout);
        g_last_cal_dbg_ms = now;
    }
    return corrected;
}