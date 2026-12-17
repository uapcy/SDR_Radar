// modules2DS2.c - 2D/3D Multilateration + MUSIC Azimuth + UKF (Speed-Corrected)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <float.h>

#include "globals.h"
#include "modules.h"
#include "Geodetic_ECEF.h"
#include "UKF_tracking.h"
#include "MUSIC_algorithm.h"
#include "music_calibration.h"
#include "ambiguity.h"
#include "detection.h"
#include "json_output.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

extern bool use_simulated_data;
extern unsigned int next_track_uid;
extern void validate_iq_block(void);

typedef struct {
    int sdr;
    int range_bin;
    int doppler_bin;
    double doppler_hz;
    double excess_range_m;
    double bistatic_range_m;
    double speed_mps;
    double snr;
} DetectionPeak;

typedef struct {
    double x, y, z;
    double lat, lon, alt;
    double residual_m;
    double speed_mps;
    double azimuth_deg;
    double elevation_deg;
    double range_m;
    double bistatic_range_m;
    double confidence;
    int sdr_mask;
    int dimension_mode;
    int primary_sdr;
    int primary_range_bin;
    int primary_doppler_bin;
    double primary_doppler_hz;
    bool valid;
} MultilaterationCandidate;

static UKF g_ukf_tracks[MAX_TARGETS];
static TrackedTarget g_tracked_targets[MAX_TARGETS];
static int g_tracked_dim_mode[MAX_TARGETS];
static int g_tracked_count = 0;
static int g_tracked_3d_count = 0;
static int g_tracked_2d_count = 0;

static double g_latest_az_spec[360];
static double g_latest_el_spec[90];
static double g_latest_music_az_deg = 0.0;
static double g_latest_music_el_deg = 0.0;
static bool   g_latest_music_valid  = false;
static DWORD  g_last_music_tick     = 0;

static float  g_last_rd_map[LAGS][DOPPLERS];
static bool   g_has_last_rd_map     = false;

static DWORD  g_last_gate_dbg_ms     = 0;
static DWORD  g_last_peak_dbg_ms     = 0;
static DWORD  g_last_agg_dbg_ms      = 0;
static DWORD  g_last_trilat_dbg_ms   = 0;
static DWORD  g_last_sdr1_dbg_ms     = 0;
static DWORD  g_last_mod_fix_dbg_ms  = 0;
static DWORD  g_last_mod_fix2_dbg_ms = 0;
static DWORD  g_last_mod_fix3_dbg_ms = 0;
static DWORD  g_last_mod_fix4_dbg_ms = 0;
static DWORD  g_last_mod_fix5_dbg_ms = 0;
static DWORD  g_last_mod_2sdr_fix_dbg_ms = 0;
static DWORD  g_last_snr_ref_dbg_ms  = 0;
static DWORD  g_last_peak_snr_floor_dbg_ms = 0;
static DWORD  g_last_peak_sort_dbg_ms = 0;
static DWORD  g_last_step3_peak_dbg_ms = 0;
static DWORD  g_last_step4_tri_dbg_ms  = 0;
static DWORD  g_last_step4_spd_dbg_ms  = 0;
static DWORD  g_last_extra_dbg_ms      = 0;
static DWORD  g_last_ukf_pred_spd_dbg_ms = 0;
static DWORD  g_last_cand_match_dbg_ms = 0;
static DWORD  g_last_ukf_detail_dbg_ms = 0;
static DWORD  g_last_ukf_fix6_dbg_ms   = 0;
static DWORD  g_last_1sdr_val_dbg_ms   = 0;

int modules2d_get_tracked_dimension_mode(int index) {
    printf("[EXTRA-DBG] modules2d_get_tracked_dimension_mode index=%d count=%d\n", index, g_tracked_count);
    fflush(stdout);
    if (index < 0 || index >= g_tracked_count || index >= MAX_TARGETS) return 3;
    return (g_tracked_dim_mode[index] == 2) ? 2 : 3;
}

static double clamp_deg360(double deg) {
    double r = fmod(deg, 360.0);
    if (r < 0.0) r += 360.0;
    return r;
}

static double get_effective_sample_rate_local(void) {
    return (double)cfg.sample_rate / (double)DECIMATION_FACTOR;
}

static double get_tx_freq_hz_local(int sdr) {
    if (sdr < 0 || sdr >= MAX_DEVICES) return NAN;
    return cfg.transmitters[sdr].freq_hz;
}

static double get_c_local(void) {
    return cfg.c;
}

static double doppler_hz_to_speed_mps(double doppler_hz, int sdr) {
    double freq_hz = get_tx_freq_hz_local(sdr);
    double c_val = get_c_local();
    if (!isfinite(freq_hz) || !isfinite(c_val)) {
        printf("[EXTRA-DBG] doppler_hz_to_speed_mps invalid freq=%.3f c=%.3f sdr=%d\n", freq_hz, c_val, sdr);
        fflush(stdout);
        return NAN;
    }
    double spd = (doppler_hz * c_val) / (2.0 * freq_hz);
    printf("[EXTRA-DBG] doppler_hz_to_speed_mps sdr=%d d_hz=%.3f freq_hz=%.3f c=%.3f -> spd=%.3f\n",
           sdr, doppler_hz, freq_hz, c_val, spd);
    fflush(stdout);
    return spd;
}

static double range_bin_to_excess_m(int range_bin) {
    double fs = get_effective_sample_rate_local();
    double c_val = get_c_local();
    double ex = ((double)range_bin * c_val) / fs;
    printf("[EXTRA-DBG] range_bin_to_excess_m bin=%d fs=%.1f c=%.3f -> excess_m=%.2f\n",
           range_bin, fs, c_val, ex);
    fflush(stdout);
    return ex;
}

static void get_tx_enu_meters(int sdr, double *tx_e, double *tx_n, double *tx_u) {
    double rx_ecef[3], tx_ecef[3];
    lla_to_ecef(cfg.sdr_position.lat, cfg.sdr_position.lon, cfg.sdr_position.height,
                &rx_ecef[0], &rx_ecef[1], &rx_ecef[2]);
    lla_to_ecef(cfg.transmitters[sdr].lat, cfg.transmitters[sdr].lon, cfg.transmitters[sdr].height,
                &tx_ecef[0], &tx_ecef[1], &tx_ecef[2]);

    double dx = tx_ecef[0] - rx_ecef[0];
    double dy = tx_ecef[1] - rx_ecef[1];
    double dz = tx_ecef[2] - rx_ecef[2];

    double lat_rad = deg2rad(cfg.sdr_position.lat);
    double lon_rad = deg2rad(cfg.sdr_position.lon);

    double sin_lat = sin(lat_rad), cos_lat = cos(lat_rad);
    double sin_lon = sin(lon_rad), cos_lon = cos(lon_rad);

    double e = -sin_lon * dx + cos_lon * dy;
    double n = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz;
    double u =  cos_lat * cos_lon * dx + cos_lat * sin_lon * dy + sin_lat * dz;

    if (tx_e) *tx_e = e;
    if (tx_n) *tx_n = n;
    if (tx_u) *tx_u = u;

    printf("[EXTRA-DBG] get_tx_enu_meters sdr=%d rx_ecef=(%.1f,%.1f,%.1f) tx_ecef=(%.1f,%.1f,%.1f) enu=(%.1f,%.1f,%.1f)\n",
           sdr, rx_ecef[0], rx_ecef[1], rx_ecef[2], tx_ecef[0], tx_ecef[1], tx_ecef[2], e, n, u);
    fflush(stdout);
}

static double compute_bistatic_range_m(int sdr, int range_bin, double tx_e, double tx_n, double tx_u) {
    double d_tx_rx = sqrt(tx_e * tx_e + tx_n * tx_n + tx_u * tx_u);
    double excess = range_bin_to_excess_m(range_bin);
    double bias = cfg.transmitters[sdr].range_bias_m;
    double r_bi = d_tx_rx + excess - bias;
    printf("[EXTRA-DBG] compute_bistatic_range_m sdr=%d bin=%d d_tx_rx=%.1f excess=%.1f bias=%.1f -> r_bi=%.1f\n",
           sdr, range_bin, d_tx_rx, excess, bias, r_bi);
    fflush(stdout);
    return r_bi;
}

static double estimate_rd_map_noise_floor_local(const float rd_map[LAGS][DOPPLERS]) {
    if (!rd_map) return 1e-12;
    const int dop_center = DOPPLERS / 2;
    const int min_offset = 6;
    const int max_offset = DOPPLERS / 2;
    double sum_pwr = 0.0;
    long cnt = 0;

    for (int r = 45; r < LAGS; r += 2) {
        for (int c = 0; c < DOPPLERS; c += 8) {
            int off = abs(c - dop_center);
            if (off < min_offset || off > max_offset) continue;
            double v = (double)rd_map[r][c];
            if (isfinite(v) && v > 0.0) {
                sum_pwr += v;
                cnt++;
            }
        }
    }

    if (cnt > 0) {
        double nf = (sum_pwr / (double)cnt) * 0.5;
        double res_nf = (nf > 1e-15) ? nf : 1e-15;
        printf("[EXTRA-DBG] estimate_rd_map_noise_floor_local cnt=%ld sum_pwr=%.3e raw_nf=%.3e clamped_nf=%.3e\n",
               cnt, sum_pwr, nf, res_nf);
        fflush(stdout);
        return res_nf;
    }
    printf("[EXTRA-DBG] estimate_rd_map_noise_floor_local cnt=0 fallback=1e-12\n");
    fflush(stdout);
    return 1e-12;
}

static bool solve_3x3_linear_local(double a[3][3], const double b[3], double x[3]) {
    double m[3][4];
    for (int r = 0; r < 3; r++) {
        m[r][0] = a[r][0];
        m[r][1] = a[r][1];
        m[r][2] = a[r][2];
        m[r][3] = b[r];
    }

    for (int col = 0; col < 3; col++) {
        int piv = col;
        double max_val = fabs(m[col][col]);
        for (int r = col + 1; r < 3; r++) {
            double v = fabs(m[r][col]);
            if (v > max_val) {
                max_val = v;
                piv = r;
            }
        }
        if (!isfinite(max_val) || max_val < 1e-12) {
            printf("[EXTRA-DBG] solve_3x3_linear_local singular at col=%d max_val=%.3e\n", col, max_val);
            fflush(stdout);
            return false;
        }
        if (piv != col) {
            for (int c = col; c < 4; c++) {
                double tmp = m[col][c];
                m[col][c] = m[piv][c];
                m[piv][c] = tmp;
            }
        }
        double diag = m[col][col];
        for (int c = col; c < 4; c++) {
            m[col][c] /= diag;
        }
        for (int r = 0; r < 3; r++) {
            if (r == col) continue;
            double factor = m[r][col];
            for (int c = col; c < 4; c++) {
                m[r][c] -= factor * m[col][c];
            }
        }
    }

    x[0] = m[0][3];
    x[1] = m[1][3];
    x[2] = m[2][3];
    printf("[EXTRA-DBG] solve_3x3_linear_local x=(%.4f,%.4f,%.4f)\n", x[0], x[1], x[2]);
    fflush(stdout);
    return isfinite(x[0]) && isfinite(x[1]) && isfinite(x[2]);
}

static bool solve_3tx_multilateration(
    const double tx_e[3], const double tx_n[3], const double tx_u[3],
    const double r_bistatic[3], const double tx_bias[3], const int active_mask[3],
    double *out_e, double *out_n, double *out_u, double *out_residual_m)
{
    int active_count = 0;
    double d_tx[3] = {0.0, 0.0, 0.0};
    double r_unbiased[3] = {0.0, 0.0, 0.0};
    for (int i = 0; i < 3; i++) {
        d_tx[i] = sqrt(tx_e[i]*tx_e[i] + tx_n[i]*tx_n[i] + tx_u[i]*tx_u[i]);
        double b = tx_bias[i];
        r_unbiased[i] = r_bistatic[i] + b;
        printf("[EXTRA-DBG] solve_3tx_multilateration i=%d mask=%d d_tx=%.1f r_bi=%.1f bias=%.1f r_unb=%.1f\n",
               i, active_mask[i], d_tx[i], r_bistatic[i], b, r_unbiased[i]);
        fflush(stdout);
        if (active_mask[i]) {
            if (d_tx[i] < 1.0 || r_unbiased[i] <= d_tx[i]) {
                printf("[EXTRA-DBG] solve_3tx_multilateration invalid range at i=%d d_tx=%.1f r_unb=%.1f\n",
                       i, d_tx[i], r_unbiased[i]);
                fflush(stdout);
                return false;
            }
            active_count++;
        }
    }
    if (active_count < 3) {
        printf("[EXTRA-DBG] solve_3tx_multilateration active_count=%d (<3)\n", active_count);
        fflush(stdout);
        return false;
    }

    double best_e = 0.0, best_n = 0.0, best_u = 1500.0;
    double best_err = DBL_MAX;

    double az_grid_step = 15.0;
    double rng_samples[] = {5000.0, 12000.0, 22000.0, 35000.0, 50000.0, 75000.0, 100000.0};
    int num_rng = (int)(sizeof(rng_samples) / sizeof(rng_samples[0]));
    double alt_samples[] = {500.0, 2000.0, 5000.0, 9000.0};
    int num_alt = (int)(sizeof(alt_samples) / sizeof(alt_samples[0]));

    for (double az = 0.0; az < 360.0; az += az_grid_step) {
        double az_rad = deg2rad(az);
        for (int ri = 0; ri < num_rng; ri++) {
            double horiz = rng_samples[ri];
            double pe = horiz * sin(az_rad);
            double pn = horiz * cos(az_rad);
            for (int ai = 0; ai < num_alt; ai++) {
                double pu = alt_samples[ai];
                double d_rx_t = sqrt(pe*pe + pn*pn + pu*pu);
                double err_sq = 0.0;
                for (int i = 0; i < 3; i++) {
                    double dx = pe - tx_e[i];
                    double dy = pn - tx_n[i];
                    double dz = pu - tx_u[i];
                    double d_tx_t = sqrt(dx*dx + dy*dy + dz*dz);
                    double pred_r = d_tx_t + d_rx_t;
                    double diff = pred_r - r_unbiased[i];
                    err_sq += diff * diff;
                }
                double rms = sqrt(err_sq / 3.0);
                if (rms < best_err) {
                    best_err = rms;
                    best_e = pe;
                    best_n = pn;
                    best_u = pu;
                }
            }
        }
    }

    printf("[EXTRA-DBG] solve_3tx_multilateration grid best=(%.1f,%.1f,%.1f) rms=%.1f\n",
           best_e, best_n, best_u, best_err);
    fflush(stdout);

    double e = best_e, n = best_n, u = best_u;
    double lambda = 1e-3;
    for (int iter = 0; iter < 50; iter++) {
        double jtj[3][3] = {{0.0}};
        double jtr[3] = {0.0, 0.0, 0.0};
        double cur_err_sq = 0.0;

        double d_rx_t = sqrt(e*e + n*n + u*u);
        if (d_rx_t < 1.0) d_rx_t = 1.0;

        for (int i = 0; i < 3; i++) {
            double dx = e - tx_e[i];
            double dy = n - tx_n[i];
            double dz = u - tx_u[i];
            double d_tx_t = sqrt(dx*dx + dy*dy + dz*dz);
            if (d_tx_t < 1.0) d_tx_t = 1.0;

            double pred_r = d_tx_t + d_rx_t;
            double res = pred_r - r_unbiased[i];
            cur_err_sq += res * res;

            double j[3] = {
                (dx / d_tx_t) + (e / d_rx_t),
                (dy / d_tx_t) + (n / d_rx_t),
                (dz / d_tx_t) + (u / d_rx_t)
            };

            for (int r = 0; r < 3; r++) {
                jtr[r] += res * j[r];
                for (int c = 0; c < 3; c++) {
                    jtj[r][c] += j[r] * j[c];
                }
            }
        }

        for (int d_idx = 0; d_idx < 3; d_idx++) {
            jtj[d_idx][d_idx] += lambda;
        }

        double rhs[3] = { -jtr[0], -jtr[1], -jtr[2] };
        double step[3] = { 0.0, 0.0, 0.0 };
        if (!solve_3x3_linear_local(jtj, rhs, step)) {
            lambda *= 10.0;
            continue;
        }

        if (fabs(step[0]) > 5000.0) step[0] = (step[0] > 0.0) ? 5000.0 : -5000.0;
        if (fabs(step[1]) > 5000.0) step[1] = (step[1] > 0.0) ? 5000.0 : -5000.0;
        if (fabs(step[2]) > 2000.0) step[2] = (step[2] > 0.0) ? 2000.0 : -2000.0;

        double next_e = e + step[0];
        double next_n = n + step[1];
        double next_u = u + step[2];
        if (next_u < cfg.altitude_min_m) next_u = cfg.altitude_min_m;
        if (next_u > cfg.altitude_max_m) next_u = cfg.altitude_max_m;

        double next_err_sq = 0.0;
        double d_rx_next = sqrt(next_e*next_e + next_n*next_n + next_u*next_u);
        if (d_rx_next < 1.0) d_rx_next = 1.0;
        for (int i = 0; i < 3; i++) {
            double dx = next_e - tx_e[i];
            double dy = next_n - tx_n[i];
            double dz = next_u - tx_u[i];
            double d_tx_next = sqrt(dx*dx + dy*dy + dz*dz);
            if (d_tx_next < 1.0) d_tx_next = 1.0;
            double diff = (d_tx_next + d_rx_next) - r_unbiased[i];
            next_err_sq += diff * diff;
        }

        if (next_err_sq <= cur_err_sq) {
            e = next_e;
            n = next_n;
            u = next_u;
            lambda = fmax(1e-8, lambda * 0.3);
            if (fabs(step[0]) < 1e-4 && fabs(step[1]) < 1e-4 && fabs(step[2]) < 1e-4) break;
        } else {
            lambda = fmin(1e6, lambda * 5.0);
        }
    }

    double err_sq = 0.0;
    double d_rx_t = sqrt(e*e + n*n + u*u);
    for (int i = 0; i < 3; i++) {
        double dx = e - tx_e[i];
        double dy = n - tx_n[i];
        double dz = u - tx_u[i];
        double d_tx_t = sqrt(dx*dx + dy*dy + dz*dz);
        double diff = (d_tx_t + d_rx_t) - r_unbiased[i];
        err_sq += diff * diff;
    }

    double final_res = sqrt(err_sq / 3.0);
    printf("[EXTRA-DBG] solve_3tx_multilateration final=(%.1f,%.1f,%.1f) d_rx=%.1f res=%.2f\n",
           e, n, u, d_rx_t, final_res);
    fflush(stdout);
    if (!isfinite(e) || !isfinite(n) || !isfinite(u) || !isfinite(final_res) ||
        d_rx_t < 100.0 || final_res < 0.05) {
        DWORD now_t = GetTickCount();
        if (now_t - g_last_step4_tri_dbg_ms >= 2000) {
            printf("[STEP4-TRI-DBG] reject degenerate trilat e=%.1f n=%.1f u=%.1f d_rx=%.1f res=%.4f\n",
                   e, n, u, d_rx_t, final_res);
            fflush(stdout);
            g_last_step4_tri_dbg_ms = now_t;
        }
        return false;
    }

    if (out_e) *out_e = e;
    if (out_n) *out_n = n;
    if (out_u) *out_u = u;
    if (out_residual_m) *out_residual_m = final_res;
    return true;
}

static void enu_to_lla_local(double e, double n, double u, double *out_lat, double *out_lon, double *out_alt) {
    double lat_rad = deg2rad(cfg.sdr_position.lat);
    double lon_rad = deg2rad(cfg.sdr_position.lon);

    double sin_lat = sin(lat_rad), cos_lat = cos(lat_rad);
    double sin_lon = sin(lon_rad), cos_lon = cos(lon_rad);

    double dx = -sin_lon * e - sin_lat * cos_lon * n + cos_lat * cos_lon * u;
    double dy =  cos_lon * e - sin_lat * sin_lon * n + cos_lat * sin_lon * u;
    double dz =                cos_lat           * n + sin_lat           * u;

    double rx_ecef[3];
    lla_to_ecef(cfg.sdr_position.lat, cfg.sdr_position.lon, cfg.sdr_position.height,
                &rx_ecef[0], &rx_ecef[1], &rx_ecef[2]);

    double tgt_ecef[3] = { rx_ecef[0] + dx, rx_ecef[1] + dy, rx_ecef[2] + dz };

    double x = tgt_ecef[0], y = tgt_ecef[1], z = tgt_ecef[2];
    double a = 6378137.0;
    double f = 1.0 / 298.257223563;
    double e2 = f * (2.0 - f);
    double p = sqrt(x * x + y * y);
    double lon = atan2(y, x);
    double lat = atan2(z, p * (1.0 - e2));
    double alt = 0.0;

    for (int i = 0; i < 6; i++) {
        double sl = sin(lat);
        double N = a / sqrt(1.0 - e2 * sl * sl);
        alt = (p / cos(lat)) - N;
        lat = atan2(z, p * (1.0 - e2 * (N / (N + alt))));
    }

    double out_lat_deg = rad2deg(lat);
    double out_lon_deg = rad2deg(lon);
    printf("[EXTRA-DBG] enu_to_lla_local enu=(%.1f,%.1f,%.1f) -> lla=(%.6f,%.6f,%.1f)\n",
           e, n, u, out_lat_deg, out_lon_deg, alt);
    fflush(stdout);

    if (out_lat) *out_lat = out_lat_deg;
    if (out_lon) *out_lon = out_lon_deg;
    if (out_alt) *out_alt = alt;
}

static bool compute_bistatic_speed_mps(
    double tgt_e, double tgt_n, double tgt_u,
    double tx_e, double tx_n, double tx_u,
    double doppler_hz, int sdr,
    double *out_speed_mps)
{
    if (!out_speed_mps) return false;
    double freq_hz = get_tx_freq_hz_local(sdr);
    double c_val = get_c_local();
    if (!isfinite(freq_hz) || !isfinite(c_val) || freq_hz <= 0.0 || c_val <= 0.0) {
        printf("[EXTRA-DBG] compute_bistatic_speed_mps invalid freq=%.3f c=%.3f sdr=%d\n", freq_hz, c_val, sdr);
        fflush(stdout);
        return false;
    }
    double wavelength = c_val / freq_hz;

    double r_rx = sqrt(tgt_e*tgt_e + tgt_n*tgt_n + tgt_u*tgt_u);
    if (r_rx < 1.0) return false;

    double dx = tgt_e - tx_e;
    double dy = tgt_n - tx_n;
    double dz = tgt_u - tx_u;
    double r_tx = sqrt(dx*dx + dy*dy + dz*dz);
    if (r_tx < 1.0) return false;

    double ux_rx = tgt_e / r_rx, uy_rx = tgt_n / r_rx, uz_rx = tgt_u / r_rx;
    double ux_tx = dx / r_tx,    uy_tx = dy / r_tx,    uz_tx = dz / r_tx;

    double sx = ux_rx + ux_tx;
    double sy = uy_rx + uy_tx;
    double sz = uz_rx + uz_tx;
    double s_norm = sqrt(sx*sx + sy*sy + sz*sz);
    if (s_norm < 1.15) {
        DWORD now_s = GetTickCount();
        if (now_s - g_last_step4_spd_dbg_ms >= 2000) {
            printf("[STEP4-SPD-DBG] reject low s_norm=%.3f (<1.15) sdr=%d d_hz=%.2f\n",
                   s_norm, sdr, doppler_hz);
            fflush(stdout);
            g_last_step4_spd_dbg_ms = now_s;
        }
        return false;
    }

    double range_rate_bistatic = -doppler_hz * wavelength;
    double link_speed = fabs(range_rate_bistatic) / s_norm;
    double min_speed_mps = cfg.min_velocity_kph / 3.6;

    printf("[EXTRA-DBG] compute_bistatic_speed_mps sdr=%d r_rx=%.1f r_tx=%.1f s_norm=%.3f rr=%.2f link_spd=%.2f\n",
           sdr, r_rx, r_tx, s_norm, range_rate_bistatic, link_speed);
    fflush(stdout);

    if (!isfinite(link_speed)) return false;
    if (link_speed >= min_speed_mps && link_speed <= cfg.max_speed_mps) {
        printf("[DBG-SPD-CALC] sdr=%d d_hz=%.2f wl=%.4f s_norm=%.3f link_spd_mps=%.2f\n",
               sdr, doppler_hz, wavelength, s_norm, link_speed);
        *out_speed_mps = link_speed;
        return true;
    }
    DWORD now_s = GetTickCount();
    if (now_s - g_last_step4_spd_dbg_ms >= 2000) {
        printf("[STEP4-SPD-DBG] out of bounds link_spd=%.2f lim=[%.2f,%.2f] s_norm=%.3f sdr=%d\n",
               link_speed, min_speed_mps, cfg.max_speed_mps, s_norm, sdr);
        fflush(stdout);
        g_last_step4_spd_dbg_ms = now_s;
    }
    return false;
}

static void build_candidate_from_triplet(
    const DetectionPeak *p0, const DetectionPeak *p1, const DetectionPeak *p2,
    const double tx_e[3], const double tx_n[3], const double tx_u[3],
    double music_az_deg, double music_el_deg, bool music_valid_flag,
    MultilaterationCandidate *out_cand)
{
    memset(out_cand, 0, sizeof(*out_cand));
    const DetectionPeak *pk[3] = { p0, p1, p2 };
    double r_bistatic[3];
    double tx_bias[3] = { 0.0, 0.0, 0.0 };
    int mask[3] = { 0, 0, 0 };

    for (int i = 0; i < 3; i++) {
        if (pk[i] && (pk[i]->range_bin > 0 || (isfinite(pk[i]->bistatic_range_m) && pk[i]->bistatic_range_m > 0.0))) {
            int s_idx = pk[i]->sdr;
            if (isfinite(pk[i]->bistatic_range_m) && pk[i]->bistatic_range_m > 0.0) {
                r_bistatic[i] = pk[i]->bistatic_range_m;
            } else {
                r_bistatic[i] = compute_bistatic_range_m(s_idx, pk[i]->range_bin, tx_e[i], tx_n[i], tx_u[i]);
            }
            tx_bias[i] = cfg.transmitters[s_idx].range_bias_m;
            mask[i] = 1;
            out_cand->sdr_mask |= (1 << s_idx);
        } else {
            r_bistatic[i] = 0.0;
        }
    }

    double e = 0.0, n = 0.0, u = 0.0, res = DBL_MAX;
    if (!solve_3tx_multilateration(tx_e, tx_n, tx_u, r_bistatic, tx_bias, mask, &e, &n, &u, &res)) {
        printf("[EXTRA-DBG] build_candidate_from_triplet multilateration failed mask=%d\n", out_cand->sdr_mask);
        fflush(stdout);
        return;
    }

    double lat = 0.0, lon = 0.0, alt = 0.0;
    enu_to_lla_local(e, n, u, &lat, &lon, &alt);

    double horiz = sqrt(e * e + n * n);
    double geom_az = clamp_deg360(rad2deg(atan2(e, n)));
    double geom_el = rad2deg(atan2(u, (horiz > 1.0) ? horiz : 1.0));
    double range_3d = sqrt(horiz * horiz + u * u);

    double active_resid_max_m = cfg.validation.ellipse_residual_max_m;

    int p_idx = 0;
    double best_snr = -1e9;
    for (int i = 0; i < 3; i++) {
        if (pk[i] && pk[i]->snr > best_snr) {
            best_snr = pk[i]->snr;
            p_idx = i;
        }
    }

    out_cand->x = e;
    out_cand->y = n;
    out_cand->z = u;
    out_cand->lat = lat;
    out_cand->lon = lon;
    out_cand->alt = alt;
    out_cand->residual_m = res;
    out_cand->range_m = range_3d;
    out_cand->bistatic_range_m = r_bistatic[p_idx];

    printf("[DBG-CAND3D] mask=%d range3d_m=%.1f bist0_m=%.1f res_m=%.1f\n",
           out_cand->sdr_mask, out_cand->range_m, out_cand->bistatic_range_m, out_cand->residual_m);

    out_cand->elevation_deg = music_valid_flag ? music_el_deg : geom_el;
    out_cand->dimension_mode = 3;

    out_cand->primary_sdr = pk[p_idx]->sdr;
    out_cand->primary_range_bin = pk[p_idx]->range_bin;
    out_cand->primary_doppler_bin = pk[p_idx]->doppler_bin;
    out_cand->primary_doppler_hz = pk[p_idx]->doppler_hz;
    out_cand->azimuth_deg = music_valid_flag ? apply_music_offset_for_sdr(music_az_deg, pk[p_idx]->sdr) : geom_az;

    double min_speed_mps = cfg.min_velocity_kph / 3.6;
    double spd = NAN;
    if (!compute_bistatic_speed_mps(
            e, n, u,
            tx_e[p_idx], tx_n[p_idx], tx_u[p_idx],
            pk[p_idx]->doppler_hz, pk[p_idx]->sdr, &spd)) {
        double fallback_spd = fabs(pk[p_idx]->speed_mps);
        if (isfinite(fallback_spd) && fallback_spd >= min_speed_mps && fallback_spd <= cfg.max_speed_mps) {
            spd = fallback_spd;
            printf("[EXTRA-DBG] build_candidate_from_triplet using fallback_spd=%.2f primary_sdr=%d\n",
                   spd, pk[p_idx]->sdr);
            fflush(stdout);
        } else {
            spd = NAN;
        }
    }
    out_cand->speed_mps = spd;
    printf("[DBG-CAND2D] mask=%d bistA_m=%.1f range2d_m=%.1f spd_mps=%.2f\n",
           out_cand->sdr_mask, out_cand->bistatic_range_m, out_cand->range_m, out_cand->speed_mps);

    double res_score = 1.0 / (1.0 + (res / (active_resid_max_m > 1.0 ? active_resid_max_m : 1000.0)));
    double snr_score = (best_snr > 0.0) ? fmin(1.0, best_snr / 25.0) : 0.2;
    out_cand->confidence = fmax(0.1, fmin(0.99, 0.55 * res_score + 0.45 * snr_score));
    out_cand->valid = (res <= active_resid_max_m && res >= 0.05 && range_3d >= 100.0);
    printf("[EXTRA-DBG] build_candidate_from_triplet conf=%.3f valid=%d geom_az=%.1f cand_az=%.1f cand_el=%.1f\n",
           out_cand->confidence, out_cand->valid ? 1 : 0, geom_az, out_cand->azimuth_deg, out_cand->elevation_deg);
    fflush(stdout);
}

static void build_2sdr_fallback_candidate(
    const DetectionPeak *pa, const DetectionPeak *pb,
    const double tx_e[3], const double tx_n[3], const double tx_u[3],
    double music_az_deg, double music_el_deg, bool music_valid_flag,
    MultilaterationCandidate *out_cand)
{
    memset(out_cand, 0, sizeof(*out_cand));
    if (!pa || !pb || pa->range_bin <= 0 || pb->range_bin <= 0) {
        printf("[EXTRA-DBG] build_2sdr_fallback_candidate invalid peak input\n");
        fflush(stdout);
        return;
    }

    const DetectionPeak *primary = (pa->snr >= pb->snr) ? pa : pb;
    const DetectionPeak *secondary = (primary == pa) ? pb : pa;

    double r_a = compute_bistatic_range_m(pa->sdr, pa->range_bin, tx_e[pa->sdr], tx_n[pa->sdr], tx_u[pa->sdr]);
    double r_b = compute_bistatic_range_m(pb->sdr, pb->range_bin, tx_e[pb->sdr], tx_n[pb->sdr], tx_u[pb->sdr]);
    double d_tx_a = sqrt(tx_e[pa->sdr]*tx_e[pa->sdr] + tx_n[pa->sdr]*tx_n[pa->sdr] + tx_u[pa->sdr]*tx_u[pa->sdr]);
    double d_tx_b = sqrt(tx_e[pb->sdr]*tx_e[pb->sdr] + tx_n[pb->sdr]*tx_n[pb->sdr] + tx_u[pb->sdr]*tx_u[pb->sdr]);

    double approx_r_a = (r_a > d_tx_a) ? (0.5 * (r_a - d_tx_a)) : pa->excess_range_m;
    double approx_r_b = (r_b > d_tx_b) ? (0.5 * (r_b - d_tx_b)) : pb->excess_range_m;
    double horiz = 0.5 * (fabs(approx_r_a) + fabs(approx_r_b));
    if (horiz < 1000.0) horiz = fabs(primary->excess_range_m);
    if (horiz < 1000.0) horiz = 5000.0;

    double az_deg = music_valid_flag ? apply_music_offset_for_sdr(music_az_deg, primary->sdr)
                                     : clamp_deg360(cfg.yagi_azimuth_deg);
    double el_deg = music_valid_flag ? music_el_deg : cfg.angle_threshold_deg;
    double az_rad = deg2rad(az_deg);
    double el_rad = deg2rad(el_deg);

    double e = horiz * cos(el_rad) * sin(az_rad);
    double n = horiz * cos(el_rad) * cos(az_rad);
    double u = horiz * sin(el_rad);
    if (u < cfg.altitude_min_m) u = cfg.altitude_min_m;
    if (u > cfg.altitude_max_m) u = cfg.altitude_max_m;

    double lat = 0.0, lon = 0.0, alt = 0.0;
    enu_to_lla_local(e, n, u, &lat, &lon, &alt);

    double range_diff = fabs(r_a - r_b);
    double min_speed_mps = cfg.min_velocity_kph / 3.6;
    double spd = NAN;
    if (!compute_bistatic_speed_mps(
            e, n, u,
            tx_e[primary->sdr], tx_n[primary->sdr], tx_u[primary->sdr],
            primary->doppler_hz, primary->sdr, &spd)) {
        double fallback_spd = fabs(primary->speed_mps);
        if (isfinite(fallback_spd) && fallback_spd >= min_speed_mps && fallback_spd <= cfg.max_speed_mps) {
            spd = fallback_spd;
        } else {
            spd = NAN;
        }
    }

    out_cand->x = e;
    out_cand->y = n;
    out_cand->z = u;
    out_cand->lat = lat;
    out_cand->lon = lon;
    out_cand->alt = alt;
    out_cand->residual_m = range_diff;
    out_cand->speed_mps = spd;
    out_cand->azimuth_deg = az_deg;
    out_cand->elevation_deg = el_deg;
    out_cand->range_m = sqrt(e*e + n*n + u*u);
    out_cand->bistatic_range_m = r_a;
    out_cand->sdr_mask = (1 << pa->sdr) | (1 << pb->sdr);
    out_cand->dimension_mode = 2;
    out_cand->primary_sdr = primary->sdr;
    out_cand->primary_range_bin = primary->range_bin;
    out_cand->primary_doppler_bin = primary->doppler_bin;
    out_cand->primary_doppler_hz = primary->doppler_hz;
    out_cand->confidence = 0.48;
    out_cand->valid = (secondary->range_bin > 0 && isfinite(lat) && isfinite(lon));
    printf("[EXTRA-DBG] build_2sdr_fallback_candidate pa=%d pb=%d r_a=%.1f r_b=%.1f diff=%.1f horiz=%.1f az=%.1f spd=%.2f valid=%d\n",
           pa->sdr, pb->sdr, r_a, r_b, range_diff, horiz, az_deg, spd, out_cand->valid ? 1 : 0);
    fflush(stdout);
}

static void update_music_direction_if_needed(void) {
    DWORD now = GetTickCount();
    if (!cfg.use_music) {
        g_latest_music_valid = false;
        printf("[EXTRA-DBG] update_music_direction_if_needed use_music=0\n");
        fflush(stdout);
        return;
    }
    if (g_latest_music_valid && (now - g_last_music_tick) < 400) {
        printf("[EXTRA-DBG] update_music_direction_if_needed cached age_ms=%lu az=%.1f el=%.1f\n",
               (unsigned long)(now - g_last_music_tick), g_latest_music_az_deg, g_latest_music_el_deg);
        fflush(stdout);
        return;
    }

    int n = MAX_SAMPLES;
    if (n > DOPPLER_INTEGRATION_LEN) n = DOPPLER_INTEGRATION_LEN;

    music_algorithm(xi_all, xq_all, n, g_latest_az_spec, g_latest_el_spec);
    g_last_music_tick = now;

    int best_az = 0, best_el = 0;
    double max_az = -1.0, max_el = -1.0;
    double sum_az = 0.0;

    for (int az = 0; az < 360; az++) {
        sum_az += g_latest_az_spec[az];
        if (g_latest_az_spec[az] > max_az) {
            max_az = g_latest_az_spec[az];
            best_az = az;
        }
    }
    for (int el = 0; el < 90; el++) {
        if (g_latest_el_spec[el] > max_el) {
            max_el = g_latest_el_spec[el];
            best_el = el;
        }
    }

    double mean_az = sum_az / 360.0;
    double peak_ratio = (mean_az > 1e-12) ? (max_az / mean_az) : 0.0;

    /* Store raw MUSIC azimuth; per-SDR calibration offset is applied via apply_music_offset_for_sdr() */
    double az_deg = clamp_deg360((double)best_az);
    double el_deg = (double)best_el;

    g_latest_music_az_deg = az_deg;
    g_latest_music_el_deg = el_deg;
    g_latest_music_valid  = (max_az > 0.0 && peak_ratio > 1.25 && isfinite(az_deg));

    printf("[EXTRA-DBG] update_music_direction_if_needed best_az=%d max_az=%.3e mean_az=%.3e ratio=%.2f best_el=%d valid=%d\n",
           best_az, max_az, mean_az, peak_ratio, best_el, g_latest_music_valid ? 1 : 0);
    fflush(stdout);
}

static int collect_sdr_peaks(int sdr, DetectionPeak *out_peaks, int max_peaks) {
    if (!out_peaks || max_peaks <= 0) return 0;
    if (sdr < 0 || sdr >= MAX_DEVICES) return 0;

    DWORD now_sdr1 = GetTickCount();
    if (sdr == 1 && (now_sdr1 - g_last_sdr1_dbg_ms >= 2000)) {
        printf("[SDR1-RD-DBG] sdr=1 seen=[%d,%d] ser=%s freq=%.0f\n",
               seen[sdr * 2], seen[sdr * 2 + 1],
               cfg.transmitters[sdr].serial, cfg.transmitters[sdr].freq_hz);
        fflush(stdout);
        g_last_sdr1_dbg_ms = now_sdr1;
    }

    printf("[STEP-DBG] collect_sdr_peaks sdr=%d -> calculate_range_doppler_map\n", sdr);
    fflush(stdout);

    static float rd_map[LAGS][DOPPLERS];
    memset(rd_map, 0, sizeof(rd_map));
    calculate_range_doppler_map(sdr, rd_map);

    printf("[STEP-DBG] collect_sdr_peaks sdr=%d <- calculate_range_doppler_map ok\n", sdr);
    fflush(stdout);

    if (sdr_started[sdr]) {
        memcpy(g_last_rd_map, rd_map, sizeof(g_last_rd_map));
        g_has_last_rd_map = true;
    }

    printf("[STEP-DBG] collect_sdr_peaks sdr=%d -> detect_targets_2d_cfar\n", sdr);
    fflush(stdout);

    index_t cfar_peaks[MAX_TARGETS][2];
    memset(cfar_peaks, 0, sizeof(cfar_peaks));
    int num_cfar = 0;
    detect_targets_2d_cfar(rd_map, cfar_peaks, &num_cfar);
    if (num_cfar > MAX_TARGETS) num_cfar = MAX_TARGETS;

    printf("[STEP-DBG] collect_sdr_peaks sdr=%d <- detect_targets_2d_cfar ok (num_cfar=%d)\n", sdr, num_cfar);
    fflush(stdout);

    double est_noise_floor = estimate_rd_map_noise_floor_local(rd_map);
    DWORD now_snr = GetTickCount();
    if (now_snr - g_last_snr_ref_dbg_ms >= 2000) {
        printf("[DBG-SNR-REF] sdr=%d est_nf=%.3e legacy_ref=1.000e-04 num_cfar=%d\n",
               sdr, est_noise_floor, num_cfar);
        fflush(stdout);
        g_last_snr_ref_dbg_ms = now_snr;
    }

    double tx_e = 0.0, tx_n = 0.0, tx_u = 0.0;
    get_tx_enu_meters(sdr, &tx_e, &tx_n, &tx_u);

    const double min_spd_lim = cfg.min_velocity_kph / 3.6;
    const double max_spd_lim = cfg.max_speed_mps;

    DetectionPeak staged_peaks[MAX_TARGETS * 2];
    int staged_count = 0;
    int skip_spd = 0;
    int skip_bin = 0;
    double max_kept_snr = 0.0;

    /* Step 3: Filter candidate CFAR detections by range & speed limits first */
    for (int i = 0; i < num_cfar && staged_count < (MAX_TARGETS * 2); i++) {
        int r_bin = (int)cfar_peaks[i][0];
        int d_bin = (int)cfar_peaks[i][1];
        if (r_bin <= 2 || r_bin >= LAGS || d_bin < 0 || d_bin >= DOPPLERS) {
            printf("[EXTRA-DBG] collect_sdr_peaks skip_bin sdr=%d i=%d r_bin=%d d_bin=%d\n",
                   sdr, i, r_bin, d_bin);
            fflush(stdout);
            skip_bin++;
            continue;
        }

        double ref_r = (double)r_bin;
        double ref_d = (double)d_bin;
        refine_rd_peak_subbin(rd_map, r_bin, d_bin, &ref_r, &ref_d);
        if (!isfinite(ref_d)) ref_d = (double)d_bin;

        double eff_sr = get_effective_sample_rate_local();
        double d_hz = ((ref_d - (DOPPLERS / 2.0)) * eff_sr) / (double)DOPPLERS;
        double spd = fabs(doppler_hz_to_speed_mps(d_hz, sdr));
        if (staged_count < 5 || !isfinite(spd) || spd < min_spd_lim || spd > max_spd_lim) {
            printf("[DBG-DOP] sdr=%d r=%d d_bin=%d(%.3f) eff_sr=%.1f dopplers=%d d_hz=%.2f spd=%.2f\n",
                   sdr, r_bin, d_bin, ref_d, eff_sr, DOPPLERS, d_hz, spd);
        }
        if (!isfinite(spd) || spd < min_spd_lim || spd > max_spd_lim) {
            printf("[EXTRA-DBG] collect_sdr_peaks skip_spd sdr=%d r_bin=%d d_bin=%d spd=%.2f lim=[%.2f,%.2f]\n",
                   sdr, r_bin, d_bin, spd, min_spd_lim, max_spd_lim);
            fflush(stdout);
            skip_spd++;
            continue;
        }

        double cell_pwr = (double)rd_map[r_bin][d_bin];
        double snr_db = (cell_pwr > est_noise_floor && est_noise_floor > 0.0)
                        ? (10.0 * log10(cell_pwr / est_noise_floor)) : 0.0;
        if (!isfinite(snr_db)) snr_db = 0.0;
        if (snr_db > max_kept_snr) max_kept_snr = snr_db;

        DetectionPeak pk;
        memset(&pk, 0, sizeof(pk));
        pk.sdr = sdr;
        pk.range_bin = r_bin;
        pk.doppler_bin = d_bin;
        pk.doppler_hz = d_hz;
        pk.excess_range_m = range_bin_to_excess_m(r_bin);
        pk.bistatic_range_m = compute_bistatic_range_m(sdr, r_bin, tx_e, tx_n, tx_u);
        pk.speed_mps = spd;
        pk.snr = snr_db;
        printf("[DBG-PEAK] sdr=%d r_bin=%d d_bin=%d(%.3f) d_hz=%.2f excess_m=%.1f bist_m=%.1f spd_mps=%.2f pwr=%.3e nf=%.3e snr=%.1f\n",
               sdr, r_bin, d_bin, ref_d, d_hz, pk.excess_range_m, pk.bistatic_range_m, pk.speed_mps,
               cell_pwr, est_noise_floor, pk.snr);
        staged_peaks[staged_count++] = pk;
    }

    /* Step 3: After speed filtering, sort speed-valid peaks by SNR descending and keep top max_peaks */
    for (int i = 0; i < staged_count - 1; i++) {
        for (int j = 0; j < staged_count - i - 1; j++) {
            if (staged_peaks[j].snr < staged_peaks[j + 1].snr) {
                DetectionPeak tmp = staged_peaks[j];
                staged_peaks[j] = staged_peaks[j + 1];
                staged_peaks[j + 1] = tmp;
            }
        }
    }

    int count = (staged_count < max_peaks) ? staged_count : max_peaks;
    for (int i = 0; i < count; i++) {
        out_peaks[i] = staged_peaks[i];
        printf("[EXTRA-DBG] collect_sdr_peaks kept[%d] sdr=%d r_bin=%d d_bin=%d snr=%.2f spd=%.2f\n",
               i, sdr, out_peaks[i].range_bin, out_peaks[i].doppler_bin, out_peaks[i].snr, out_peaks[i].speed_mps);
        fflush(stdout);
    }

    DWORD now = GetTickCount();
    if (now - g_last_step3_peak_dbg_ms >= 2000) {
        double top1_snr = (count > 0) ? out_peaks[0].snr : 0.0;
        double last1_snr = (count > 0) ? out_peaks[count - 1].snr : 0.0;
        printf("[STEP3-PEAK-DBG] sdr=%d freq_MHz=%.1f cfar=%d skip_bin=%d skip_spd=%d spd_ok=%d kept=%d nf=%.3e snr_range=[%.1f..%.1f]\n",
               sdr, get_tx_freq_hz_local(sdr) / 1e6, num_cfar, skip_bin, skip_spd,
               staged_count, count, est_noise_floor, last1_snr, top1_snr);
        fflush(stdout);
        g_last_step3_peak_dbg_ms = now;
    }
    if (now - g_last_peak_sort_dbg_ms >= 2000) {
        double top_snr = (count > 0) ? out_peaks[0].snr : 0.0;
        printf("[DBG-PEAK-SORT] sdr=%d cfar=%d spd_ok=%d kept=%d skip_spd=%d top_snr=%.1f\n",
               sdr, num_cfar, staged_count, count, skip_spd, top_snr);
        fflush(stdout);
        g_last_peak_sort_dbg_ms = now;
    }
    if (now - g_last_peak_snr_floor_dbg_ms >= 2000) {
        printf("[DBG-PEAK-SNR-FLOOR] sdr=%d cfar=%d kept=%d est_nf=%.3e max_snr_db=%.1f\n",
               sdr, num_cfar, count, est_noise_floor, max_kept_snr);
        fflush(stdout);
        g_last_peak_snr_floor_dbg_ms = now;
    }
    if (now - g_last_peak_dbg_ms >= 2000) {
        printf("[PEAK-DBG] sdr=%d cfar=%d kept=%d skip_spd=%d (spd_lim=[%.1f,%.1f]m/s)\n",
               sdr, num_cfar, count, skip_spd, min_spd_lim, max_spd_lim);
        fflush(stdout);
        g_last_peak_dbg_ms = now;
    }

    return count;
}

static void publish_one_sdr_validation_observations(
    const DetectionPeak peaks[MAX_DEVICES][MAX_TARGETS * 2],
    const int peak_counts[MAX_DEVICES],
    int active_sdr_peaks,
    bool music_valid_flag,
    double music_az_deg,
    double music_el_deg,
    DWORD now_ms)
{
    static TrackedTarget one_sdr_obs[MAX_TARGETS];
    int obs_count = 0;
    memset(one_sdr_obs, 0, sizeof(one_sdr_obs));

    if (active_sdr_peaks == 1) {
        for (int s = 0; s < MAX_DEVICES && obs_count < MAX_TARGETS; s++) {
            for (int p = 0; p < peak_counts[s] && obs_count < MAX_TARGETS; p++) {
                const DetectionPeak *pk = &peaks[s][p];
                if (!isfinite(pk->bistatic_range_m) || pk->bistatic_range_m <= 0.0) continue;
                if (!isfinite(pk->speed_mps) || !isfinite(pk->doppler_hz)) continue;

                TrackedTarget item;
                memset(&item, 0, sizeof(item));
                item.id = obs_count + 1;
                item.track_uid = 0;
                item.detecting_sdr = pk->sdr;
                item.range_bin = pk->range_bin;
                item.doppler_bin = pk->doppler_bin;
                item.doppler_hz = pk->doppler_hz;
                item.bistatic_range_m = pk->bistatic_range_m;
                item.range = pk->excess_range_m;
                item.velocity = pk->speed_mps;
                item.radial_velocity_mps = pk->speed_mps;
                item.ukf_speed_mps = NAN;
                item.peak_snr_db = pk->snr;
                item.confidence = (pk->snr > 0.0) ? fmin(0.99, fmax(0.1, pk->snr / 25.0)) : 0.1;
                item.last_update = now_ms;
                item.position_valid = false;
                item.latitude = NAN;
                item.longitude = NAN;
                item.altitude = NAN;
                item.ellipse_residual_m = NAN;
                if (music_valid_flag) {
                    item.azimuth = apply_music_offset_for_sdr(music_az_deg, pk->sdr);
                    item.yagi_azimuth_deg = item.azimuth;
                    item.elevation = music_el_deg;
                } else {
                    item.azimuth = NAN;
                    item.yagi_azimuth_deg = NAN;
                    item.elevation = NAN;
                }
                strncpy(item.matched_callsign, "No Match", sizeof(item.matched_callsign) - 1);
                item.matched_callsign[sizeof(item.matched_callsign) - 1] = '\0';

                one_sdr_obs[obs_count++] = item;
                printf("[1SDR-VAL-DBG] obs[%d] sdr=%d freq_MHz=%.1f r_bin=%d d_bin=%d d_hz=%.2f bist_m=%.1f excess_m=%.1f spd_mps=%.2f snr_db=%.1f music_ok=%d az=%.1f\n",
                       obs_count - 1, pk->sdr, get_tx_freq_hz_local(pk->sdr) / 1e6,
                       pk->range_bin, pk->doppler_bin, pk->doppler_hz,
                       pk->bistatic_range_m, pk->excess_range_m, pk->speed_mps, pk->snr,
                       music_valid_flag ? 1 : 0, item.azimuth);
                fflush(stdout);
            }
        }
    }

    set_one_sdr_validation_observations(one_sdr_obs, obs_count);

    if (now_ms - g_last_1sdr_val_dbg_ms >= 2000) {
        printf("[1SDR-VAL-SUMMARY] active_sdr_peaks=%d published_1sdr_obs=%d music_valid=%d\n",
               active_sdr_peaks, obs_count, music_valid_flag ? 1 : 0);
        fflush(stdout);
        g_last_1sdr_val_dbg_ms = now_ms;
    }
}

static void update_ukf_and_tracked_targets(
    const MultilaterationCandidate *cands, int num_cands,
    bool music_valid_flag, DWORD now_ms)
{
    int max_age_ms = cfg.max_track_age_ms;
    double min_spd_lim = cfg.min_velocity_kph / 3.6;
    const double assoc_gate_m = 12000.0;
    const double new_track_min_sep_m = 12000.0;

    {
        static DWORD g_last_gate_consistency_dbg_ms = 0;
        DWORD now_g = GetTickCount();
        if (now_g - g_last_gate_consistency_dbg_ms >= 2000) {
            double sigma_horiz_m = 0.0;
            double sigma_lat_rad = sqrt(cfg.ukf_measurement_noise[0]);
            double sigma_lon_rad = sqrt(cfg.ukf_measurement_noise[1]);
            double sigma_lat_m = rad2deg(sigma_lat_rad) * 111320.0;
            double sigma_lon_m = rad2deg(sigma_lon_rad) * 111320.0 * cos(deg2rad(cfg.sdr_position.lat));
            sigma_horiz_m = sqrt(sigma_lat_m * sigma_lat_m + sigma_lon_m * sigma_lon_m);
            printf("[DBG-GATE-CONSISTENCY] assoc_gate_m=%.1f new_track_min_sep_m=%.1f "
                   "sigma_horiz_m=%.1f gate_sigmas=%.2f (ukf_measurement_noise=[%.3e,%.3e,%.3e])\n",
                   assoc_gate_m, new_track_min_sep_m, sigma_horiz_m,
                   (sigma_horiz_m > 1e-9) ? (assoc_gate_m / sigma_horiz_m) : 0.0,
                   cfg.ukf_measurement_noise[0], cfg.ukf_measurement_noise[1], cfg.ukf_measurement_noise[2]);
            fflush(stdout);
            g_last_gate_consistency_dbg_ms = now_g;
        }
    }

    printf("[EXTRA-DBG] update_ukf_and_tracked_targets enter num_cands=%d music_ok=%d now_ms=%lu max_age_ms=%d\n",
           num_cands, music_valid_flag ? 1 : 0, (unsigned long)now_ms, max_age_ms);
    fflush(stdout);

    for (int t = 0; t < MAX_TARGETS; t++) {
        if (g_ukf_tracks[t].active && (now_ms - g_ukf_tracks[t].last_update) > (DWORD)max_age_ms) {
            printf("[EXTRA-DBG] ukf track expired slot=%d id=%d uid=%u age_ms=%lu\n",
                   t, g_ukf_tracks[t].id, g_ukf_tracks[t].track_uid,
                   (unsigned long)(now_ms - g_ukf_tracks[t].last_update));
            fflush(stdout);
            g_ukf_tracks[t].active = false;
            g_ukf_tracks[t].track_uid = 0;
            g_ukf_tracks[t].dimension_mode = 0;
        }
    }

    bool cand_used[MAX_TARGETS] = { false };
    int updated_cnt = 0;
    int pred_only_cnt = 0;

    for (int t = 0; t < MAX_TARGETS; t++) {
        if (!g_ukf_tracks[t].active) continue;

        double raw_dt = (now_ms > g_ukf_tracks[t].last_update)
                        ? ((double)(now_ms - g_ukf_tracks[t].last_update) / 1000.0) : 0.1;
        double dt = raw_dt;
        if (dt > 5.0) dt = 5.0;
        if (dt < 0.01) dt = 0.01;

        ukf_predict(&g_ukf_tracks[t], dt);

        int best_c = -1;
        double best_dist = assoc_gate_m;
        for (int c = 0; c < num_cands; c++) {
            if (cand_used[c] || !cands[c].valid) continue;
            double dx = cands[c].x - g_ukf_tracks[t].x[0];
            double dy = cands[c].y - g_ukf_tracks[t].x[2];
            double dz = cands[c].z - g_ukf_tracks[t].x[4];
            double dist = sqrt(dx*dx + dy*dy + dz*dz);
            if (now_ms - g_last_cand_match_dbg_ms >= 2000) {
                printf("[DBG-CAND-MATCH] slot=%d uid=%u cand=%d dist=%.1f gate=%.1f cand_spd=%.2f cand_az=%.1f mode=%d\n",
                       t, g_ukf_tracks[t].track_uid, c, dist, assoc_gate_m,
                       cands[c].speed_mps, cands[c].azimuth_deg, cands[c].dimension_mode);
                fflush(stdout);
                g_last_cand_match_dbg_ms = now_ms;
            }
            if (dist < best_dist) {
                best_dist = dist;
                best_c = c;
            }
        }

        if (best_c >= 0) {
            double z[3] = {
                deg2rad(cands[best_c].lat),
                deg2rad(cands[best_c].lon),
                cands[best_c].alt
            };
            ukf_update(&g_ukf_tracks[t], z);
            g_ukf_tracks[t].last_update = now_ms;
            g_ukf_tracks[t].confidence = cands[best_c].confidence;
            g_ukf_tracks[t].prev_azimuth = cands[best_c].azimuth_deg;
            g_ukf_tracks[t].prev_altitude = cands[best_c].alt;
            g_ukf_tracks[t].dimension_mode = cands[best_c].dimension_mode;
            cand_used[best_c] = true;
            updated_cnt++;
            printf("[EXTRA-DBG] ukf track updated slot=%d id=%d cand=%d dist=%.1f mode=%d\n",
                   t, g_ukf_tracks[t].id, best_c, best_dist, g_ukf_tracks[t].dimension_mode);
            fflush(stdout);
        } else {
            pred_only_cnt++;
            printf("[EXTRA-DBG] ukf track predicted only slot=%d id=%d raw_dt=%.3f dt=%.3f mode=%d\n",
                   t, g_ukf_tracks[t].id, raw_dt, dt, g_ukf_tracks[t].dimension_mode);
            fflush(stdout);
        }
    }

    for (int c = 0; c < num_cands; c++) {
        if (cand_used[c] || !cands[c].valid || !isfinite(cands[c].speed_mps)) continue;

        bool too_close_existing = false;
        for (int t = 0; t < MAX_TARGETS; t++) {
            if (!g_ukf_tracks[t].active) continue;
            double dx = cands[c].x - g_ukf_tracks[t].x[0];
            double dy = cands[c].y - g_ukf_tracks[t].x[2];
            double dz = cands[c].z - g_ukf_tracks[t].x[4];
            if (sqrt(dx*dx + dy*dy + dz*dz) < new_track_min_sep_m) {
                too_close_existing = true;
                break;
            }
        }
        if (too_close_existing) {
            printf("[EXTRA-DBG] skip new ukf track cand=%d too close to existing\n", c);
            fflush(stdout);
            continue;
        }

        int free_slot = -1;
        for (int t = 0; t < MAX_TARGETS; t++) {
            if (!g_ukf_tracks[t].active) {
                free_slot = t;
                break;
            }
        }
        if (free_slot >= 0) {
            double az_rad = deg2rad(cands[c].azimuth_deg);
            double el_rad = deg2rad(cands[c].elevation_deg);
            double dir_e = cos(el_rad) * sin(az_rad);
            double dir_n = cos(el_rad) * cos(az_rad);
            double dir_u = sin(el_rad);
            double spd = cands[c].speed_mps;

            double init_state[6] = {
                cands[c].x, spd * dir_e,
                cands[c].y, spd * dir_n,
                cands[c].z, spd * dir_u
            };
            /* Per-axis initial position covariance from cfg.ukf_measurement_noise.
             * [0] = latitude variance (rad^2), [1] = longitude variance (rad^2),
             * [2] = altitude variance (m^2). Convert lat/lon rad^2 to metres^2
             * at the site latitude so all three state axes carry consistent units. */
            double sigma_lat_rad = sqrt(cfg.ukf_measurement_noise[0]);
            double sigma_lon_rad = sqrt(cfg.ukf_measurement_noise[1]);
            double sigma_lat_deg = rad2deg(sigma_lat_rad);
            double sigma_lon_deg = rad2deg(sigma_lon_rad);
            double cos_site_lat = cos(deg2rad(cfg.sdr_position.lat));
            double sigma_east_m  = sigma_lon_deg * 111320.0 * cos_site_lat;
            double sigma_north_m = sigma_lat_deg * 111320.0;
            double sigma_up_m    = sqrt(cfg.ukf_measurement_noise[2]);
            if (!isfinite(sigma_east_m)  || sigma_east_m  <= 0.0) sigma_east_m  = sigma_north_m;
            if (!isfinite(sigma_north_m) || sigma_north_m <= 0.0) sigma_north_m = sigma_east_m;
            if (!isfinite(sigma_up_m)    || sigma_up_m    <= 0.0) sigma_up_m    = sigma_north_m;

            double p_pos_e_init = sigma_east_m  * sigma_east_m;
            double p_pos_n_init = sigma_north_m * sigma_north_m;
            double p_pos_u_init = sigma_up_m    * sigma_up_m;
            double p_vel_init = cfg.ukf_process_noise[1] * cfg.ukf_process_noise[1] * 1000.0;
            double init_cov[6][6] = {
                {p_pos_e_init, 0, 0, 0, 0, 0},
                {0, p_vel_init, 0, 0, 0, 0},
                {0, 0, p_pos_n_init, 0, 0, 0},
                {0, 0, 0, p_vel_init, 0, 0},
                {0, 0, 0, 0, p_pos_u_init, 0},
                {0, 0, 0, 0, 0, p_vel_init}
            };
            printf("[DBG-UKF-INIT-COV] sigma_e_m=%.2f sigma_n_m=%.2f sigma_u_m=%.2f p_vel_init=%.2f "
                   "(from ukf_measurement_noise=[%.3e,%.3e,%.3e], ukf_process_noise[1]=%.3f)\n",
                   sigma_east_m, sigma_north_m, sigma_up_m, p_vel_init,
                   cfg.ukf_measurement_noise[0], cfg.ukf_measurement_noise[1], cfg.ukf_measurement_noise[2],
                   cfg.ukf_process_noise[1]);
            fflush(stdout);
            ukf_init(&g_ukf_tracks[free_slot], init_state, init_cov);
            g_ukf_tracks[free_slot].active = true;
            g_ukf_tracks[free_slot].id = free_slot + 1;
            g_ukf_tracks[free_slot].track_uid = next_track_uid++;
            g_ukf_tracks[free_slot].last_update = now_ms;
            g_ukf_tracks[free_slot].confidence = cands[c].confidence;
            g_ukf_tracks[free_slot].prev_azimuth = cands[c].azimuth_deg;
            g_ukf_tracks[free_slot].prev_altitude = cands[c].alt;
            g_ukf_tracks[free_slot].dimension_mode = cands[c].dimension_mode;
            cand_used[c] = true;
            printf("[EXTRA-DBG] init new ukf track slot=%d id=%d uid=%u cand=%d spd=%.2f mode=%d\n",
                   free_slot, g_ukf_tracks[free_slot].id, g_ukf_tracks[free_slot].track_uid,
                   c, spd, g_ukf_tracks[free_slot].dimension_mode);
            fflush(stdout);
        }
    }

    g_tracked_count = 0;
    g_tracked_3d_count = 0;
    g_tracked_2d_count = 0;
    bool cand_claimed[MAX_TARGETS] = { false };

    for (int t = 0; t < MAX_TARGETS && g_tracked_count < MAX_TARGETS; t++) {
        if (!g_ukf_tracks[t].active) continue;

        double lat = 0.0, lon = 0.0, alt = 0.0;
        enu_to_lla_local(g_ukf_tracks[t].x[0], g_ukf_tracks[t].x[2], g_ukf_tracks[t].x[4],
                         &lat, &lon, &alt);

        int matched_c = -1;
        double best_match_dist = assoc_gate_m;
        for (int c = 0; c < num_cands; c++) {
            if (!cands[c].valid || cand_claimed[c]) continue;
            double dx = cands[c].x - g_ukf_tracks[t].x[0];
            double dy = cands[c].y - g_ukf_tracks[t].x[2];
            double dz = cands[c].z - g_ukf_tracks[t].x[4];
            double dist = sqrt(dx*dx + dy*dy + dz*dz);
            if (dist < best_match_dist) {
                best_match_dist = dist;
                matched_c = c;
            }
        }
        if (matched_c >= 0) {
            cand_claimed[matched_c] = true;
        }

        TrackedTarget tr;
        memset(&tr, 0, sizeof(tr));
        tr.id = g_ukf_tracks[t].id;
        tr.track_uid = g_ukf_tracks[t].track_uid;
        tr.latitude = lat;
        tr.longitude = lon;
        tr.altitude = alt;
        tr.last_update = g_ukf_tracks[t].last_update;
        tr.confidence = g_ukf_tracks[t].confidence;
        tr.peak_snr_db = NAN;

        int dim_mode = (matched_c >= 0)
                       ? cands[matched_c].dimension_mode
                       : ((g_ukf_tracks[t].dimension_mode == 2) ? 2 : 3);

        bool trilat_pos_ok = isfinite(lat) && isfinite(lon) && isfinite(alt) &&
                             (matched_c >= 0 || dim_mode == 3);
        tr.position_valid = trilat_pos_ok || music_valid_flag;

        if (dim_mode == 2) {
            g_tracked_2d_count++;
        } else {
            g_tracked_3d_count++;
        }

        if (matched_c >= 0) {
            tr.range = cands[matched_c].range_m;
            tr.bistatic_range_m = cands[matched_c].bistatic_range_m;
            tr.velocity = cands[matched_c].speed_mps;
            tr.radial_velocity_mps = cands[matched_c].speed_mps;
            tr.ukf_speed_mps = cands[matched_c].speed_mps;
            tr.azimuth = cands[matched_c].azimuth_deg;
            tr.elevation = cands[matched_c].elevation_deg;
            tr.yagi_azimuth_deg = cands[matched_c].azimuth_deg;
            tr.ellipse_residual_m = cands[matched_c].residual_m;
            tr.detecting_sdr = cands[matched_c].primary_sdr;
            tr.range_bin = cands[matched_c].primary_range_bin;
            tr.doppler_bin = cands[matched_c].primary_doppler_bin;
            tr.doppler_hz = cands[matched_c].primary_doppler_hz;
        } else {
            double vx = g_ukf_tracks[t].x[1];
            double vy = g_ukf_tracks[t].x[3];
            double vz = g_ukf_tracks[t].x[5];
            double raw_spd = sqrt(vx*vx + vy*vy + vz*vz);
            double spd = raw_spd;
            if (!isfinite(spd)) {
                spd = min_spd_lim;
            } else if (spd > cfg.max_speed_mps && cfg.max_speed_mps > 0.0) {
                double s_lim = cfg.max_speed_mps / spd;
                g_ukf_tracks[t].x[1] *= s_lim;
                g_ukf_tracks[t].x[3] *= s_lim;
                g_ukf_tracks[t].x[5] *= s_lim;
                spd = cfg.max_speed_mps;
            }
            if (now_ms - g_last_ukf_pred_spd_dbg_ms >= 2000) {
                printf("[DBG-UKF-PRED-SPD] uid=%u raw_spd=%.2f clamped_spd=%.2f v=(%.1f,%.1f,%.1f)\n",
                       g_ukf_tracks[t].track_uid, raw_spd, spd,
                       g_ukf_tracks[t].x[1], g_ukf_tracks[t].x[3], g_ukf_tracks[t].x[5]);
                fflush(stdout);
                g_last_ukf_pred_spd_dbg_ms = now_ms;
            }
            tr.velocity = spd;
            tr.ukf_speed_mps = spd;
            tr.azimuth = g_ukf_tracks[t].prev_azimuth;
            tr.elevation = music_valid_flag ? g_latest_music_el_deg : NAN;
            tr.yagi_azimuth_deg = tr.azimuth;
        }

        printf("[EXTRA-DBG] tracked_target[%d] id=%d uid=%u mode=%d matched_c=%d pos_ok=%d spd=%.2f az=%.1f\n",
               g_tracked_count, tr.id, tr.track_uid, dim_mode, matched_c,
               tr.position_valid ? 1 : 0, tr.velocity, tr.azimuth);
        fflush(stdout);

        g_tracked_dim_mode[g_tracked_count] = dim_mode;
        g_tracked_targets[g_tracked_count++] = tr;
    }

    int max_per_dev = cfg.target_output.max_targets_per_device;

    for (int d = 0; d < MAX_DEVICES; d++) {
        int out_cnt = 0;
        for (int i = 0; i < g_tracked_count && out_cnt < max_per_dev; i++) {
            TargetPosition tp;
            memset(&tp, 0, sizeof(tp));
            tp.latitude = g_tracked_targets[i].latitude;
            tp.longitude = g_tracked_targets[i].longitude;
            tp.altitude = g_tracked_targets[i].altitude;
            tp.velocity = g_tracked_targets[i].velocity;
            tp.confidence = g_tracked_targets[i].confidence;
            tp.azimuth = g_tracked_targets[i].azimuth;
            tp.last_time_ms = g_tracked_targets[i].last_update;
            sdr_targets[d][out_cnt++] = tp;
        }
        sdr_target_counts[d] = out_cnt;
    }

    if (now_ms - g_last_ukf_fix6_dbg_ms >= 2000) {
        printf("[UKF-FIX6-DBG] gate=%.1f updated=%d pred_only=%d cands=%d tracked=%d (3d=%d,2d=%d)\n",
               assoc_gate_m, updated_cnt, pred_only_cnt, num_cands,
               g_tracked_count, g_tracked_3d_count, g_tracked_2d_count);
        fflush(stdout);
        g_last_ukf_fix6_dbg_ms = now_ms;
    }

    if (now_ms - g_last_ukf_detail_dbg_ms >= 2000) {
        int active_slots = 0;
        for (int t = 0; t < MAX_TARGETS; t++) {
            if (g_ukf_tracks[t].active) active_slots++;
        }
        printf("[DBG-UKF-DETAIL] active_slots=%d tracked=%d (3d=%d,2d=%d) max_per_dev=%d\n",
               active_slots, g_tracked_count, g_tracked_3d_count, g_tracked_2d_count, max_per_dev);
        fflush(stdout);
        g_last_ukf_detail_dbg_ms = now_ms;
    }
}

void process_radar_frame(void) {
    DWORD t_start = GetTickCount();

    EnterCriticalSection(&cs);
    bool has_data = data_is_valid;
    int s0 = seen[0], s1 = seen[1];
    int s2 = (MAX_DEVICES > 1) ? seen[2] : -1;
    int s3 = (MAX_DEVICES > 1) ? seen[3] : -1;
    int s4 = (MAX_DEVICES > 2) ? seen[4] : -1;
    int s5 = (MAX_DEVICES > 2) ? seen[5] : -1;
    LeaveCriticalSection(&cs);
    if (!has_data) {
        if (t_start - g_last_gate_dbg_ms >= 2000) {
            printf("[PROC-GATE] skip: data_is_valid=0 sdr_started=[%d,%d,%d]\n",
                   sdr_started[0] ? 1 : 0, sdr_started[1] ? 1 : 0, sdr_started[2] ? 1 : 0);
            fflush(stdout);
            g_last_gate_dbg_ms = t_start;
        }
        return;
    }

    if (t_start - g_last_sdr1_dbg_ms >= 2000) {
        printf("[SDR1-GATE-DBG] proc_frame valid=%d started=[%d,%d,%d] seen=[%d,%d,%d,%d,%d,%d]\n",
               has_data ? 1 : 0,
               sdr_started[0] ? 1 : 0, sdr_started[1] ? 1 : 0, sdr_started[2] ? 1 : 0,
               s0, s1, s2, s3, s4, s5);
        fflush(stdout);
    }

    printf("[STEP-DBG] process_radar_frame enter -> update_music_direction_if_needed\n");
    fflush(stdout);
    update_music_direction_if_needed();
    printf("[STEP-DBG] <- update_music_direction_if_needed ok (valid=%d az=%.1f)\n",
           g_latest_music_valid ? 1 : 0, g_latest_music_az_deg);
    fflush(stdout);

    DetectionPeak peaks[MAX_DEVICES][MAX_TARGETS * 2];
    int peak_counts[MAX_DEVICES] = { 0, 0, 0 };

    for (int d = 0; d < MAX_DEVICES; d++) {
        if (!sdr_started[d]) {
            printf("[STEP-DBG] skip sdr=%d (sdr_started=0)\n", d);
            fflush(stdout);
            continue;
        }
        printf("[STEP-DBG] -> collect_sdr_peaks d=%d\n", d);
        fflush(stdout);
        peak_counts[d] = collect_sdr_peaks(d, peaks[d], MAX_TARGETS * 2);
        printf("[STEP-DBG] <- collect_sdr_peaks d=%d count=%d\n", d, peak_counts[d]);
        fflush(stdout);
    }

    printf("[STEP-DBG] -> get_tx_enu_meters & triplet loop (peaks=[%d,%d,%d])\n",
           peak_counts[0], peak_counts[1], peak_counts[2]);
    fflush(stdout);

    double tx_e[MAX_DEVICES], tx_n[MAX_DEVICES], tx_u[MAX_DEVICES];
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (sdr_started[i] || cfg.transmitters[i].serial[0] != '\0') {
            get_tx_enu_meters(i, &tx_e[i], &tx_n[i], &tx_u[i]);
        } else {
            tx_e[i] = 0.0; tx_n[i] = 0.0; tx_u[i] = 0.0;
        }
    }

    MultilaterationCandidate cands[MAX_TARGETS];
    int num_cands = 0;
    int cands_3d = 0;
    int cands_2d = 0;
    int iters = 0;
    int trilat_ok = 0;
    int fail_dop = 0, fail_tri = 0, fail_res = 0, fail_spd = 0, fail_ex = 0;
    double best_res = DBL_MAX;
    double active_resid_max_m = cfg.validation.ellipse_residual_max_m;
    double min_spd_lim = cfg.min_velocity_kph / 3.6;

    int cap = MAX_TARGETS * MAX_DEVICES * 2;
    int loop_cnt[MAX_DEVICES] = {
        (peak_counts[0] > 0) ? peak_counts[0] : 0,
        (peak_counts[1] > 0) ? peak_counts[1] : 0,
        (peak_counts[2] > 0) ? peak_counts[2] : 0
    };
    int active_sdr_peaks = (loop_cnt[0] > 0 ? 1 : 0) + (loop_cnt[1] > 0 ? 1 : 0) + (loop_cnt[2] > 0 ? 1 : 0);

    printf("[EXTRA-DBG] process_radar_frame active_sdr_peaks=%d cap=%d resid_max=%.1f min_spd=%.2f max_spd=%.2f\n",
           active_sdr_peaks, cap, active_resid_max_m, min_spd_lim, cfg.max_speed_mps);
    fflush(stdout);

    publish_one_sdr_validation_observations(
        (const DetectionPeak (*)[MAX_TARGETS * 2])peaks,
        peak_counts,
        active_sdr_peaks,
        g_latest_music_valid,
        g_latest_music_az_deg,
        g_latest_music_el_deg,
        t_start);

    if (active_sdr_peaks == MAX_DEVICES) {
        for (int i0 = 0; i0 < loop_cnt[0] && iters < cap; i0++) {
            for (int i1 = 0; i1 < loop_cnt[1] && iters < cap; i1++) {
                for (int i2 = 0; i2 < loop_cnt[2] && iters < cap; i2++) {
                    iters++;
                    MultilaterationCandidate cand;
                    build_candidate_from_triplet(
                        &peaks[0][i0], &peaks[1][i1], &peaks[2][i2],
                        tx_e, tx_n, tx_u,
                        g_latest_music_az_deg, g_latest_music_el_deg, g_latest_music_valid,
                        &cand);

                    if (!cand.valid || cand.range_m <= 0.0) {
                        fail_tri++;
                        continue;
                    }
                    if (cand.residual_m < best_res) best_res = cand.residual_m;
                    if (cand.residual_m > active_resid_max_m || cand.residual_m < 0.05) {
                        fail_res++;
                        continue;
                    }
                    if (!isfinite(cand.speed_mps) || cand.speed_mps < min_spd_lim || cand.speed_mps > cfg.max_speed_mps) {
                        fail_spd++;
                        continue;
                    }
                    trilat_ok++;
                    if (cand.alt < cfg.altitude_min_m || cand.alt > cfg.altitude_max_m) {
                        fail_ex++;
                        continue;
                    }
                    if (isfinite(cfg.min_confidence) && cand.confidence < cfg.min_confidence) {
                        printf("[EXTRA-DBG] 3d cand rejected by min_confidence conf=%.3f min_conf=%.3f\n",
                               cand.confidence, cfg.min_confidence);
                        fflush(stdout);
                        continue;
                    }

                    if (num_cands < MAX_TARGETS) {
                        cands[num_cands++] = cand;
                    } else {
                        int worst_idx = 0;
                        for (int k = 1; k < MAX_TARGETS; k++) {
                            if (cands[k].residual_m > cands[worst_idx].residual_m) {
                                worst_idx = k;
                            }
                        }
                        if (cand.residual_m < cands[worst_idx].residual_m) {
                            cands[worst_idx] = cand;
                        }
                    }
                }
            }
        }
    } else if (active_sdr_peaks == 2) {
        int pair_sdrs[2] = { -1, -1 };
        int pair_idx = 0;
        for (int s = 0; s < MAX_DEVICES && pair_idx < 2; s++) {
            if (loop_cnt[s] > 0) {
                pair_sdrs[pair_idx++] = s;
            }
        }
        if (pair_sdrs[0] >= 0 && pair_sdrs[1] >= 0) {
            int sa = pair_sdrs[0];
            int sb = pair_sdrs[1];
            for (int ia = 0; ia < loop_cnt[sa] && iters < cap; ia++) {
                for (int ib = 0; ib < loop_cnt[sb] && iters < cap; ib++) {
                    iters++;
                    MultilaterationCandidate cand;
                    build_2sdr_fallback_candidate(
                        &peaks[sa][ia], &peaks[sb][ib],
                        tx_e, tx_n, tx_u,
                        g_latest_music_az_deg, g_latest_music_el_deg, g_latest_music_valid,
                        &cand);

                    if (!cand.valid || cand.range_m <= 0.0) {
                        fail_tri++;
                        continue;
                    }
                    if (!isfinite(cand.speed_mps) || cand.speed_mps < min_spd_lim || cand.speed_mps > cfg.max_speed_mps) {
                        fail_spd++;
                        continue;
                    }
                    if (cand.alt < cfg.altitude_min_m || cand.alt > cfg.altitude_max_m) {
                        fail_ex++;
                        continue;
                    }
                    if (isfinite(cfg.min_confidence) && cand.confidence < cfg.min_confidence) {
                        printf("[EXTRA-DBG] 2sdr cand rejected by min_confidence conf=%.3f min_conf=%.3f\n",
                               cand.confidence, cfg.min_confidence);
                        fflush(stdout);
                        continue;
                    }

                    if (num_cands < MAX_TARGETS) {
                        cands[num_cands++] = cand;
                    } else {
                        int worst_idx = 0;
                        for (int k = 1; k < MAX_TARGETS; k++) {
                            if (cands[k].residual_m > cands[worst_idx].residual_m) {
                                worst_idx = k;
                            }
                        }
                        if (cand.residual_m < cands[worst_idx].residual_m) {
                            cands[worst_idx] = cand;
                        }
                    }
                }
            }
        }
    }

    for (int i = 0; i < num_cands; i++) {
        if (cands[i].dimension_mode == 2) cands_2d++;
        else cands_3d++;
    }

    for (int i = 0; i < num_cands - 1; i++) {
        for (int j = 0; j < num_cands - i - 1; j++) {
            if (cands[j].residual_m > cands[j + 1].residual_m) {
                MultilaterationCandidate tmp = cands[j];
                cands[j] = cands[j + 1];
                cands[j + 1] = tmp;
            }
        }
    }

    printf("[STEP-DBG] <- triplet loop ok (iters=%d cands=%d) -> update_ukf_and_tracked_targets\n",
           iters, num_cands);
    fflush(stdout);

    update_ukf_and_tracked_targets(cands, num_cands, g_latest_music_valid, t_start);

    printf("[STEP-DBG] <- update_ukf_and_tracked_targets ok (tracks=%d)\n", g_tracked_count);
    fflush(stdout);

    {
        int any_sdr_started = 0;
        for (int _d = 0; _d < MAX_DEVICES; _d++) {
            if (sdr_started[_d]) { any_sdr_started = 1; break; }
        }
        printf("[JSON-GATE-DBG] has_rd=%d any_sdr_started=%d started=[%d,%d,%d] tracked=%d\n",
               g_has_last_rd_map ? 1 : 0, any_sdr_started,
               sdr_started[0] ? 1 : 0, sdr_started[1] ? 1 : 0, sdr_started[2] ? 1 : 0,
               g_tracked_count);
        fflush(stdout);

        if (g_has_last_rd_map && any_sdr_started) {
            validate_iq_block();
            printf("[STEP-DBG] -> buffer_and_check_triggers (any_sdr=%d tracked=%d)\n",
                   any_sdr_started, g_tracked_count);
            fflush(stdout);
            buffer_and_check_triggers(
                g_last_rd_map,
                g_latest_music_valid ? g_latest_az_spec : NULL,
                g_latest_music_valid ? g_latest_el_spec : NULL,
                g_tracked_targets,
                g_tracked_count,
                signal_metrics,
                (float)(g_latest_music_valid ? g_latest_music_az_deg : NAN));
            printf("[STEP-DBG] <- buffer_and_check_triggers ok\n");
            fflush(stdout);
        } else {
            printf("[STEP-DBG] skip buffer_and_check_triggers (has_rd=%d any_sdr_started=%d)\n",
                   g_has_last_rd_map ? 1 : 0, any_sdr_started);
            fflush(stdout);
        }
    }

    DWORD now = GetTickCount();
    if (now - g_last_extra_dbg_ms >= 2000) {
        printf("[EXTRA-DBG] frame_summary ms=%lu active_sdrs=%d cands=%d(3d=%d,2d=%d) tracks=%d(3d=%d,2d=%d)\n",
               (unsigned long)(now - t_start), active_sdr_peaks, num_cands, cands_3d, cands_2d,
               g_tracked_count, g_tracked_3d_count, g_tracked_2d_count);
        fflush(stdout);
        g_last_extra_dbg_ms = now;
    }

    if (now - g_last_mod_2sdr_fix_dbg_ms >= 2000) {
        printf("[MOD-2SDR-FIX-DBG] active_sdr_peaks=%d min_conf=%.2f cands_2d=%d cands_3d=%d tracks=%d\n",
               active_sdr_peaks, cfg.min_confidence, cands_2d, cands_3d, g_tracked_count);
        fflush(stdout);
        g_last_mod_2sdr_fix_dbg_ms = now;
    }

    if (now - g_last_agg_dbg_ms >= 2000) {
        double disp_best_res = (best_res < 1e12) ? best_res : -1.0;
        printf("[AGG-DBG] %lums music_ok=%d(az=%.1f) Peaks=[%d,%d,%d] iters=%d(cap=%d) trilat_ok=%d | Fails(Dop=%d,Tri=%d,Res=%d,Spd=%d,Ex=%d) | best_res=%.1f/%.1fm | Acc=%d | tracks=%d\n",
               (unsigned long)(now - t_start),
               g_latest_music_valid ? 1 : 0, g_latest_music_az_deg,
               peak_counts[0], peak_counts[1], peak_counts[2],
               iters, cap, trilat_ok,
               fail_dop, fail_tri, fail_res, fail_spd, fail_ex,
               disp_best_res, active_resid_max_m, num_cands, g_tracked_count);
        fflush(stdout);
        g_last_agg_dbg_ms = now;
    }

    if (now - g_last_mod_fix_dbg_ms >= 2000) {
        double b0 = (peak_counts[0] > 0) ? peaks[0][0].bistatic_range_m : -1.0;
        double b1 = (peak_counts[1] > 0) ? peaks[1][0].bistatic_range_m : -1.0;
        double b2 = (peak_counts[2] > 0) ? peaks[2][0].bistatic_range_m : -1.0;
        printf("[MOD-FIX-DBG] active_sdr_peaks=%d bistatic_r0=[%.1f,%.1f,%.1f] cands=%d tracks=%d\n",
               active_sdr_peaks, b0, b1, b2, num_cands, g_tracked_count);
        fflush(stdout);
        g_last_mod_fix_dbg_ms = now;
    }

    if (now - g_last_mod_fix2_dbg_ms >= 2000) {
        printf("[MOD-FIX2-DBG] frame_ms=%lu peaks=[%d,%d,%d] iters=%d trilat_ok=%d cands=%d tracks=%d\n",
               (unsigned long)(now - t_start),
               peak_counts[0], peak_counts[1], peak_counts[2],
               iters, trilat_ok, num_cands, g_tracked_count);
        fflush(stdout);
        g_last_mod_fix2_dbg_ms = now;
    }

    if (now - g_last_mod_fix3_dbg_ms >= 2000) {
        double c0_res = (num_cands > 0) ? cands[0].residual_m : -1.0;
        double c0_alt = (num_cands > 0) ? cands[0].alt : -1.0;
        printf("[MOD-FIX3-DBG] accepted=%d fail_spd=%d c0_res=%.1fm c0_alt=%.0fm tracks=%d\n",
               num_cands, fail_spd, c0_res, c0_alt, g_tracked_count);
        fflush(stdout);
        g_last_mod_fix3_dbg_ms = now;
    }

    if (now - g_last_mod_fix4_dbg_ms >= 2000) {
        printf("[MOD-FIX4-DBG] active_sdrs=%d peaks=[%d,%d,%d] fails(tri=%d,res=%d,spd=%d,ex=%d)\n",
               active_sdr_peaks, peak_counts[0], peak_counts[1], peak_counts[2],
               fail_tri, fail_res, fail_spd, fail_ex);
        fflush(stdout);
        g_last_mod_fix4_dbg_ms = now;
    }

    if (now - g_last_mod_fix5_dbg_ms >= 2000) {
        printf("[MOD-FIX5-DBG] mode=%s cands_3d=%d cands_2d=%d tracks_3d=%d tracks_2d=%d\n",
               (active_sdr_peaks == MAX_DEVICES) ? "3D" : ((active_sdr_peaks == 2) ? "2D-FALLBACK" : "NONE"),
               cands_3d, cands_2d, g_tracked_3d_count, g_tracked_2d_count);
        fflush(stdout);
        g_last_mod_fix5_dbg_ms = now;
    }

    if (now - g_last_trilat_dbg_ms >= 3000 && g_tracked_count > 0) {
        printf("[TRILAT-DBG] active_tracks=%d t0=(%.5f,%.5f,alt=%.0fm,spd=%.1fm/s,az=%.1fdeg,pos_ok=%d)\n",
               g_tracked_count,
               g_tracked_targets[0].latitude,
               g_tracked_targets[0].longitude,
               g_tracked_targets[0].altitude,
               g_tracked_targets[0].velocity,
               g_tracked_targets[0].azimuth,
               g_tracked_targets[0].position_valid ? 1 : 0);
        fflush(stdout);
        g_last_trilat_dbg_ms = now;
    }
}

int trilaterate_bistatic(const double R_bistatic[3],
                         const double az_hint_deg[3],
                         double music_elevation_deg,
                         double *out_lat, double *out_lon, double *out_alt_m,
                         double *out_residual_m)
{
    (void)az_hint_deg;
    (void)music_elevation_deg;
    printf("[EXTRA-DBG] trilaterate_bistatic enter R=[%.1f,%.1f,%.1f]\n",
           R_bistatic ? R_bistatic[0] : NAN,
           R_bistatic ? R_bistatic[1] : NAN,
           R_bistatic ? R_bistatic[2] : NAN);
    fflush(stdout);
    if (!R_bistatic) return 0;

    double tx_e[MAX_DEVICES], tx_n[MAX_DEVICES], tx_u[MAX_DEVICES];
    double tx_bias[MAX_DEVICES] = { 0.0 };
    int mask[MAX_DEVICES] = { 0 };
    for (int i = 0; i < MAX_DEVICES; i++) {
        get_tx_enu_meters(i, &tx_e[i], &tx_n[i], &tx_u[i]);
        tx_bias[i] = cfg.transmitters[i].range_bias_m;
        if (isfinite(R_bistatic[i]) && R_bistatic[i] > 1.0) {
            mask[i] = 1;
        }
    }

    double e = 0.0, n = 0.0, u = 0.0, res = DBL_MAX;
    if (!solve_3tx_multilateration(tx_e, tx_n, tx_u, R_bistatic, tx_bias, mask, &e, &n, &u, &res)) {
        printf("[EXTRA-DBG] trilaterate_bistatic solve_3tx_multilateration failed\n");
        fflush(stdout);
        return 0;
    }

    double lat = 0.0, lon = 0.0, alt = 0.0;
    enu_to_lla_local(e, n, u, &lat, &lon, &alt);

    if (out_lat) *out_lat = lat;
    if (out_lon) *out_lon = lon;
    if (out_alt_m) *out_alt_m = alt;
    if (out_residual_m) *out_residual_m = res;
    printf("[EXTRA-DBG] trilaterate_bistatic ok lla=(%.6f,%.6f,%.1f) res=%.2f\n", lat, lon, alt, res);
    fflush(stdout);
    return 1;
}

int process_aggregated_frame(const float rd_matrices[MAX_DEVICES][LAGS][DOPPLERS],
                             const double az_hint_deg,
                             double music_elevation_deg,
                             bool music_valid_flag,
                             TrackedTarget *out,
                             int *out_count)
{
    (void)rd_matrices;
    (void)az_hint_deg;
    (void)music_elevation_deg;
    (void)music_valid_flag;

    printf("[EXTRA-DBG] process_aggregated_frame -> process_radar_frame\n");
    fflush(stdout);
    process_radar_frame();

    int n = g_tracked_count;
    if (n > MAX_TARGETS) n = MAX_TARGETS;
    if (out && n > 0) {
        memcpy(out, g_tracked_targets, (size_t)n * sizeof(TrackedTarget));
    }
    if (out_count) {
        *out_count = n;
    }
    printf("[EXTRA-DBG] process_aggregated_frame done out_count=%d\n", n);
    fflush(stdout);
    return n;
}

static unsigned __stdcall module_worker_loop(int mode_id) {
    printf("[INFO] Module %d processing thread started.\n", mode_id);
    fflush(stdout);

    while (running) {
        DWORD wait_res = WaitForSingleObject(hDataReadyEvent, 250);
        if (!running) break;
        if (wait_res == WAIT_OBJECT_0) {
            if (hDataReadyEvent) {
                ResetEvent(hDataReadyEvent);
            }
            printf("[STEP-DBG] worker m=%d -> process_radar_frame\n", mode_id);
            fflush(stdout);
            process_radar_frame();
            InterlockedIncrement(&g_processing_counter);
            printf("[STEP-DBG] worker m=%d <- done (cnt=%ld), set hProcessingDoneEvent\n",
                   mode_id, (long)g_processing_counter);
            fflush(stdout);
            if (hProcessingDoneEvent) {
                SetEvent(hProcessingDoneEvent);
            }
        }
    }

    printf("[INFO] Module %d processing thread exiting.\n", mode_id);
    fflush(stdout);
    return 0;
}

unsigned __stdcall run_module_3(void *arg) {
    UNREFERENCED_PARAMETER(arg);
    return module_worker_loop(3);
}

unsigned __stdcall run_module_1(void *arg) {
    UNREFERENCED_PARAMETER(arg);
    return module_worker_loop(1);
}

unsigned __stdcall run_module_2(void *arg) {
    UNREFERENCED_PARAMETER(arg);
    return module_worker_loop(2);
}