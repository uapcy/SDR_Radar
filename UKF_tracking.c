// UKF_tracking.c
#pragma warning(disable: 4100)
#include "UKF_tracking.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <gsl/gsl_linalg.h>
#include <gsl/gsl_blas.h>
#include <gsl/gsl_errno.h>
#include "globals.h"
#include "utils.h"
#include "Geodetic_ECEF.h"
#include "ambiguity.h"
#include <float.h>
#include <windows.h>

extern bool use_simulated_data;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define MAX_MEAS_VELOCITY_MPS   50000.0
#define MIN_MEAS_VELOCITY_MPS   0.0
#define MIN_MEAS_RANGE_M        1000.0
#define MAX_MEAS_RANGE_M        250000.0
#define UKF_MAX_AXIS_VEL_MPS    ((isfinite(cfg.max_speed_mps) && cfg.max_speed_mps > 10.0) ? cfg.max_speed_mps : 750.0)
#define UKF_MAX_COV_DIAG        1e9
#define UKF_MIN_COV_DIAG        0.5

unsigned int next_track_uid = 1;
static DWORD g_last_ukf_step_dbg_ms = 0;
static DWORD g_last_ukf_fix_dbg_ms = 0;
static DWORD g_last_ukf_fix2_dbg_ms = 0;
static DWORD g_last_ukf_chol_dbg_ms = 0;
static DWORD g_last_ukf_gsl_dbg_ms = 0;
static DWORD g_last_ukf_cov_dbg_ms = 0;
static DWORD g_last_ukf_pred_limit_dbg_ms = 0;
static DWORD g_last_ukf_extra_dbg_ms = 0;
static DWORD g_last_ukf_tx_sel_dbg_ms = 0;
static bool g_gsl_handler_installed = false;
static bool g_ukf_R_logged = false;

static void ukf_gsl_error_handler(const char *reason, const char *file, int line, int gsl_errno) {
    DWORD now = GetTickCount();
    if (now - g_last_ukf_gsl_dbg_ms >= 2000) {
        printf("[UKF-GSL-DBG] errno=%d (%s) at %s:%d (non-fatal)\n",
               gsl_errno, reason ? reason : "none", file ? file : "gsl", line);
        fflush(stdout);
        g_last_ukf_gsl_dbg_ms = now;
    }
}

void ukf_install_safe_gsl_handler(void) {
    if (!g_gsl_handler_installed) {
        gsl_set_error_handler(ukf_gsl_error_handler);
        g_gsl_handler_installed = true;
        printf("[UKF-CHOL-DBG] Installed non-aborting GSL error handler\n");
        fflush(stdout);
    }
}

static int ukf_safe_cholesky_decomp_6d(UKF *ukf, gsl_matrix *P_real) {
    const double jitters[] = { 0.5, 10.0, 100.0, 1000.0 };
    const int num_jitters = (int)(sizeof(jitters) / sizeof(jitters[0]));

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            if (!isfinite(ukf->P[i][j])) {
                ukf->P[i][j] = (i == j) ? 200.0 : 0.0;
            }
        }
    }
    for (int i = 0; i < 6; i++) {
        for (int j = i; j < 6; j++) {
            double val = 0.5 * (ukf->P[i][j] + ukf->P[j][i]);
            if (!isfinite(val)) val = (i == j) ? 200.0 : 0.0;
            ukf->P[i][j] = val;
            ukf->P[j][i] = val;
        }
    }

    for (int attempt = 0; attempt < num_jitters; attempt++) {
        double jitter = jitters[attempt];
        for (int i = 0; i < 6; i++) {
            for (int j = 0; j < 6; j++) {
                gsl_matrix_set(P_real, i, j, ukf->P[i][j]);
            }
            double d = gsl_matrix_get(P_real, i, i);
            if (!isfinite(d) || d < UKF_MIN_COV_DIAG) d = UKF_MIN_COV_DIAG;
            gsl_matrix_set(P_real, i, i, d + jitter);
        }
        if (gsl_linalg_cholesky_decomp(P_real) == GSL_SUCCESS) {
            return GSL_SUCCESS;
        }
    }

    double fallback_cov[6][6] = {
        {200,0,0,0,0,0},{0,200,0,0,0,0},{0,0,200,0,0,0},
        {0,0,0,200,0,0},{0,0,0,0,200,0},{0,0,0,0,0,200}
    };
    memcpy(ukf->P, fallback_cov, sizeof(double) * 6 * 6);
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            gsl_matrix_set(P_real, i, j, ukf->P[i][j]);
        }
        double d = gsl_matrix_get(P_real, i, i);
        gsl_matrix_set(P_real, i, i, d + 1.0);
    }

    int status = gsl_linalg_cholesky_decomp(P_real);
    DWORD now = GetTickCount();
    if (now - g_last_ukf_chol_dbg_ms >= 2000) {
        printf("[UKF-CHOL-DBG] uid=%u fallback reset applied status=%d\n",
               ukf->track_uid, status);
        fflush(stdout);
        g_last_ukf_chol_dbg_ms = now;
    }
    return status;
}

static void ukf_enforce_state_consistency(UKF *ukf, const char *stage_tag) {
    if (!ukf) return;

    for (int i = 0; i < 6; i++) {
        if (!isfinite(ukf->x[i])) {
            ukf->x[i] = 0.0;
        }
    }

    double range_enu = sqrt(ukf->x[0] * ukf->x[0] + ukf->x[2] * ukf->x[2] + ukf->x[4] * ukf->x[4]);
    if (range_enu > MAX_MEAS_RANGE_M * 1.5 && range_enu > 1e-6) {
        double scale = (MAX_MEAS_RANGE_M * 1.5) / range_enu;
        ukf->x[0] *= scale;
        ukf->x[2] *= scale;
        ukf->x[4] *= scale;
    }

    double speed_3d = sqrt(ukf->x[1] * ukf->x[1] + ukf->x[3] * ukf->x[3] + ukf->x[5] * ukf->x[5]);
    if (!isfinite(speed_3d)) {
        ukf->x[1] = 0.0;
        ukf->x[3] = 0.0;
        ukf->x[5] = 0.0;
        speed_3d = 0.0;
    }

    if (speed_3d > UKF_MAX_AXIS_VEL_MPS) {
        double v_scale = UKF_MAX_AXIS_VEL_MPS / speed_3d;
        printf("[DBG-UKF-CLAMP] uid=%u pre_spd_mps=%.2f cap_mps=%.2f scale=%.4f\n",
               ukf->track_uid, speed_3d, UKF_MAX_AXIS_VEL_MPS, v_scale);
        ukf->x[1] *= v_scale;
        ukf->x[3] *= v_scale;
        ukf->x[5] *= v_scale;
    }

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            if (!isfinite(ukf->P[i][j])) {
                ukf->P[i][j] = (i == j) ? 200.0 : 0.0;
            }
        }
        if (ukf->P[i][i] < UKF_MIN_COV_DIAG) ukf->P[i][i] = UKF_MIN_COV_DIAG;
        if (ukf->P[i][i] > UKF_MAX_COV_DIAG) ukf->P[i][i] = UKF_MAX_COV_DIAG;
    }

    DWORD now = GetTickCount();
    if (now - g_last_ukf_extra_dbg_ms >= 2000) {
        printf("[UKF-EXTRA-DBG] stage=%s uid=%u rng_enu=%.1f spd3d=%.2f\n",
               stage_tag ? stage_tag : "none", ukf->track_uid, range_enu, speed_3d);
        fflush(stdout);
        g_last_ukf_extra_dbg_ms = now;
    }
}

void ukf_init(UKF *ukf, double initial_state[6], double initial_covariance[6][6]) {
    if (!ukf || !initial_state || !initial_covariance) return;
    ukf_install_safe_gsl_handler();

    memcpy(ukf->x, initial_state, sizeof(double) * 6);
    memcpy(ukf->P, initial_covariance, sizeof(double) * 6 * 6);

    memset(ukf->Q, 0, sizeof(double) * 6 * 6);
    for (int i = 0; i < 6; i++) {
        double q_val = cfg.ukf_process_noise[i];
        ukf->Q[i][i] = (isfinite(q_val) && q_val > 0.1) ? q_val : 0.1;
    }

    memset(ukf->R, 0, sizeof(double) * 3 * 3);
    double r_lat = cfg.ukf_measurement_noise[0];
    double r_lon = cfg.ukf_measurement_noise[1];
    double r_alt = cfg.ukf_measurement_noise[2];

    double r_lat_raw = r_lat;
    double r_lon_raw = r_lon;
    double r_alt_raw = r_alt;
    bool r_lat_clamped = false;
    bool r_lon_clamped = false;
    bool r_alt_clamped = false;

    if (!isfinite(r_lat) || r_lat < 1e-10 || r_lat > 1e-4) { r_lat = 2.5e-6; r_lat_clamped = true; }
    if (!isfinite(r_lon) || r_lon < 1e-10 || r_lon > 1e-4) { r_lon = 2.5e-6; r_lon_clamped = true; }
    if (!isfinite(r_alt) || r_alt < 400.0 || r_alt > 1e7) { r_alt = 40000.0; r_alt_clamped = true; }
    ukf->R[0][0] = r_lat;
    ukf->R[1][1] = r_lon;
    ukf->R[2][2] = r_alt;

    if (!g_ukf_R_logged) {
        g_ukf_R_logged = true;
        printf("[UKF-R-DBG] raw_R from cfg.ukf_measurement_noise = [%.6e, %.6e, %.6e]\n",
               r_lat_raw, r_lon_raw, r_alt_raw);
        printf("[UKF-R-DBG] accepted_R = [%.6e, %.6e, %.6e] (clamped lat=%d lon=%d alt=%d)\n",
               r_lat, r_lon, r_alt,
               r_lat_clamped ? 1 : 0, r_lon_clamped ? 1 : 0, r_alt_clamped ? 1 : 0);
        double s0 = sqrt(r_lat);
        double s1 = sqrt(r_lon);
        double s2 = sqrt(r_alt);
        double sig_lat_deg = rad2deg(s0);
        double sig_lon_deg = rad2deg(s1);
        double cos_lat = cos(deg2rad(cfg.sdr_position.lat));
        printf("[UKF-R-DBG] sigma_lat=%.6f rad (%.6f deg = %.1f m) sigma_lon=%.6f rad (%.6f deg = %.1f m) sigma_alt=%.3f m\n",
               s0, sig_lat_deg, sig_lat_deg * 111320.0,
               s1, sig_lon_deg, sig_lon_deg * 111320.0 * cos_lat,
               s2);
        fflush(stdout);
    }

    double alpha = 1e-3;
    double beta = 2.0;
    double lambda = 0.001;
    ukf->weights_mean[0] = lambda / (6.0 + lambda);
    ukf->weights_cov[0] = ukf->weights_mean[0] + (1.0 - (alpha * alpha) + beta);
    for (int i = 1; i < UKF_SIGMA_POINTS; i++) {
        ukf->weights_mean[i] = 1.0 / (2.0 * (6.0 + lambda));
        ukf->weights_cov[i] = ukf->weights_mean[i];
    }
    ukf->track_uid = 0;
    ukf_enforce_state_consistency(ukf, "ukf_init");
}

void ukf_generate_sigma_points(UKF *ukf, double sigma_points[6][UKF_SIGMA_POINTS]) {
    if (!ukf || !sigma_points) return;
    ukf_install_safe_gsl_handler();

    gsl_matrix *P_real = gsl_matrix_alloc(6, 6);
    if (!P_real) return;

    if (ukf_safe_cholesky_decomp_6d(ukf, P_real) != GSL_SUCCESS) {
        gsl_matrix_free(P_real);
        return;
    }

    for (int i = 0; i < 6; i++) sigma_points[i][0] = ukf->x[i];

    double lambda = 0.001;
    double gamma = sqrt(6.0 + lambda);
    for (int i = 0; i < 6; i++) {
        for (int j = 1; j <= 6; j++) {
            double val = gsl_matrix_get(P_real, i, j - 1);
            if (!isfinite(val)) val = 0.0;
            sigma_points[i][j]     = ukf->x[i] + gamma * val;
            sigma_points[i][j + 6] = ukf->x[i] - gamma * val;
        }
    }
    gsl_matrix_free(P_real);
}

void ukf_predict(UKF *ukf, double dt) {
    if (!ukf || !isfinite(dt) || dt <= 0.0) return;
    ukf_enforce_state_consistency(ukf, "pre_predict");

    double sigma_points[6][UKF_SIGMA_POINTS];
    ukf_generate_sigma_points(ukf, sigma_points);

    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        sigma_points[0][i] += sigma_points[1][i] * dt;
        sigma_points[2][i] += sigma_points[3][i] * dt;
        sigma_points[4][i] += sigma_points[5][i] * dt;
    }

    memset(ukf->x, 0, sizeof(double) * 6);
    memset(ukf->P, 0, sizeof(double) * 6 * 6);
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        for (int j = 0; j < 6; j++) {
            ukf->x[j] += ukf->weights_mean[i] * sigma_points[j][i];
        }
    }
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        double x_diff[6];
        for (int j = 0; j < 6; j++) x_diff[j] = sigma_points[j][i] - ukf->x[j];
        for (int j = 0; j < 6; j++) {
            for (int k = 0; k < 6; k++) {
                ukf->P[j][k] += ukf->weights_cov[i] * x_diff[j] * x_diff[k];
            }
        }
    }

    double adaptive_factor = 1.0;
    if (isfinite(ukf->P[0][0]) && isfinite(ukf->P[2][2])) {
        if (ukf->P[0][0] > 10000.0 || ukf->P[2][2] > 10000.0) {
            adaptive_factor = 2.0;
        }
    }

    for (int i = 0; i < 6; i++) {
        if (isfinite(ukf->Q[i][i])) {
            ukf->P[i][i] += ukf->Q[i][i] * adaptive_factor;
        }
    }

    ukf_enforce_state_consistency(ukf, "ukf_predict");

    double pred_spd = sqrt(ukf->x[1]*ukf->x[1] + ukf->x[3]*ukf->x[3] + ukf->x[5]*ukf->x[5]);
    DWORD now = GetTickCount();
    if (now - g_last_ukf_pred_limit_dbg_ms >= 2000) {
        printf("[DBG-UKF-PRED-LIMIT] uid=%u dt=%.3f v=(%.1f,%.1f,%.1f) spd=%.2f max_spd=%.2f\n",
               ukf->track_uid, dt, ukf->x[1], ukf->x[3], ukf->x[5], pred_spd, UKF_MAX_AXIS_VEL_MPS);
        fflush(stdout);
        g_last_ukf_pred_limit_dbg_ms = now;
    }
}

void ukf_update(UKF *ukf, double z_meas[3]) {
    if (!ukf || !z_meas) return;
    if (!isfinite(z_meas[0]) || !isfinite(z_meas[1]) || !isfinite(z_meas[2])) return;
    ukf_enforce_state_consistency(ukf, "pre_update");

    double sigma_points[6][UKF_SIGMA_POINTS];
    ukf_generate_sigma_points(ukf, sigma_points);

    double rx_lat = cfg.sdr_position.lat;
    double rx_lon = cfg.sdr_position.lon;
    double rx_height = cfg.sdr_position.height;
    double rx_ecef_x, rx_ecef_y, rx_ecef_z;
    lla_to_ecef(rx_lat, rx_lon, rx_height, &rx_ecef_x, &rx_ecef_y, &rx_ecef_z);

    double z_points[3][UKF_SIGMA_POINTS];
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        double x = sigma_points[0][i];
        double y = sigma_points[2][i];
        double z_pos = sigma_points[4][i];

        double target_ecef_x, target_ecef_y, target_ecef_z;
        enu_to_ecef(x, y, z_pos, rx_lat, rx_lon, rx_ecef_x, rx_ecef_y, rx_ecef_z,
                    &target_ecef_x, &target_ecef_y, &target_ecef_z);

        double t_lat, t_lon, t_alt;
        ecef_to_lla(target_ecef_x, target_ecef_y, target_ecef_z, &t_lat, &t_lon, &t_alt);

        z_points[0][i] = deg2rad(t_lat);
        z_points[1][i] = deg2rad(t_lon);
        z_points[2][i] = t_alt;
    }

    double z_mean[3] = {0};
    for (int j = 0; j < 3; j++)
        for (int i = 0; i < UKF_SIGMA_POINTS; i++)
            z_mean[j] += ukf->weights_mean[i] * z_points[j][i];

    while (z_mean[1] >  M_PI) z_mean[1] -= 2 * M_PI;
    while (z_mean[1] < -M_PI) z_mean[1] += 2 * M_PI;

    double S[3][3] = {0};
    double Pxz[6][3] = {0};
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        double z_diff[3] = { z_points[0][i] - z_mean[0],
                             z_points[1][i] - z_mean[1],
                             z_points[2][i] - z_mean[2] };
        while (z_diff[1] >  M_PI) z_diff[1] -= 2 * M_PI;
        while (z_diff[1] < -M_PI) z_diff[1] += 2 * M_PI;

        double x_diff[6];
        for (int j = 0; j < 6; j++) x_diff[j] = sigma_points[j][i] - ukf->x[j];

        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++)
                S[j][k] += ukf->weights_cov[i] * z_diff[j] * z_diff[k];

        for (int j = 0; j < 6; j++)
            for (int k = 0; k < 3; k++)
                Pxz[j][k] += ukf->weights_cov[i] * x_diff[j] * z_diff[k];
    }
    for (int i = 0; i < 3; i++) S[i][i] += ukf->R[i][i];

    gsl_matrix_view S_view = gsl_matrix_view_array(&S[0][0], 3, 3);
    gsl_matrix *S_inv = gsl_matrix_alloc(3, 3);
    gsl_permutation *p = gsl_permutation_alloc(3);
    int signum;
    gsl_matrix_memcpy(S_inv, &S_view.matrix);
    if (gsl_linalg_LU_decomp(S_inv, p, &signum) != GSL_SUCCESS
        || gsl_linalg_LU_invert(S_inv, p, &S_view.matrix) != GSL_SUCCESS) {
        gsl_matrix_free(S_inv);
        gsl_permutation_free(p);
        ukf_enforce_state_consistency(ukf, "ukf_update_lu_skip");
        return;
    }
    gsl_matrix_memcpy(S_inv, &S_view.matrix);

    gsl_matrix_view Pxz_view = gsl_matrix_view_array(&Pxz[0][0], 6, 3);
    double K[6][3];
    gsl_matrix_view K_view = gsl_matrix_view_array(&K[0][0], 6, 3);
    gsl_blas_dgemm(CblasNoTrans, CblasNoTrans, 1.0,
                   &Pxz_view.matrix, S_inv, 0.0, &K_view.matrix);

    double innovation[3] = { z_meas[0] - z_mean[0],
                             z_meas[1] - z_mean[1],
                             z_meas[2] - z_mean[2] };
    while (innovation[1] >  M_PI) innovation[1] -= 2 * M_PI;
    while (innovation[1] < -M_PI) innovation[1] += 2 * M_PI;

    double pre_upd_spd = sqrt(ukf->x[1]*ukf->x[1] + ukf->x[3]*ukf->x[3] + ukf->x[5]*ukf->x[5]);
    double dv[3] = { 0.0, 0.0, 0.0 };
    double dp[3] = { 0.0, 0.0, 0.0 };
    for (int j = 0; j < 3; j++) {
        dp[0] += K[0][j] * innovation[j];
        dv[0] += K[1][j] * innovation[j];
        dp[1] += K[2][j] * innovation[j];
        dv[1] += K[3][j] * innovation[j];
        dp[2] += K[4][j] * innovation[j];
        dv[2] += K[5][j] * innovation[j];
    }

    double dp_norm = sqrt(dp[0]*dp[0] + dp[1]*dp[1] + dp[2]*dp[2]);
    const double max_dp_per_update = 4000.0;
    double dp_scale = (dp_norm > max_dp_per_update && dp_norm > 1e-9)
                      ? (max_dp_per_update / dp_norm) : 1.0;

    double dv_norm = sqrt(dv[0]*dv[0] + dv[1]*dv[1] + dv[2]*dv[2]);
    const double max_dv_per_update = 75.0;
    double dv_scale = (dv_norm > max_dv_per_update && dv_norm > 1e-9)
                      ? (max_dv_per_update / dv_norm) : 1.0;

    ukf->x[0] += dp[0] * dp_scale;
    ukf->x[2] += dp[1] * dp_scale;
    ukf->x[4] += dp[2] * dp_scale;
    ukf->x[1] += dv[0] * dv_scale;
    ukf->x[3] += dv[1] * dv_scale;
    ukf->x[5] += dv[2] * dv_scale;

    double post_upd_spd = sqrt(ukf->x[1]*ukf->x[1] + ukf->x[3]*ukf->x[3] + ukf->x[5]*ukf->x[5]);
    if (post_upd_spd > 400.0 || fabs(post_upd_spd - pre_upd_spd) > 100.0) {
        printf("[DBG-UKF-UPD] uid=%u pre_spd=%.2f post_spd=%.2f d_lat=%.3e d_lon=%.3e d_alt=%.1f\n",
               ukf->track_uid, pre_upd_spd, post_upd_spd, innovation[0], innovation[1], innovation[2]);
    }

    memset(ukf->P, 0, sizeof(double) * 6 * 6);
    for (int i = 0; i < UKF_SIGMA_POINTS; i++) {
        double z_i_diff[3] = { z_meas[0] - z_points[0][i],
                               z_meas[1] - z_points[1][i],
                               z_meas[2] - z_points[2][i] };
        while (z_i_diff[1] >  M_PI) z_i_diff[1] -= 2 * M_PI;
        while (z_i_diff[1] < -M_PI) z_i_diff[1] += 2 * M_PI;

        double x_post_i[6];
        for (int j = 0; j < 6; j++) {
            x_post_i[j] = sigma_points[j][i];
            for (int k = 0; k < 3; k++) x_post_i[j] += K[j][k] * z_i_diff[k];
        }
        double diff[6];
        for (int j = 0; j < 6; j++) diff[j] = x_post_i[j] - ukf->x[j];
        for (int j = 0; j < 6; j++)
            for (int k = 0; k < 6; k++)
                ukf->P[j][k] += ukf->weights_cov[i] * diff[j] * diff[k];
    }
    for (int i = 0; i < 6; i++) {
        for (int j = i; j < 6; j++) {
            double val = 0.5 * (ukf->P[i][j] + ukf->P[j][i]);
            ukf->P[i][j] = val; ukf->P[j][i] = val;
        }
        if (ukf->P[i][i] < 0.5) ukf->P[i][i] = 0.5;
    }
    gsl_matrix_free(S_inv);
    gsl_permutation_free(p);

    ukf_enforce_state_consistency(ukf, "ukf_update");

    DWORD now = GetTickCount();
    if (now - g_last_ukf_fix_dbg_ms >= 2000) {
        printf("[UKF-FIX-DBG] uid=%u ENU=(%.1f,%.1f,%.1f)m v=(%.1f,%.1f,%.1f)m/s\n",
               ukf->track_uid, ukf->x[0], ukf->x[2], ukf->x[4],
               ukf->x[1], ukf->x[3], ukf->x[5]);
        fflush(stdout);
        g_last_ukf_fix_dbg_ms = now;
    }

    if (now - g_last_ukf_fix2_dbg_ms >= 2000) {
        double spd = sqrt(ukf->x[1]*ukf->x[1] + ukf->x[3]*ukf->x[3] + ukf->x[5]*ukf->x[5]);
        printf("[UKF-FIX2-DBG] uid=%u innov=(%.2e,%.2e,%.1f) spd=%.1fm/s\n",
               ukf->track_uid, innovation[0], innovation[1], innovation[2], spd);
        fflush(stdout);
        g_last_ukf_fix2_dbg_ms = now;
    }

    if (now - g_last_ukf_cov_dbg_ms >= 2000) {
        printf("[UKF-COV-DBG] uid=%u P_diag=[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f] z_meas_alt=%.1fm\n",
               ukf->track_uid, ukf->P[0][0], ukf->P[1][1], ukf->P[2][2],
               ukf->P[3][3], ukf->P[4][4], ukf->P[5][5], z_meas[2]);
        fflush(stdout);
        g_last_ukf_cov_dbg_ms = now;
    }
}

void ukf_1d_init(UKF_1D *ukf, double initial_state[2], double initial_covariance[2][2]) {
    if (!ukf || !initial_state || !initial_covariance) return;
    ukf_install_safe_gsl_handler();

    const int n = 2;
    memcpy(ukf->x, initial_state, sizeof(double) * n);
    memcpy(ukf->P, initial_covariance, sizeof(double) * n * n);
    memset(ukf->Q, 0, sizeof(ukf->Q));
    ukf->Q[0][0] = 0.1;
    ukf->Q[1][1] = 0.5;
    ukf->R[0][0] = 10.0;

    double alpha = 1e-3;
    double beta = 2.0;
    double lambda = 0.001;
    ukf->weights_mean[0] = lambda / (n + lambda);
    ukf->weights_cov[0] = ukf->weights_mean[0] + (1.0 - (alpha * alpha) + beta);
    for (int i = 1; i < UKF_1D_SIGMA_POINTS; i++) {
        ukf->weights_mean[i] = 1.0 / (2.0 * (n + lambda));
        ukf->weights_cov[i] = ukf->weights_mean[i];
    }
    ukf->track_uid = 0;
}

static void ukf_1d_generate_sigma_points(UKF_1D *ukf, double sigma_points[2][UKF_1D_SIGMA_POINTS]) {
    if (!ukf || !sigma_points) return;
    ukf_install_safe_gsl_handler();

    const int n = 2;
    gsl_matrix *P_real = gsl_matrix_alloc(n, n);
    if (!P_real) return;

    const double jitters[] = { 0.5, 10.0, 100.0 };
    int ok = 0;
    for (int i = 0; i < n; i++) {
        for (int j = i; j < n; j++) {
            double val = 0.5 * (ukf->P[i][j] + ukf->P[j][i]);
            if (!isfinite(val)) val = (i == j) ? 100.0 : 0.0;
            ukf->P[i][j] = val; ukf->P[j][i] = val;
        }
    }
    for (int attempt = 0; attempt < 3; attempt++) {
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) gsl_matrix_set(P_real, i, j, ukf->P[i][j]);
            double d = gsl_matrix_get(P_real, i, i);
            if (!isfinite(d) || d < 0.5) d = 0.5;
            gsl_matrix_set(P_real, i, i, d + jitters[attempt]);
        }
        if (gsl_linalg_cholesky_decomp(P_real) == GSL_SUCCESS) {
            ok = 1;
            break;
        }
    }

    if (!ok) {
        double initial_cov[2][2] = {{100,0},{0,100}};
        memcpy(ukf->P, initial_cov, sizeof(initial_cov));
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) gsl_matrix_set(P_real, i, j, ukf->P[i][j]);
            double d = gsl_matrix_get(P_real, i, i);
            gsl_matrix_set(P_real, i, i, d + 1.0);
        }
        if (gsl_linalg_cholesky_decomp(P_real) != GSL_SUCCESS) {
            gsl_matrix_free(P_real);
            return;
        }
    }
    for (int i = 0; i < n; i++) sigma_points[i][0] = ukf->x[i];
    double lambda = 0.001, gamma = sqrt(n + lambda);
    for (int i = 0; i < n; i++)
        for (int j = 1; j <= n; j++) {
            sigma_points[i][j]     = ukf->x[i] + gamma * gsl_matrix_get(P_real, i, j - 1);
            sigma_points[i][j + n] = ukf->x[i] - gamma * gsl_matrix_get(P_real, i, j - 1);
        }
    gsl_matrix_free(P_real);
}

void ukf_1d_predict(UKF_1D *ukf, double dt) {
    if (!ukf || !isfinite(dt) || dt <= 0.0) return;
    const int n = 2;
    double sp[2][UKF_1D_SIGMA_POINTS];
    ukf_1d_generate_sigma_points(ukf, sp);
    for (int i = 0; i < UKF_1D_SIGMA_POINTS; i++) sp[0][i] += sp[1][i] * dt;
    memset(ukf->x, 0, sizeof(double) * n);
    for (int i = 0; i < UKF_1D_SIGMA_POINTS; i++) {
        ukf->x[0] += ukf->weights_mean[i] * sp[0][i];
        ukf->x[1] += ukf->weights_mean[i] * sp[1][i];
    }
    memset(ukf->P, 0, sizeof(double) * n * n);
    for (int i = 0; i < UKF_1D_SIGMA_POINTS; i++) {
        double d[2] = { sp[0][i] - ukf->x[0], sp[1][i] - ukf->x[1] };
        for (int j = 0; j < n; j++)
            for (int k = 0; k < n; k++)
                ukf->P[j][k] += ukf->weights_cov[i] * d[j] * d[k];
    }
    ukf->P[0][0] += ukf->Q[0][0];
    ukf->P[1][1] += ukf->Q[1][1];
}

void ukf_1d_update(UKF_1D *ukf, double measurement_range) {
    if (!ukf || !isfinite(measurement_range)) return;
    double sp[2][UKF_1D_SIGMA_POINTS];
    ukf_1d_generate_sigma_points(ukf, sp);
    double z[UKF_1D_SIGMA_POINTS];
    for (int i = 0; i < UKF_1D_SIGMA_POINTS; i++) z[i] = sp[0][i];

    double z_mean = 0;
    for (int i = 0; i < UKF_1D_SIGMA_POINTS; i++) z_mean += ukf->weights_mean[i] * z[i];

    double S = 0;
    for (int i = 0; i < UKF_1D_SIGMA_POINTS; i++)
        S += ukf->weights_cov[i] * (z[i] - z_mean) * (z[i] - z_mean);
    S += ukf->R[0][0];
    if (!isfinite(S) || fabs(S) < 1e-9) return;

    double Pxz[2] = {0};
    for (int i = 0; i < UKF_1D_SIGMA_POINTS; i++) {
        double xd[2] = { sp[0][i] - ukf->x[0], sp[1][i] - ukf->x[1] };
        double zd = z[i] - z_mean;
        Pxz[0] += ukf->weights_cov[i] * xd[0] * zd;
        Pxz[1] += ukf->weights_cov[i] * xd[1] * zd;
    }
    double K[2] = { Pxz[0] / S, Pxz[1] / S };
    double innovation = measurement_range - z_mean;
    if (fabs(innovation) > 30000.0) return;
    ukf->x[0] += K[0] * innovation;
    ukf->x[1] += K[1] * innovation;

    memset(ukf->P, 0, sizeof(double) * 2 * 2);
    for (int i = 0; i < UKF_1D_SIGMA_POINTS; i++) {
        double zd = measurement_range - z[i];
        double xp[2] = { sp[0][i] + K[0] * zd, sp[1][i] + K[1] * zd };
        double d[2] = { xp[0] - ukf->x[0], xp[1] - ukf->x[1] };
        for (int j = 0; j < 2; j++)
            for (int k = 0; k < 2; k++)
                ukf->P[j][k] += ukf->weights_cov[i] * d[j] * d[k];
    }
    ukf->P[0][1] = 0.5 * (ukf->P[0][1] + ukf->P[1][0]);
    ukf->P[1][0] = ukf->P[0][1];
    if (ukf->P[0][0] < 0.5) ukf->P[0][0] = 0.5;
    if (ukf->P[1][1] < 0.5) ukf->P[1][1] = 0.5;
}

void associate_and_update_1d_tracks(UKF_1D* trackers, index_t* detected_indices, int detection_count,
                                    const float rd_matrix[LAGS][DOPPLERS], DWORD current_time) {
    bool detection_associated[MAX_TARGETS];
    memset(detection_associated, 0, sizeof(detection_associated));

    bool is_sim = use_simulated_data || (cfg.sample_rate == 1500000);
    double current_sr = is_sim ? (double)cfg.sample_rate : ((double)cfg.sample_rate / (double)DECIMATION_FACTOR);

    int assoc_cnt = 0, init_cnt = 0;
    for (int i = 0; i < MAX_TARGETS; i++) {
        if (!trackers[i].active) continue;
        double min_dist = DBL_MAX;
        int best_idx = -1;
        double predicted = trackers[i].x[0];

        double adaptive_gate = sqrt(fabs(trackers[i].P[0][0])) * 3.0 + 4000.0;
        if (adaptive_gate > 15000.0) adaptive_gate = 15000.0;

        for (int j = 0; j < detection_count; j++) {
            if (detection_associated[j]) continue;
            double m = ((double)detected_indices[j] * cfg.c) / current_sr;
            double d = fabs(predicted - m);
            if (d < min_dist) { min_dist = d; best_idx = j; }
        }
        if (best_idx != -1 && min_dist < adaptive_gate) {
            detection_associated[best_idx] = true;
            double m = ((double)detected_indices[best_idx] * cfg.c) / current_sr;
            if (m < MIN_MEAS_RANGE_M || m > MAX_MEAS_RANGE_M) continue;
            if (fabs(trackers[i].x[1]) > MAX_MEAS_VELOCITY_MPS) {
                trackers[i].active = false;
                trackers[i].track_uid = 0;
                continue;
            }
            ukf_1d_update(&trackers[i], m);
            trackers[i].last_update = current_time;
            assoc_cnt++;
        }
    }

    for (int i = 0; i < detection_count; i++) {
        if (detection_associated[i]) continue;
        double m = ((double)detected_indices[i] * cfg.c) / current_sr;
        if (m < MIN_MEAS_RANGE_M || m > MAX_MEAS_RANGE_M) continue;
        for (int j = 0; j < MAX_TARGETS; j++) {
            if (!trackers[j].active) {
                double v = 0.0;
                find_velocity_for_range_bin((int)detected_indices[i], 0, rd_matrix, &v);
                if (fabs(v) > MAX_MEAS_VELOCITY_MPS) break;
                double state[2] = { m, v };
                double cov[2][2] = { {200,0}, {0,200} };
                ukf_1d_init(&trackers[j], state, cov);
                trackers[j].active = true;
                trackers[j].last_update = current_time;
                trackers[j].track_uid = next_track_uid++;
                init_cnt++;
                break;
            }
        }
    }

    if (current_time - g_last_ukf_step_dbg_ms >= 2000) {
        printf("[UKF1D-DBG] dets=%d assoc=%d init=%d\n", detection_count, assoc_cnt, init_cnt);
        fflush(stdout);
        g_last_ukf_step_dbg_ms = current_time;
    }
}

void initialize_ukf_trackers(UKF* trackers, int num_trackers) {
    ukf_install_safe_gsl_handler();
    for (int i = 0; i < num_trackers; i++) {
        trackers[i].active = false;
        trackers[i].id = i;
        trackers[i].track_uid = 0;
    }
    next_track_uid = 1;
}

void predict_and_prune_ukf_tracks(UKF* trackers, int num_trackers, double dt, DWORD current_time) {
    static DWORD last_dt_dbg_ms = 0;
    bool log_now = (current_time - last_dt_dbg_ms >= 2000);
    if (log_now) last_dt_dbg_ms = current_time;
    for (int i = 0; i < num_trackers; i++) {
        if (trackers[i].active) {
            DWORD age_ms = current_time - trackers[i].last_update;
            if (log_now) {
                printf("[DBG-UKF-DT] uid=%u dt=%.4f age_ms=%lu max_age=%d\n",
                       trackers[i].track_uid, dt, (unsigned long)age_ms, cfg.max_track_age_ms);
            }
            if (age_ms > (DWORD)cfg.max_track_age_ms) {
                trackers[i].active = false;
                trackers[i].track_uid = 0;
                continue;
            }
            ukf_predict(&trackers[i], dt);
        }
    }
}

void associate_and_update_ukf_tracks(UKF* trackers, int num_trackers,
                                     TrackedTarget* detections, int detection_count,
                                     double az_deg, double el_deg, DWORD current_time) {
    (void)el_deg;
    static DWORD last_ukf_dbg_ms = 0;
    bool detection_associated[MAX_TARGETS];
    memset(detection_associated, 0, sizeof(detection_associated));

    double rx_lat = cfg.sdr_position.lat;
    double rx_lon = cfg.sdr_position.lon;
    double rx_height = cfg.sdr_position.height;
    double rx_ecef_x, rx_ecef_y, rx_ecef_z;
    lla_to_ecef(rx_lat, rx_lon, rx_height, &rx_ecef_x, &rx_ecef_y, &rx_ecef_z);

    int assoc_cnt = 0, init_cnt = 0;
    for (int i = 0; i < num_trackers; i++) {
        if (!trackers[i].active) continue;

        ukf_enforce_state_consistency(&trackers[i], "pre_assoc");

        double min_dist = DBL_MAX;
        int best_idx = -1;

        double track_ecef_x, track_ecef_y, track_ecef_z;
        enu_to_ecef(trackers[i].x[0], trackers[i].x[2], trackers[i].x[4],
                    rx_lat, rx_lon, rx_ecef_x, rx_ecef_y, rx_ecef_z,
                    &track_ecef_x, &track_ecef_y, &track_ecef_z);
        double t_lat, t_lon, t_alt;
        ecef_to_lla(track_ecef_x, track_ecef_y, track_ecef_z, &t_lat, &t_lon, &t_alt);

        double adaptive_gate_2d = sqrt(fabs(trackers[i].P[0][0] + trackers[i].P[2][2])) * 3.0 + 5000.0;
        if (adaptive_gate_2d > 15000.0) adaptive_gate_2d = 15000.0;

        for (int j = 0; j < detection_count; j++) {
            if (detection_associated[j]) continue;
            if (isnan(detections[j].latitude)) continue;

            double dlat = deg2rad(t_lat - detections[j].latitude);
            double dlon = deg2rad(t_lon - detections[j].longitude);
            double dist = sqrt(pow(dlat * 6371000, 2) + pow(dlon * 6371000 * cos(deg2rad(t_lat)), 2));

            if (dist < min_dist) { min_dist = dist; best_idx = j; }
        }

        if (best_idx != -1 && min_dist < adaptive_gate_2d) {
            detection_associated[best_idx] = true;

            double z_meas[3] = {
                deg2rad(detections[best_idx].latitude),
                deg2rad(detections[best_idx].longitude),
                detections[best_idx].altitude
            };
            ukf_update(&trackers[i], z_meas);
            trackers[i].last_update = current_time;
            assoc_cnt++;
        }
    }

    for (int i = 0; i < detection_count; i++) {
        if (detection_associated[i]) continue;
        if (isnan(detections[i].latitude) || isnan(detections[i].longitude)) continue;

        for (int j = 0; j < num_trackers; j++) {
            if (!trackers[j].active) {
                double tgt_ecef_x, tgt_ecef_y, tgt_ecef_z;
                lla_to_ecef(detections[i].latitude, detections[i].longitude, detections[i].altitude,
                            &tgt_ecef_x, &tgt_ecef_y, &tgt_ecef_z);

                double d_east, d_north, d_up;
                ecef_to_enu(tgt_ecef_x, tgt_ecef_y, tgt_ecef_z,
                            rx_lat, rx_lon, rx_ecef_x, rx_ecef_y, rx_ecef_z,
                            &d_east, &d_north, &d_up);

                double meas_speed = 0.0;
                if (isfinite(detections[i].velocity) && fabs(detections[i].velocity) > 1e-3) {
                    meas_speed = fabs(detections[i].velocity);
                } else if (isfinite(detections[i].ukf_speed_mps) && fabs(detections[i].ukf_speed_mps) > 1e-3) {
                    meas_speed = fabs(detections[i].ukf_speed_mps);
                } else if (isfinite(detections[i].radial_velocity_mps) && fabs(detections[i].radial_velocity_mps) > 1e-3) {
                    meas_speed = fabs(detections[i].radial_velocity_mps);
                } else {
                    meas_speed = (cfg.min_velocity_kph > 0.0) ? (cfg.min_velocity_kph / 3.6) : 10.0;
                }

                if (meas_speed > UKF_MAX_AXIS_VEL_MPS) meas_speed = UKF_MAX_AXIS_VEL_MPS;
                if (meas_speed < MIN_MEAS_VELOCITY_MPS) meas_speed = MIN_MEAS_VELOCITY_MPS;
                printf("[DBG-UKF-INIT] det=%d raw_vel=%.2f ukf_spd=%.2f rad_vel=%.2f init_spd_mps=%.2f\n",
                       i, detections[i].velocity, detections[i].ukf_speed_mps,
                       detections[i].radial_velocity_mps, meas_speed);

                double dir_az_deg = az_deg;
                if (isfinite(detections[i].azimuth) && detections[i].azimuth >= 0.0 && detections[i].azimuth <= 360.0) {
                    dir_az_deg = detections[i].azimuth;
                }

                double dir_e = 0.0, dir_n = 0.0, dir_u = 0.0;
                double horiz_norm = sqrt(d_east * d_east + d_north * d_north);
                double norm_3d = sqrt(d_east * d_east + d_north * d_north + d_up * d_up);
                if (norm_3d > 1.0) {
                    dir_e = d_east / norm_3d;
                    dir_n = d_north / norm_3d;
                    dir_u = d_up / norm_3d;
                } else if (horiz_norm > 1.0) {
                    dir_e = d_east / horiz_norm;
                    dir_n = d_north / horiz_norm;
                    dir_u = 0.0;
                } else {
                    double az_rad = deg2rad(dir_az_deg);
                    double el_rad = deg2rad(isfinite(el_deg) ? el_deg : 0.0);
                    dir_e = cos(el_rad) * sin(az_rad);
                    dir_n = cos(el_rad) * cos(az_rad);
                    dir_u = sin(el_rad);
                }

                double initial_state[6] = {
                    d_east,
                    meas_speed * dir_e,
                    d_north,
                    meas_speed * dir_n,
                    d_up,
                    meas_speed * dir_u
                };
                double initial_cov[6][6] = {
                    {200,0,0,0,0,0},{0,200,0,0,0,0},{0,0,200,0,0,0},
                    {0,0,0,200,0,0},{0,0,0,0,200,0},{0,0,0,0,0,200}
                };
                ukf_init(&trackers[j], initial_state, initial_cov);
                trackers[j].active = true;
                trackers[j].last_update = current_time;
                trackers[j].track_uid = next_track_uid++;
                init_cnt++;

                if (current_time - last_ukf_dbg_ms >= 2000) {
                    printf("[UKF2D-DBG] Init uid=%u ENU=(%.0f,%.0f,%.0f)m spd=%.1fkm/h (assoc=%d,init=%d)\n",
                           trackers[j].track_uid, d_east, d_north, d_up, meas_speed * 3.6, assoc_cnt, init_cnt);
                    fflush(stdout);
                    last_ukf_dbg_ms = current_time;
                }
                break;
            }
        }
    }
}

void convert_ukf_to_tracked_target(const UKF* ukf, TrackedTarget* target) {
    if (!ukf || !target || !ukf->active) return;

    double x = ukf->x[0], vx = ukf->x[1];
    double y = ukf->x[2], vy = ukf->x[3];
    double z = ukf->x[4], vz = ukf->x[5];

    double range = sqrt(x * x + y * y + z * z);
    bool is_sim = use_simulated_data || (cfg.sample_rate == 1500000);
    double current_sr = is_sim ? (double)cfg.sample_rate : ((double)cfg.sample_rate / (double)DECIMATION_FACTOR);

    /* x = East, y = North => compass azimuth clockwise from North is atan2(x, y) */
    double compass_az = fmod(rad2deg(atan2(x, y)) + 360.0, 360.0);

    double rx_lat = cfg.sdr_position.lat;
    double rx_lon = cfg.sdr_position.lon;
    double rx_height = cfg.sdr_position.height;
    double rx_ecef_x, rx_ecef_y, rx_ecef_z;
    lla_to_ecef(rx_lat, rx_lon, rx_height, &rx_ecef_x, &rx_ecef_y, &rx_ecef_z);

    double target_ecef_x, target_ecef_y, target_ecef_z;
    enu_to_ecef(x, y, z, rx_lat, rx_lon, rx_ecef_x, rx_ecef_y, rx_ecef_z,
                &target_ecef_x, &target_ecef_y, &target_ecef_z);

    double t_lat = NAN, t_lon = NAN, t_alt = NAN;
    ecef_to_lla(target_ecef_x, target_ecef_y, target_ecef_z, &t_lat, &t_lon, &t_alt);

    int tx_idx = (target->detecting_sdr >= 0 && target->detecting_sdr < MAX_DEVICES)
                 ? target->detecting_sdr : 0;
    double tx_ecef_x, tx_ecef_y, tx_ecef_z;
    lla_to_ecef(cfg.transmitters[tx_idx].lat, cfg.transmitters[tx_idx].lon, cfg.transmitters[tx_idx].height,
                &tx_ecef_x, &tx_ecef_y, &tx_ecef_z);
    double r_rx = sqrt(pow(target_ecef_x - rx_ecef_x, 2) +
                       pow(target_ecef_y - rx_ecef_y, 2) +
                       pow(target_ecef_z - rx_ecef_z, 2));
    double r_tx = sqrt(pow(target_ecef_x - tx_ecef_x, 2) +
                       pow(target_ecef_y - tx_ecef_y, 2) +
                       pow(target_ecef_z - tx_ecef_z, 2));
    double bistatic_r = r_tx + r_rx - cfg.transmitters[tx_idx].range_bias_m;
    double d_tx_rx = sqrt(pow(rx_ecef_x - tx_ecef_x, 2) +
                          pow(rx_ecef_y - tx_ecef_y, 2) +
                          pow(rx_ecef_z - tx_ecef_z, 2));
    double excess_m = bistatic_r - d_tx_rx;
    if (excess_m < 0.0) excess_m = 0.0;
    printf("[DBG-UKF-OUT] uid=%u tx_idx=%d r_tx_m=%.1f r_rx_m=%.1f d_tx_rx_m=%.1f bias_m=%.1f bist_m=%.1f ukf_spd_mps=%.2f\n",
           ukf->track_uid, tx_idx, r_tx, r_rx, d_tx_rx, cfg.transmitters[tx_idx].range_bias_m,
           bistatic_r, sqrt(ukf->x[1]*ukf->x[1] + ukf->x[3]*ukf->x[3] + ukf->x[5]*ukf->x[5]));

    DWORD now_tx = GetTickCount();
    if (now_tx - g_last_ukf_tx_sel_dbg_ms >= 2000) {
        printf("[UKF-TX-SEL-DBG] uid=%u det_sdr=%d chosen_tx=%d freq_MHz=%.1f excess_m=%.1f\n",
               ukf->track_uid, target->detecting_sdr, tx_idx,
               cfg.transmitters[tx_idx].freq_hz / 1e6, excess_m);
        fflush(stdout);
        g_last_ukf_tx_sel_dbg_ms = now_tx;
    }

    target->id = ukf->id;
    target->track_uid = ukf->track_uid;
    target->azimuth = compass_az;
    target->elevation = rad2deg(atan2(z, sqrt(x * x + y * y)));
    target->latitude = t_lat;
    target->longitude = t_lon;
    target->altitude = t_alt;
    target->range = range;
    target->confidence = ukf->confidence > 0 ? ukf->confidence : 0.85;
    target->last_update = ukf->last_update;
    target->range_bin = (int)((excess_m * current_sr) / cfg.c + 0.5);
    target->bistatic_range_m = bistatic_r;
    target->yagi_azimuth_deg = cfg.yagi_azimuth_deg;
    target->ellipse_residual_m = NAN;
    target->detecting_sdr = tx_idx;

    double ukf_speed = sqrt(vx*vx + vy*vy + vz*vz);
    target->velocity            = (ukf_speed > 0.0) ? ukf_speed : 0.0;
    target->ukf_speed_mps       = target->velocity;
    target->radial_velocity_mps = target->velocity;
}