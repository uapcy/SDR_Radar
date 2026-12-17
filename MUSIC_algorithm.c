// MUSIC_algorithm_3.c - 6-channel spatial covariance + MUSIC DOA with full phase & conditioning diagnostics
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <windows.h>
#include <gsl/gsl_matrix.h>
#include <gsl/gsl_vector.h>
#include <gsl/gsl_eigen.h>
#include <gsl/gsl_complex.h>
#include <gsl/gsl_complex_math.h>
#include "MUSIC_algorithm.h"
#include "globals.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static bool g_steering_ready = false;
static double g_steering_freq_hz = 0.0;
static DWORD g_last_music_dbg_ms = 0;
static DWORD g_last_music_fix_dbg_ms = 0;

void precompute_steering_vectors_for_freq(double freq_hz) {
    if (!isfinite(freq_hz) || freq_hz <= 0.0) {
        printf("[MUSIC-ERR] Invalid calibration/steering frequency: %.2f Hz\n", freq_hz);
        fflush(stdout);
        return;
    }

    double wavelength = cfg.c / freq_hz;
    if (!isfinite(wavelength) || wavelength <= 0.0) {
        printf("[MUSIC-ERR] Invalid computed wavelength=%.6f m for freq=%.2f Hz\n", wavelength, freq_hz);
        fflush(stdout);
        return;
    }

    int num_ant = cfg.antenna_array.num_antennas;
    if (num_ant <= 0 || num_ant > MAX_DEVICES * 2) {
        num_ant = MAX_DEVICES * 2;
    }

    double k = 2.0 * M_PI / wavelength;
    printf("[MUSIC-INFO] Precomputing steering vectors (freq=%.3f MHz, lambda=%.4f m, k=%.4f rad/m, num_ant=%d)\n",
           freq_hz / 1e6, wavelength, k, num_ant);
    for (int m = 0; m < num_ant; m++) {
        printf("[MUSIC-INFO]   ant[%d] pos=(%.4f, %.4f, %.4f) m\n",
               m,
               cfg.antenna_array.positions[m][0],
               cfg.antenna_array.positions[m][1],
               cfg.antenna_array.positions[m][2]);
    }
    fflush(stdout);

    for (int az = 0; az < 360; az++) {
        double az_rad = (double)az * M_PI / 180.0;
        for (int el = 0; el < 90; el++) {
            double el_rad = (double)el * M_PI / 180.0;
            /* ENU unit wave arrival vector (az clockwise from North, el above horizon) */
            double ux = cos(el_rad) * sin(az_rad);
            double uy = cos(el_rad) * cos(az_rad);
            double uz = sin(el_rad);

            for (int m = 0; m < MAX_DEVICES * 2; m++) {
                if (m < num_ant) {
                    double px = cfg.antenna_array.positions[m][0];
                    double py = cfg.antenna_array.positions[m][1];
                    double pz = cfg.antenna_array.positions[m][2];
                    double phase = k * (px * ux + py * uy + pz * uz);
                    steering_vectors[az][el][m][0] = cos(phase);
                    steering_vectors[az][el][m][1] = sin(phase);
                } else {
                    steering_vectors[az][el][m][0] = 0.0;
                    steering_vectors[az][el][m][1] = 0.0;
                }
            }
        }
    }

    g_steering_freq_hz = freq_hz;
    g_steering_ready = true;
}

void precompute_steering_vectors_per_element(void) {
    int num_ant = cfg.antenna_array.num_antennas;
    if (num_ant <= 0 || num_ant > MAX_DEVICES * 2) {
        num_ant = MAX_DEVICES * 2;
    }

    /* Per-element k[m] = 2*pi*f_tx[m]/c, where f_tx[m] = cfg.transmitters[m/2].freq_hz.
     * Element m belongs to SDR (m/2); its D-ant and S-ant tuners share that SDR's TX frequency. */
    double k_m[MAX_DEVICES * 2] = {0.0};
    double lambda_m[MAX_DEVICES * 2] = {0.0};
    for (int m = 0; m < num_ant; m++) {
        int sdr = m / 2;
        double f_tx = cfg.transmitters[sdr].freq_hz;
        if (!isfinite(f_tx) || f_tx <= 0.0) {
            printf("[MUSIC-ERR] precompute_steering_vectors_per_element: element %d SDR %d has invalid freq_hz=%.3f\n",
                   m, sdr, f_tx);
            fflush(stdout);
            return;
        }
        lambda_m[m] = cfg.c / f_tx;
        k_m[m] = 2.0 * M_PI / lambda_m[m];
    }

    printf("[MUSIC-INFO] Precomputing per-element steering vectors (num_ant=%d)\n", num_ant);
    for (int m = 0; m < num_ant; m++) {
        printf("[MUSIC-INFO]   ant[%d] sdr=%d pos=(%.4f, %.4f, %.4f) m  f_tx=%.3f MHz  lambda=%.6f m  k=%.6f rad/m\n",
               m, m / 2,
               cfg.antenna_array.positions[m][0],
               cfg.antenna_array.positions[m][1],
               cfg.antenna_array.positions[m][2],
               cfg.transmitters[m / 2].freq_hz / 1e6,
               lambda_m[m], k_m[m]);
    }
    fflush(stdout);

    for (int az = 0; az < 360; az++) {
        double az_rad = (double)az * M_PI / 180.0;
        for (int el = 0; el < 90; el++) {
            double el_rad = (double)el * M_PI / 180.0;
            double ux = cos(el_rad) * sin(az_rad);
            double uy = cos(el_rad) * cos(az_rad);
            double uz = sin(el_rad);

            for (int m = 0; m < MAX_DEVICES * 2; m++) {
                if (m < num_ant) {
                    double px = cfg.antenna_array.positions[m][0];
                    double py = cfg.antenna_array.positions[m][1];
                    double pz = cfg.antenna_array.positions[m][2];
                    double phase = k_m[m] * (px * ux + py * uy + pz * uz);
                    steering_vectors[az][el][m][0] = cos(phase);
                    steering_vectors[az][el][m][1] = sin(phase);
                } else {
                    steering_vectors[az][el][m][0] = 0.0;
                    steering_vectors[az][el][m][1] = 0.0;
                }
            }
        }
    }

    g_steering_freq_hz = 0.0; /* no single frequency applies */
    g_steering_ready = true;
}

void precompute_steering_vectors(void) {
    /* Runtime array is multi-frequency (3 TX freqs across 6 elements), so a single
     * cfg.antenna_array.wavelength cannot model it. Use per-element k[m]. */
    precompute_steering_vectors_per_element();
}

bool check_matrix_conditioning(const gsl_matrix_complex *R) {
    if (!R || R->size1 != R->size2 || R->size1 == 0) return false;
    size_t M = R->size1;

    double min_diag = 1e300;
    double max_diag = 0.0;
    double off_diag_norm = 0.0;

    for (size_t i = 0; i < M; i++) {
        for (size_t j = 0; j < M; j++) {
            gsl_complex z = gsl_matrix_complex_get(R, i, j);
            double mag = gsl_complex_abs(z);
            if (!isfinite(mag)) return false;
            if (i == j) {
                double re = GSL_REAL(z);
                if (!isfinite(re) || re <= 0.0) return false;
                if (re < min_diag) min_diag = re;
                if (re > max_diag) max_diag = re;
            } else {
                off_diag_norm += mag * mag;
            }
        }
    }

    if (max_diag <= 1e-12) return false;
    if ((max_diag / min_diag) > 1e8) return false;
    (void)off_diag_norm;
    return true;
}

void music_algorithm(short xi_in[MAX_DEVICES * 2][MAX_SAMPLES],
                     short xq_in[MAX_DEVICES * 2][MAX_SAMPLES],
                     int n,
                     double *azimuth_spectrum,
                     double *elevation_spectrum) {
    if (!azimuth_spectrum || !elevation_spectrum) return;

    memset(azimuth_spectrum, 0, 360 * sizeof(double));
    memset(elevation_spectrum, 0, 90 * sizeof(double));

    if (!g_steering_ready) {
        precompute_steering_vectors();
        if (!g_steering_ready) return;
    }

    int M = cfg.antenna_array.num_antennas;
    if (M <= 0 || M > MAX_DEVICES * 2) M = MAX_DEVICES * 2;
    if (M < 2) return;

    if (n <= 0) n = MAX_SAMPLES;
    if (n > MAX_SAMPLES) n = MAX_SAMPLES;

    /* Copy IQ safely under critical section */
    static double buf_i[MAX_DEVICES * 2][MAX_SAMPLES];
    static double buf_q[MAX_DEVICES * 2][MAX_SAMPLES];
    int active_ch = 0;
    double ch_rms[MAX_DEVICES * 2] = {0};

    EnterCriticalSection(&cs);
    for (int m = 0; m < M; m++) {
        double mean_i = 0.0, mean_q = 0.0;
        for (int k = 0; k < n; k++) {
            mean_i += (double)xi_in[m][k];
            mean_q += (double)xq_in[m][k];
        }
        mean_i /= (double)n;
        mean_q /= (double)n;

        double pwr = 0.0;
        for (int k = 0; k < n; k++) {
            double di = (double)xi_in[m][k] - mean_i;
            double dq = (double)xq_in[m][k] - mean_q;
            buf_i[m][k] = di;
            buf_q[m][k] = dq;
            pwr += di * di + dq * dq;
        }
        ch_rms[m] = sqrt(pwr / (double)n);
        if (ch_rms[m] > 1e-6) active_ch++;
    }
    LeaveCriticalSection(&cs);

    if (active_ch < 2) {
        DWORD now = GetTickCount();
        if (now - g_last_music_dbg_ms >= 2000) {
            printf("[MUSIC-DBG] Skip: only %d active channels (need >=2)\n", active_ch);
            fflush(stdout);
            g_last_music_dbg_ms = now;
        }
        return;
    }

    /* Normalize each active channel to unit RMS so amplitude differences don't skew spatial covariance */
    for (int m = 0; m < M; m++) {
        if (ch_rms[m] > 1e-6) {
            double inv = 1.0 / ch_rms[m];
            for (int k = 0; k < n; k++) {
                buf_i[m][k] *= inv;
                buf_q[m][k] *= inv;
            }
        }
    }

    /* Sample spatial covariance matrix R = (1/n) * X * X^H */
    gsl_matrix_complex *R = gsl_matrix_complex_calloc((size_t)M, (size_t)M);
    if (!R) return;

    double inv_n = 1.0 / (double)n;
    for (int i = 0; i < M; i++) {
        for (int j = i; j < M; j++) {
            double sum_re = 0.0;
            double sum_im = 0.0;
            for (int k = 0; k < n; k++) {
                /* x_i * conj(x_j) = (ai + j bi)(aj - j bj) = (ai aj + bi bj) + j (bi aj - ai bj) */
                double ai = buf_i[i][k], bi = buf_q[i][k];
                double aj = buf_i[j][k], bj = buf_q[j][k];
                sum_re += ai * aj + bi * bj;
                sum_im += bi * aj - ai * bj;
            }
            sum_re *= inv_n;
            sum_im *= inv_n;
            if (i == j) {
                /* Diagonal loading for numerical stability */
                sum_re += 1e-3;
                sum_im = 0.0;
            }
            gsl_matrix_complex_set(R, (size_t)i, (size_t)j, gsl_complex_rect(sum_re, sum_im));
            if (i != j) {
                gsl_matrix_complex_set(R, (size_t)j, (size_t)i, gsl_complex_rect(sum_re, -sum_im));
            }
        }
    }

    if (!check_matrix_conditioning(R)) {
        DWORD now = GetTickCount();
        if (now - g_last_music_dbg_ms >= 2000) {
            printf("[MUSIC-DBG] Skip: covariance matrix R failed conditioning check\n");
            fflush(stdout);
            g_last_music_dbg_ms = now;
        }
        gsl_matrix_complex_free(R);
        return;
    }

    /* Hermitian eigendecomposition (ascending eigenvalues -> smallest are noise subspace) */
    gsl_vector *eval = gsl_vector_alloc((size_t)M);
    gsl_matrix_complex *evec = gsl_matrix_complex_alloc((size_t)M, (size_t)M);
    gsl_eigen_hermv_workspace *w = gsl_eigen_hermv_alloc((size_t)M);

    if (!eval || !evec || !w) {
        if (eval) gsl_vector_free(eval);
        if (evec) gsl_matrix_complex_free(evec);
        if (w) gsl_eigen_hermv_free(w);
        gsl_matrix_complex_free(R);
        return;
    }

    int status = gsl_eigen_hermv(R, eval, evec, w);
    gsl_eigen_hermv_sort(eval, evec, GSL_EIGEN_SORT_VAL_ASC);
    gsl_eigen_hermv_free(w);
    gsl_matrix_complex_free(R);

    if (status != 0) {
        gsl_vector_free(eval);
        gsl_matrix_complex_free(evec);
        return;
    }

    /* Assume up to num_sources = min(2, M - 1) signal eigenvalues; remaining are noise subspace */
    int num_sources = (M >= 4) ? 2 : 1;
    int noise_cols = M - num_sources;
    if (noise_cols < 1) noise_cols = 1;

    double best_az_val = -1.0;
    int best_az_idx = 0;
    double best_el_val = -1.0;
    int best_el_idx = 0;

    /* Evaluate pseudospectrum P(az, el) = 1 / || E_n^H a(az, el) ||^2 */
    for (int az = 0; az < 360; az++) {
        double max_over_el = 0.0;
        for (int el = 0; el < 45; el += 3) {
            double denom = 0.0;
            for (int col = 0; col < noise_cols; col++) {
                double dot_re = 0.0;
                double dot_im = 0.0;
                for (int m = 0; m < M; m++) {
                    gsl_complex u = gsl_matrix_complex_get(evec, (size_t)m, (size_t)col);
                    /* conj(u) * a */
                    double ur = GSL_REAL(u), ui = GSL_IMAG(u);
                    double ar = steering_vectors[az][el][m][0];
                    double ai = steering_vectors[az][el][m][1];
                    dot_re += ur * ar + ui * ai;
                    dot_im += ur * ai - ui * ar;
                }
                denom += dot_re * dot_re + dot_im * dot_im;
            }
            double p = 1.0 / (denom + 1e-9);
            if (p > max_over_el) max_over_el = p;
            if (p > elevation_spectrum[el]) elevation_spectrum[el] = p;
            if (p > best_el_val) {
                best_el_val = p;
                best_el_idx = el;
            }
        }
        azimuth_spectrum[az] = max_over_el;
        if (max_over_el > best_az_val) {
            best_az_val = max_over_el;
            best_az_idx = az;
        }
    }

    /* Fill un-sampled elevation bins linearly for smooth output */
    for (int el = 0; el < 45; el++) {
        int base = (el / 3) * 3;
        if (el != base && base + 3 < 45) {
            double frac = (double)(el - base) / 3.0;
            elevation_spectrum[el] = elevation_spectrum[base] * (1.0 - frac) +
                                     elevation_spectrum[base + 3] * frac;
        }
    }

    DWORD now = GetTickCount();
    if (now - g_last_music_dbg_ms >= 2000) {
        printf("[MUSIC-DBG] freq=%.3fMHz active_ch=%d rms=[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f] evals=[%.3f..%.3f] peak_az=%d deg (P=%.2f) peak_el=%d deg\n",
               g_steering_freq_hz / 1e6,
               active_ch,
               ch_rms[0], ch_rms[1], ch_rms[2], ch_rms[3], ch_rms[4], ch_rms[5],
               gsl_vector_get(eval, 0), gsl_vector_get(eval, (size_t)(M - 1)),
               best_az_idx, best_az_val, best_el_idx);
        fflush(stdout);
        g_last_music_dbg_ms = now;
    }

    if (now - g_last_music_fix_dbg_ms >= 2000) {
        double mean_az_p = 0.0;
        for (int a = 0; a < 360; a++) mean_az_p += azimuth_spectrum[a];
        mean_az_p /= 360.0;
        double ratio = (mean_az_p > 1e-12) ? (best_az_val / mean_az_p) : 0.0;
        printf("[MUSIC-FIX-DBG] freq=%.3fMHz best_az=%d best_el=%d peak_P=%.2f mean_P=%.2f ratio=%.2f\n",
               g_steering_freq_hz / 1e6, best_az_idx, best_el_idx, best_az_val, mean_az_p, ratio);
        fflush(stdout);
        g_last_music_fix_dbg_ms = now;
    }

    gsl_vector_free(eval);
    gsl_matrix_complex_free(evec);
}