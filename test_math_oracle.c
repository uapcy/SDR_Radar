#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define NUM_TX 3
#define C_LIGHT 299792458.0

typedef struct {
    double e;
    double n;
    double u;
} Vec3;

typedef struct {
    double freq_hz;
    double range_bias_m;
    Vec3 tx_enu; /* Transmitter position in RX-centered ENU (m) */
} TxConfig;

static double vec_norm(Vec3 v) {
    return sqrt(v.e * v.e + v.n * v.n + v.u * v.u);
}

static double vec_dot(Vec3 a, Vec3 b) {
    return a.e * b.e + a.n * b.n + a.u * b.u;
}

static Vec3 vec_sub(Vec3 a, Vec3 b) {
    Vec3 r = {a.e - b.e, a.n - b.n, a.u - b.u};
    return r;
}

static Vec3 vec_add(Vec3 a, Vec3 b) {
    Vec3 r = {a.e + b.e, a.n + b.n, a.u + b.u};
    return r;
}

static Vec3 vec_scale(Vec3 v, double s) {
    Vec3 r = {v.e * s, v.n * s, v.u * s};
    return r;
}

/* Analytical bistatic range relative to RX origin (0,0,0), with optional bias subtraction */
static double oracle_bistatic_range_m(Vec3 rx_enu, Vec3 tx_enu, Vec3 tg_enu, double range_bias_m) {
    double d_tx_tg = vec_norm(vec_sub(tg_enu, tx_enu));
    double d_tg_rx = vec_norm(vec_sub(tg_enu, rx_enu));
    return d_tx_tg + d_tg_rx - range_bias_m;
}

/* Analytical bistatic Doppler shift (Hz) for stationary RX/TX and target velocity v_tg */
static double oracle_bistatic_doppler_hz(Vec3 rx_enu, Vec3 tx_enu, Vec3 tg_enu, Vec3 v_tg, double freq_hz) {
    Vec3 u_tg_to_rx = vec_sub(rx_enu, tg_enu);
    Vec3 u_tg_to_tx = vec_sub(tx_enu, tg_enu);
    double n_rx = vec_norm(u_tg_to_rx);
    double n_tx = vec_norm(u_tg_to_tx);
    if (n_rx < 1e-9 || n_tx < 1e-9) {
        return NAN;
    }
    u_tg_to_rx = vec_scale(u_tg_to_rx, 1.0 / n_rx);
    u_tg_to_tx = vec_scale(u_tg_to_tx, 1.0 / n_tx);

    Vec3 sum_u = vec_add(u_tg_to_rx, u_tg_to_tx);
    double lambda = C_LIGHT / freq_hz;
    /* Negative sign follows standard approach = positive Doppler convention */
    return -(vec_dot(v_tg, sum_u)) / lambda;
}

/* Analytical bistatic speed magnitude along bisector unit vector */
static double oracle_bistatic_speed_mps(Vec3 rx_enu, Vec3 tx_enu, Vec3 tg_enu, Vec3 v_tg) {
    Vec3 u_tg_to_rx = vec_sub(rx_enu, tg_enu);
    Vec3 u_tg_to_tx = vec_sub(tx_enu, tg_enu);
    double n_rx = vec_norm(u_tg_to_rx);
    double n_tx = vec_norm(u_tg_to_tx);
    if (n_rx < 1e-9 || n_tx < 1e-9) {
        return NAN;
    }
    u_tg_to_rx = vec_scale(u_tg_to_rx, 1.0 / n_rx);
    u_tg_to_tx = vec_scale(u_tg_to_tx, 1.0 / n_tx);

    Vec3 sum_u = vec_add(u_tg_to_rx, u_tg_to_tx);
    double s_norm = vec_norm(sum_u);
    if (s_norm < 1e-9) {
        return NAN;
    }
    /* Projected speed along bisector direction */
    return fabs(vec_dot(v_tg, sum_u)) / s_norm;
}

/* Gauss-Newton 3-TX bistatic range solver for testing consistency of R_i = ||x - tx_i|| + ||x|| */
static int solve_3tx_from_bistatic_ranges(
    Vec3 rx_enu,
    const TxConfig tx[NUM_TX],
    const double r_bist[NUM_TX],
    Vec3 init_guess,
    Vec3 *out_pos,
    double *out_rms_residual_m
) {
    Vec3 x = init_guess;
    const int max_iter = 40;

    for (int iter = 0; iter < max_iter; ++iter) {
        double jtj[3][3] = {{0}};
        double jtr[3] = {0};
        double r_rx = vec_norm(vec_sub(x, rx_enu));
        if (r_rx < 1e-6) {
            r_rx = 1e-6;
        }
        Vec3 g_rx = vec_scale(vec_sub(x, rx_enu), 1.0 / r_rx);

        for (int i = 0; i < NUM_TX; ++i) {
            Vec3 diff_tx = vec_sub(x, tx[i].tx_enu);
            double d_tx = vec_norm(diff_tx);
            if (d_tx < 1e-6) {
                d_tx = 1e-6;
            }
            Vec3 g_tx = vec_scale(diff_tx, 1.0 / d_tx);

            /* Model includes bias if r_bist was measured with bias already subtracted */
            double pred_r = d_tx + r_rx - tx[i].range_bias_m;
            double err = pred_r - r_bist[i];

            double grad[3] = {
                g_tx.e + g_rx.e,
                g_tx.n + g_rx.n,
                g_tx.u + g_rx.u
            };

            for (int r = 0; r < 3; ++r) {
                jtr[r] -= grad[r] * err;
                for (int c = 0; c < 3; ++c) {
                    jtj[r][c] += grad[r] * grad[c];
                }
            }
        }

        /* Small damping for numerical stability */
        for (int d = 0; d < 3; ++d) {
            jtj[d][d] += 1e-9;
        }

        /* Solve 3x3 linear system jtj * dx = jtr using Gaussian elimination */
        double a[3][4];
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                a[r][c] = jtj[r][c];
            }
            a[r][3] = jtr[r];
        }

        for (int col = 0; col < 3; ++col) {
            int piv = col;
            for (int row = col + 1; row < 3; ++row) {
                if (fabs(a[row][col]) > fabs(a[piv][col])) {
                    piv = row;
                }
            }
            if (fabs(a[piv][col]) < 1e-15) {
                return 0;
            }
            if (piv != col) {
                for (int k = col; k < 4; ++k) {
                    double tmp = a[col][k];
                    a[col][k] = a[piv][k];
                    a[piv][k] = tmp;
                }
            }
            for (int row = col + 1; row < 3; ++row) {
                double factor = a[row][col] / a[col][col];
                for (int k = col; k < 4; ++k) {
                    a[row][k] -= factor * a[col][k];
                }
            }
        }

        double dx[3] = {0};
        for (int row = 2; row >= 0; --row) {
            double sum = a[row][3];
            for (int k = row + 1; k < 3; ++k) {
                sum -= a[row][k] * dx[k];
            }
            dx[row] = sum / a[row][row];
        }

        x.e += dx[0];
        x.n += dx[1];
        x.u += dx[2];

        if (sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]) < 1e-7) {
            break;
        }
    }

    double r_rx = vec_norm(vec_sub(x, rx_enu));
    if (r_rx < 1e-6) {
        r_rx = 1e-6;
    }
    double sq_err = 0.0;
    for (int i = 0; i < NUM_TX; ++i) {
        double d_tx = vec_norm(vec_sub(x, tx[i].tx_enu));
        double pred_r = d_tx + r_rx - tx[i].range_bias_m;
        double e = pred_r - r_bist[i];
        sq_err += e * e;
    }

    *out_pos = x;
    *out_rms_residual_m = sqrt(sq_err / NUM_TX);
    return 1;
}

int main(void) {
    /* Receiver at ENU origin (0, 0, 0) */
    Vec3 rx_enu = {0.0, 0.0, 0.0};

    /* Replace these 3 transmitter ENU positions, frequencies, and biases with your actual config */
    TxConfig tx[NUM_TX] = {
        {100e6, 0.0, {-25000.0,  15000.0, 400.0}},
        {100e6, 0.0, { 28000.0,  12000.0, 350.0}},
        {100e6, 0.0, {  4000.0, -26000.0, 500.0}}
    };

    /* Known ground-truth target position (ENU meters) and velocity (m/s) */
    Vec3 true_tg_enu = {14500.0, 9200.0, 3200.0};
    Vec3 true_v_tg   = {115.0, -45.0, 3.0};
    double true_speed = vec_norm(true_v_tg);

    printf("=== Ground-Truth Target ===\n");
    printf("True ENU Pos : (%.3f, %.3f, %.3f) m\n", true_tg_enu.e, true_tg_enu.n, true_tg_enu.u);
    printf("True Vel Vec : (%.3f, %.3f, %.3f) m/s | |v| = %.3f m/s\n\n",
           true_v_tg.e, true_v_tg.n, true_v_tg.u, true_speed);

    double r_bist[NUM_TX];
    printf("=== Per-SDR Exact Analytical Ranges & Doppler ===\n");
    for (int i = 0; i < NUM_TX; ++i) {
        double d_tx_rx = vec_norm(vec_sub(tx[i].tx_enu, rx_enu));
        r_bist[i] = oracle_bistatic_range_m(rx_enu, tx[i].tx_enu, true_tg_enu, tx[i].range_bias_m);
        double excess_m = (r_bist[i] + tx[i].range_bias_m) - d_tx_rx;
        double f_dop_hz = oracle_bistatic_doppler_hz(rx_enu, tx[i].tx_enu, true_tg_enu, true_v_tg, tx[i].freq_hz);
        double v_bis = oracle_bistatic_speed_mps(rx_enu, tx[i].tx_enu, true_tg_enu, true_v_tg);

        printf("SDR %d: d_tx_rx=%.2f m | excess=%.2f m | bistatic_range=%.2f m | f_dop=%.3f Hz | v_bis=%.3f m/s\n",
               i, d_tx_rx, excess_m, r_bist[i], f_dop_hz, v_bis);
    }

    /* Test 3-TX multilateration on exact noiseless ranges */
    Vec3 init_guess = {10000.0, 5000.0, 2000.0};
    Vec3 solved_pos = {0.0, 0.0, 0.0};
    double rms_res = -1.0;

    int ok = solve_3tx_from_bistatic_ranges(rx_enu, tx, r_bist, init_guess, &solved_pos, &rms_res);
    Vec3 pos_err = vec_sub(solved_pos, true_tg_enu);

    printf("\n=== 3-TX Multilateration Oracle Check ===\n");
    printf("Converged    : %s\n", ok ? "YES" : "NO");
    printf("Solved ENU   : (%.3f, %.3f, %.3f) m\n", solved_pos.e, solved_pos.n, solved_pos.u);
    printf("Pos Error    : (%.6f, %.6f, %.6f) m | Norm = %.6f m\n",
           pos_err.e, pos_err.n, pos_err.u, vec_norm(pos_err));
    printf("RMS Residual : %.6f m\n", rms_res);

    return ok ? 0 : 1;
}