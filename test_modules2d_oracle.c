#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "globals.h"
#include "Geodetic_ECEF.h"

/* Minimal stubs for symbols referenced by modules2DS2.c when unit-testing math */
volatile bool running = false;
Config cfg;
bool use_simulated_data = true;
volatile bool start_streaming = false;
bool first_reading_done = false;
unsigned int next_track_uid = 1;
CRITICAL_SECTION cs;
bool data_is_valid = false;
DWORD last_snapshot_time = 0;
int seen[MAX_DEVICES * 2];
int sdr_started[MAX_DEVICES];
short xi_all[MAX_DEVICES * 2][MAX_SAMPLES];
short xq_all[MAX_DEVICES * 2][MAX_SAMPLES];
float ambiguity_matrix_global[LAGS][DOPPLERS];
HANDLE hDataReadyEvent = NULL;
HANDLE hProcessingDoneEvent = NULL;
HANDLE hRecorderEvent = NULL;
volatile long g_processing_counter = 0;
int g_mode_choice = 0;
char event_buffer[EVENT_BUFFER_SIZE][MAX_JSON_FRAME_SIZE];
int buffer_index = 0;
volatile bool is_recording = false;
int post_trigger_counter = 0;
TargetPosition sdr_targets[MAX_DEVICES][MAX_TARGETS];
int sdr_target_counts[MAX_DEVICES];
SignalMetrics signal_metrics[MAX_DEVICES * 2];
double steering_vectors[360][90][MAX_DEVICES * 2][2];

void initialize_globals(void) {}
void cleanup_globals(void) {}
void validate_iq_block(void) {}
void ukf_init(UKF *ukf, double initial_state[6], double initial_covariance[6][6]) {
    (void)ukf; (void)initial_state; (void)initial_covariance;
}
void ukf_predict(UKF *ukf, double dt) {
    (void)ukf; (void)dt;
}
void ukf_update(UKF *ukf, double z_meas[3]) {
    (void)ukf; (void)z_meas;
}
void music_algorithm(short xi_in[MAX_DEVICES * 2][MAX_SAMPLES], short xq_in[MAX_DEVICES * 2][MAX_SAMPLES],
                     int n, double *az_spec, double *el_spec) {
    (void)xi_in; (void)xq_in; (void)n; (void)az_spec; (void)el_spec;
}
double apply_music_offset_for_sdr(double az_deg, int sdr) {
    (void)sdr;
    return az_deg;
}
void calculate_range_doppler_map(int sdr_index, float out_matrix[LAGS][DOPPLERS]) {
    (void)sdr_index; (void)out_matrix;
}
void detect_targets_2d_cfar(const float matrix[LAGS][DOPPLERS],
                             index_t detected_peaks[MAX_TARGETS][2], int *target_count) {
    (void)matrix; (void)detected_peaks;
    if (target_count) *target_count = 0;
}
void log_error(const char *fmt, ...) {
    (void)fmt;
}

/* Include modules2DS2.c directly so static math helpers are accessible in this test TU */
#include "modules2DS2.c"

void buffer_and_check_triggers(const float rd_map[LAGS][DOPPLERS], const double *az_spec, const double *el_spec,
                               const TrackedTarget *tracks, int track_count, const SignalMetrics *metrics, float music_az) {
    (void)rd_map; (void)az_spec; (void)el_spec; (void)tracks; (void)track_count; (void)metrics; (void)music_az;
}

static void init_test_cfg(void) {
    memset(&cfg, 0, sizeof(cfg));
    cfg.sample_rate = 1500000;
    cfg.c = 299792458.0;
    cfg.min_velocity_kph = 36.0;
    cfg.max_speed_mps = 750.0;
    cfg.altitude_min_m = -500.0;
    cfg.altitude_max_m = 25000.0;
    cfg.validation.ellipse_residual_max_m = 1000.0;
    cfg.min_confidence = 0.0;
    cfg.yagi_azimuth_deg = 90.0;
    cfg.max_track_age_ms = 6000;

    cfg.sdr_position.lat = 35.066052;
    cfg.sdr_position.lon = 33.541771;
    cfg.sdr_position.height = 137.0;

    double rx_ecef[3];
    lla_to_ecef(cfg.sdr_position.lat, cfg.sdr_position.lon, cfg.sdr_position.height,
                &rx_ecef[0], &rx_ecef[1], &rx_ecef[2]);

    double tx_enu_init[3][3] = {
        {-25000.0,  15000.0, 400.0},
        { 28000.0,  12000.0, 350.0},
        {  4000.0, -26000.0, 500.0}
    };
    double freqs[3] = {634e6, 506e6, 586e6};
    double biases[3] = {1001.9, 1001.9, 1001.9};

    for (int i = 0; i < 3; i++) {
        double tx_ecef[3];
        enu_to_ecef(tx_enu_init[i][0], tx_enu_init[i][1], tx_enu_init[i][2],
                    cfg.sdr_position.lat, cfg.sdr_position.lon,
                    rx_ecef[0], rx_ecef[1], rx_ecef[2],
                    &tx_ecef[0], &tx_ecef[1], &tx_ecef[2]);
        ecef_to_lla(tx_ecef[0], tx_ecef[1], tx_ecef[2],
                    &cfg.transmitters[i].lat, &cfg.transmitters[i].lon, &cfg.transmitters[i].height);
        cfg.transmitters[i].freq_hz = freqs[i];
        cfg.transmitters[i].range_bias_m = biases[i];
        snprintf(cfg.transmitters[i].serial, sizeof(cfg.transmitters[i].serial), "SDR%d", i);
    }
}

int main(void) {
    init_test_cfg();

    double tx_e[3], tx_n[3], tx_u[3];
    for (int i = 0; i < 3; i++) {
        get_tx_enu_meters(i, &tx_e[i], &tx_n[i], &tx_u[i]);
    }

    double true_e = 14500.0, true_n = 9200.0, true_u = 3200.0;
    double true_ve = 115.0, true_vn = -45.0, true_vu = 3.0;

    double d_rx = sqrt(true_e * true_e + true_n * true_n + true_u * true_u);
    double ux_rx = true_e / d_rx, uy_rx = true_n / d_rx, uz_rx = true_u / d_rx;

    DetectionPeak pks[3];
    memset(pks, 0, sizeof(pks));

    printf("=== Actual modules2DS2.c Math Oracle Check (Quantized Range Bins) ===\n");
    for (int i = 0; i < 3; i++) {
        double dx = true_e - tx_e[i];
        double dy = true_n - tx_n[i];
        double dz = true_u - tx_u[i];
        double d_tx = sqrt(dx * dx + dy * dy + dz * dz);
        double d_tx_rx = sqrt(tx_e[i] * tx_e[i] + tx_n[i] * tx_n[i] + tx_u[i] * tx_u[i]);
        double true_excess = (d_tx + d_rx) - d_tx_rx;

        double fs = get_effective_sample_rate_local();
        double c_val = get_c_local();
        int r_bin = (int)llround((true_excess * fs) / c_val);
        if (r_bin < 1) r_bin = 1;

        double c_bist = compute_bistatic_range_m(i, r_bin, tx_e[i], tx_n[i], tx_u[i]);
        double expected_bist = (d_tx + d_rx) - cfg.transmitters[i].range_bias_m;

        double ux_tx = dx / d_tx, uy_tx = dy / d_tx, uz_tx = dz / d_tx;
        double sx = ux_rx + ux_tx, sy = uy_rx + uy_tx, sz = uz_rx + uz_tx;
        double wl = c_val / get_tx_freq_hz_local(i);
        double f_dop = -(true_ve * sx + true_vn * sy + true_vu * sz) / wl;

        double c_spd = NAN;
        bool spd_ok = compute_bistatic_speed_mps(true_e, true_n, true_u, tx_e[i], tx_n[i], tx_u[i], f_dop, i, &c_spd);

        pks[i].sdr = i;
        pks[i].range_bin = r_bin;
        pks[i].doppler_bin = DOPPLERS / 2;
        pks[i].doppler_hz = f_dop;
        pks[i].excess_range_m = range_bin_to_excess_m(r_bin);
        pks[i].bistatic_range_m = c_bist;
        pks[i].speed_mps = fabs(doppler_hz_to_speed_mps(f_dop, i));
        pks[i].snr = 20.0 + i;

        printf("SDR %d: r_bin=%d | c_bist=%.2f m (exp=%.2f m, diff=%.2f m) | spd_ok=%d c_spd=%.2f m/s\n",
               i, r_bin, c_bist, expected_bist, fabs(c_bist - expected_bist), spd_ok ? 1 : 0, spd_ok ? c_spd : -1.0);
    }

    MultilaterationCandidate cand;
    build_candidate_from_triplet(&pks[0], &pks[1], &pks[2], tx_e, tx_n, tx_u, 0.0, 0.0, false, &cand);

    double pos_err_m = sqrt((cand.x - true_e) * (cand.x - true_e) +
                            (cand.y - true_n) * (cand.y - true_n) +
                            (cand.z - true_u) * (cand.z - true_u));

    printf("\n=== Quantized Bin Candidate Result ===\n");
    printf("Solved ENU : (%.2f, %.2f, %.2f) m vs True (%.2f, %.2f, %.2f) m\n",
           cand.x, cand.y, cand.z, true_e, true_n, true_u);
    printf("Pos Err    : %.2f m | residual_m : %.2f m | valid : %d | speed_mps : %.2f\n",
           pos_err_m, cand.residual_m, cand.valid ? 1 : 0, cand.speed_mps);

    DetectionPeak exact_pks[3];
    memcpy(exact_pks, pks, sizeof(exact_pks));
    for (int i = 0; i < 3; i++) {
        double dx = true_e - tx_e[i];
        double dy = true_n - tx_n[i];
        double dz = true_u - tx_u[i];
        double d_tx = sqrt(dx * dx + dy * dy + dz * dz);
        exact_pks[i].bistatic_range_m = (d_tx + d_rx) - cfg.transmitters[i].range_bias_m;
    }

    MultilaterationCandidate exact_cand;
    build_candidate_from_triplet(&exact_pks[0], &exact_pks[1], &exact_pks[2],
                                 tx_e, tx_n, tx_u, 0.0, 0.0, false, &exact_cand);

    double exact_err_m = sqrt((exact_cand.x - true_e) * (exact_cand.x - true_e) +
                              (exact_cand.y - true_n) * (exact_cand.y - true_n) +
                              (exact_cand.z - true_u) * (exact_cand.z - true_u));

    printf("\n=== Unquantized Bistatic Range Result ===\n");
    printf("Solved ENU : (%.2f, %.2f, %.2f) m vs True (%.2f, %.2f, %.2f) m\n",
           exact_cand.x, exact_cand.y, exact_cand.z, true_e, true_n, true_u);
    printf("Pos Err    : %.4f m | residual_m : %.4f m | valid : %d | speed_mps : %.2f\n",
           exact_err_m, exact_cand.residual_m, exact_cand.valid ? 1 : 0, exact_cand.speed_mps);

    return 0;
}