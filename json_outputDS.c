#ifndef _CRT_SECURE_NO_WARNINGS
#define _CRT_SECURE_NO_WARNINGS
#endif
#ifndef _WINSOCK_DEPRECATED_NO_WARNINGS
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#endif
#include <winsock2.h>
#include <windows.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <stdbool.h>
#include <math.h>
#include "globals.h"
#include "cJSON.h"
#include "sockets.h"
#include "json_output.h"
#include "detection.h"
#include "ambiguity.h"
#include "data_validator.h"

#pragma warning(disable: 4100)

#define AMB_DOWNSAMPLE_LAG_STEP 4
#define AMB_DOWNSAMPLE_DOP_STEP 32
#define VISUALIZER_EMIT_INTERVAL_MS 1000

extern bool use_simulated_data;
extern int modules2d_get_tracked_dimension_mode(int index);
static CRITICAL_SECTION buffer_cs;

static TrackedTarget g_one_sdr_obs[MAX_TARGETS];
static int g_one_sdr_obs_count = 0;

void set_one_sdr_validation_observations(const TrackedTarget* obs, int obs_count) {
    EnterCriticalSection(&buffer_cs);
    memset(g_one_sdr_obs, 0, sizeof(g_one_sdr_obs));
    g_one_sdr_obs_count = 0;
    if (obs && obs_count > 0) {
        int n = (obs_count < MAX_TARGETS) ? obs_count : MAX_TARGETS;
        memcpy(g_one_sdr_obs, obs, (size_t)n * sizeof(TrackedTarget));
        g_one_sdr_obs_count = n;
    }
    printf("[JSON-1SDR-DBG] set_one_sdr_validation_observations count=%d\n", g_one_sdr_obs_count);
    fflush(stdout);
    LeaveCriticalSection(&buffer_cs);
}

int get_one_sdr_validation_observations(TrackedTarget* out_obs, int max_obs) {
    int n = 0;
    EnterCriticalSection(&buffer_cs);
    if (out_obs && max_obs > 0 && g_one_sdr_obs_count > 0) {
        n = (g_one_sdr_obs_count < max_obs) ? g_one_sdr_obs_count : max_obs;
        memcpy(out_obs, g_one_sdr_obs, (size_t)n * sizeof(TrackedTarget));
    }
    LeaveCriticalSection(&buffer_cs);
    return n;
}

static void add_field_if_finite(cJSON *obj, const char *key, double value) {
    if (isnan(value) || isinf(value)) return;
    cJSON_AddNumberToObject(obj, key, value);
}

static void lla_to_ecef_local(double lat_deg, double lon_deg, double h_m,
                               double *x, double *y, double *z) {
    const double a = 6378137.0;
    const double e_sq = 6.69437999014e-3;
    double lat = lat_deg * 3.14159265358979323846 / 180.0;
    double lon = lon_deg * 3.14159265358979323846 / 180.0;
    double sin_lat = sin(lat);
    double cos_lat = cos(lat);
    double N = a / sqrt(1.0 - e_sq * sin_lat * sin_lat);
    *x = (N + h_m) * cos_lat * cos(lon);
    *y = (N + h_m) * cos_lat * sin(lon);
    *z = ((1.0 - e_sq) * N + h_m) * sin_lat;
}

static double dist3d_local(double x1, double y1, double z1,
                           double x2, double y2, double z2) {
    double dx = x1 - x2;
    double dy = y1 - y2;
    double dz = z1 - z2;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

static double compute_fallback_bistatic_range_m(const TrackedTarget *t, int sdr_idx) {
    if (!t || !t->position_valid) return NAN;
    if (!isfinite(t->latitude) || !isfinite(t->longitude) || !isfinite(t->altitude)) return NAN;
    if (!isfinite(cfg.sdr_position.lat) || !isfinite(cfg.sdr_position.lon)) return NAN;

    int tx_idx = (sdr_idx >= 0 && sdr_idx < MAX_DEVICES && cfg.transmitters[sdr_idx].serial[0] != '\0')
                     ? sdr_idx
                     : 0;
    if (!isfinite(cfg.transmitters[tx_idx].lat) || !isfinite(cfg.transmitters[tx_idx].lon)) return NAN;

    double tx_x, tx_y, tx_z, rx_x, rx_y, rx_z, tg_x, tg_y, tg_z;
    lla_to_ecef_local(cfg.transmitters[tx_idx].lat, cfg.transmitters[tx_idx].lon,
                      cfg.transmitters[tx_idx].height, &tx_x, &tx_y, &tx_z);
    lla_to_ecef_local(cfg.sdr_position.lat, cfg.sdr_position.lon, cfg.sdr_position.height,
                      &rx_x, &rx_y, &rx_z);
    lla_to_ecef_local(t->latitude, t->longitude, t->altitude, &tg_x, &tg_y, &tg_z);

    double r_tx_tg = dist3d_local(tx_x, tx_y, tx_z, tg_x, tg_y, tg_z);
    double r_tg_rx = dist3d_local(tg_x, tg_y, tg_z, rx_x, rx_y, rx_z);
    double r_tx_rx = dist3d_local(tx_x, tx_y, tx_z, rx_x, rx_y, rx_z);
    double bistatic = r_tx_tg + r_tg_rx - r_tx_rx;
    printf("[JSON-EXTRA-DBG] compute_fallback_bistatic_range_m uid=%u tx=%d r_tx_tg=%.1f r_tg_rx=%.1f bist=%.1f\n",
           t->track_uid, tx_idx, r_tx_tg, r_tg_rx, bistatic);
    fflush(stdout);
    return (bistatic > 0.0) ? bistatic : (r_tx_tg + r_tg_rx);
}

void initialize_json_output(void) { InitializeCriticalSection(&buffer_cs); }
void cleanup_json_output(void)    { DeleteCriticalSection(&buffer_cs); }

const char* get_current_timestamp_str(void) {
    static char buf[32];
    SYSTEMTIME st;
    GetSystemTime(&st);
    snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ",
             st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);
    return buf;
}

static void send_json_to_clients(const char* json_str) {
    if (!json_str) return;
    size_t len = strlen(json_str);
    char *msg = (char*)malloc(len + 2);
    if (msg) {
        memcpy(msg, json_str, len);
        msg[len] = '\n';
        msg[len + 1] = '\0';
        broadcast_message(msg);
        free(msg);
    }
}

static void trigger_event_recording(void) {
    if (is_recording) return;
    EnterCriticalSection(&buffer_cs);
    if (!is_recording) {
        printf("[RECORDER] Event triggered! Starting to record post-event data.\n");
        is_recording = true;
        post_trigger_counter = POST_EVENT_FRAMES;
    }
    LeaveCriticalSection(&buffer_cs);
}

unsigned __stdcall recorder_thread(void* arg) {
    UNREFERENCED_PARAMETER(arg);
    while (running) {
        DWORD waitResult = WaitForSingleObject(hRecorderEvent, 1000);
        if (!running) break;
        if (waitResult != WAIT_OBJECT_0) continue;

        EnterCriticalSection(&buffer_cs);
        cJSON *arr = cJSON_CreateArray();
        if (!arr) { LeaveCriticalSection(&buffer_cs); continue; }
        int start = (buffer_index + 1) % EVENT_BUFFER_SIZE;
        for (int i = 0; i < EVENT_BUFFER_SIZE; i++) {
            int idx = (start + i) % EVENT_BUFFER_SIZE;
            if (strlen(event_buffer[idx]) > 0) {
                cJSON* f = cJSON_Parse(event_buffer[idx]);
                if (f) cJSON_AddItemToArray(arr, f);
            }
        }
        char *s = cJSON_PrintUnformatted(arr);
        cJSON_Delete(arr);
        LeaveCriticalSection(&buffer_cs);
        if (s) { send_to_recorder(s); free(s); }
    }
    return 0;
}

void buffer_and_check_triggers(float rd_matrix_in[LAGS][DOPPLERS],
                               double* azimuth_spectrum,
                               double* elevation_spectrum,
                               TrackedTarget* targets_in,
                               int target_count_in,
                               SignalMetrics* metrics_in,
                               float estimated_azimuth) {
    static DWORD last_process_time = 0;
    DWORD now = GetTickCount();
    DWORD min_interval_ms = (cfg.block_interval_ms > VISUALIZER_EMIT_INTERVAL_MS)
                              ? (DWORD)cfg.block_interval_ms
                              : (DWORD)VISUALIZER_EMIT_INTERVAL_MS;
    if (last_process_time != 0 && (now - last_process_time < min_interval_ms)) return;
    last_process_time = now;

    bool is_sim = use_simulated_data || (cfg.sample_rate == 1500000);

    float   (*mode0_rd)[DOPPLERS]   = rd_matrix_in;
    double   *mode0_az_spectrum     = azimuth_spectrum;
    double   *mode0_el_spectrum     = elevation_spectrum;
    TrackedTarget *mode0_targets    = targets_in;
    int      mode0_count            = target_count_in;
    SignalMetrics *mode0_metrics    = metrics_in;
    float    mode0_az               = estimated_azimuth;

    static TrackedTarget mode0_raw_targets[MAX_TARGETS];
    int mode0_raw_count = 0;

    if (g_mode_choice == 0) {
        EnterCriticalSection(&cs);
        int ready = 1;
        for (int i = 0; i < MAX_DEVICES * 2; i++) if (!seen[i]) { ready = 0; break; }
        if (!ready) { LeaveCriticalSection(&cs); return; }
        validate_iq_block();
        if (!data_is_valid) {
            for (int i = 0; i < MAX_DEVICES * 2; i++) seen[i] = 0;
            LeaveCriticalSection(&cs);
            return;
        }
        LeaveCriticalSection(&cs);

        static float local_rd[LAGS][DOPPLERS];
        calculate_range_doppler_map(0, local_rd);

        index_t peaks[MAX_TARGETS][2];
        int peak_count = 0;
        detect_targets_2d_cfar(local_rd, peaks, &peak_count);

        double effective_sr_local = is_sim ? (double)cfg.sample_rate
                                           : ((double)cfg.sample_rate / (double)DECIMATION_FACTOR);
        double dop_res_local = effective_sr_local / (double)DOPPLERS;
        int dop_center_local = DOPPLERS / 2;

        memset(mode0_raw_targets, 0, sizeof(mode0_raw_targets));
        mode0_raw_count = 0;
        for (int i = 0; i < peak_count && i < MAX_TARGETS; i++) {
            int rb = (int)peaks[i][0];
            int db = (int)peaks[i][1];
            if (rb < 0 || rb >= LAGS) continue;

            TrackedTarget *t = &mode0_raw_targets[mode0_raw_count];
            memset(t, 0, sizeof(*t));
            t->id           = mode0_raw_count;
            t->detecting_sdr = 0;
            t->range_bin    = rb;
            t->doppler_bin  = db;
            t->doppler_hz   = ((double)db - dop_center_local) * dop_res_local;
            t->bistatic_range_m = (double)rb * cfg.c / effective_sr_local;
            t->velocity     = NAN;
            t->radial_velocity_mps = NAN;
            t->ukf_speed_mps = NAN;
            t->peak_snr_db  = NAN;
            t->confidence   = local_rd[rb][db];
            t->position_valid = false;
            t->latitude     = NAN;
            t->longitude    = NAN;
            t->altitude     = NAN;
            t->azimuth      = NAN;
            t->elevation    = NAN;
            t->ellipse_residual_m = NAN;
            t->track_uid    = 0;
            mode0_raw_count++;
        }

        mode0_rd            = local_rd;
        mode0_az_spectrum   = NULL;
        mode0_el_spectrum   = NULL;
        mode0_targets       = mode0_raw_targets;
        mode0_count         = mode0_raw_count;
        mode0_metrics       = signal_metrics;
        mode0_az            = NAN;
    }

    rd_matrix_in       = mode0_rd;
    azimuth_spectrum   = mode0_az_spectrum;
    elevation_spectrum = mode0_el_spectrum;
    targets_in         = mode0_targets;
    target_count_in    = mode0_count;
    metrics_in         = mode0_metrics;
    estimated_azimuth  = mode0_az;

    if (!rd_matrix_in || !metrics_in) return;
    printf("[JSON-EMIT-DBG] enter mode=%d targets_in=%d rd_ptr=%p metrics_ptr=%p\n",
           g_mode_choice, target_count_in, (void*)rd_matrix_in, (void*)metrics_in);
    fflush(stdout);

    cJSON *root = cJSON_CreateObject();
    if (!root) return;
    cJSON_AddStringToObject(root, "timestamp", get_current_timestamp_str());
    cJSON_AddStringToObject(root, "json_emit_time", get_current_timestamp_str());
    cJSON_AddNumberToObject(root, "mode", (double)g_mode_choice);
    add_field_if_finite(root, "estimated_azimuth", estimated_azimuth);

    int lag_step = (AMB_DOWNSAMPLE_LAG_STEP > 1) ? AMB_DOWNSAMPLE_LAG_STEP : 1;
    int dop_step = (AMB_DOWNSAMPLE_DOP_STEP > 1) ? AMB_DOWNSAMPLE_DOP_STEP : 1;
    int ds_dop_len = (DOPPLERS + dop_step - 1) / dop_step;
    static float ds_row[DOPPLERS];

    cJSON *amb_map = cJSON_CreateArray();
    for (int i = 0; i < LAGS; i += lag_step) {
        int i_end = i + lag_step;
        if (i_end > LAGS) i_end = LAGS;

        int out_c = 0;
        for (int j = 0; j < DOPPLERS && out_c < ds_dop_len; j += dop_step) {
            int j_end = j + dop_step;
            if (j_end > DOPPLERS) j_end = DOPPLERS;

            float max_val = 0.0f;
            for (int r = i; r < i_end; r++) {
                for (int c = j; c < j_end; c++) {
                    if (rd_matrix_in[r][c] > max_val) {
                        max_val = rd_matrix_in[r][c];
                    }
                }
            }
            ds_row[out_c++] = max_val;
        }
        cJSON_AddItemToArray(amb_map, cJSON_CreateFloatArray(ds_row, out_c));
    }
    cJSON_AddItemToObject(root, "ambiguity_matrix", amb_map);

    cJSON_AddItemToObject(root, "azimuth_spectrum",
        azimuth_spectrum ? cJSON_CreateDoubleArray(azimuth_spectrum, 360) : cJSON_CreateArray());
    cJSON_AddItemToObject(root, "elevation_spectrum",
        elevation_spectrum ? cJSON_CreateDoubleArray(elevation_spectrum, 90) : cJSON_CreateArray());

    cJSON* metrics_arr = cJSON_CreateArray();
    for (int i = 0; i < MAX_DEVICES * 2; i++) {
        cJSON* m = cJSON_CreateObject();
        cJSON_AddNumberToObject(m, "signal_strength", metrics_in[i].signal_strength);
        cJSON_AddNumberToObject(m, "snr", metrics_in[i].snr);
        if (metrics_in[i].spectrum)
            cJSON_AddItemToObject(m, "spectrum",
                cJSON_CreateFloatArray(metrics_in[i].spectrum, SPECTRUM_SIZE));
        cJSON_AddItemToArray(metrics_arr, m);
    }
    cJSON_AddItemToObject(root, "signal_metrics", metrics_arr);

    cJSON* top = cJSON_CreateArray();
    cJSON* top_3d = cJSON_CreateArray();
    cJSON* top_2d = cJSON_CreateArray();
    cJSON* sdr_arrays[MAX_DEVICES];
    for (int i = 0; i < MAX_DEVICES; i++) sdr_arrays[i] = cJSON_CreateArray();

    bool event_detected = false;
    int emitted_targets = 0;
    int emitted_3d = 0;
    int emitted_2d = 0;

    if (targets_in && target_count_in > 0) {
        for (int i = 0; i < target_count_in; i++) {
            if (targets_in[i].range_bin < 0) continue;

            int sdr_idx = targets_in[i].detecting_sdr;
            if (sdr_idx < 0 || sdr_idx >= MAX_DEVICES) sdr_idx = 0;
            int dim_mode = (g_mode_choice == 0) ? 2 : modules2d_get_tracked_dimension_mode(i);
            const char *dim_str = (dim_mode == 2) ? "2D" : "3D";

            cJSON* t = cJSON_CreateObject();
            cJSON_AddNumberToObject(t, "id", targets_in[i].id);
            cJSON_AddNumberToObject(t, "sdr_index", sdr_idx);
            cJSON_AddNumberToObject(t, "detecting_sdr", sdr_idx);
            cJSON_AddNumberToObject(t, "dimension_mode", (double)dim_mode);
            cJSON_AddStringToObject(t, "target_dim", dim_str);
            cJSON_AddNumberToObject(t, "range_bin", targets_in[i].range_bin);
            double bistatic_m = targets_in[i].bistatic_range_m;
            if ((!isfinite(bistatic_m) || bistatic_m <= 0.0) && targets_in[i].position_valid) {
                bistatic_m = compute_fallback_bistatic_range_m(&targets_in[i], sdr_idx);
            }
            add_field_if_finite(t, "bistatic_range_m",    bistatic_m);
            add_field_if_finite(t, "doppler_hz",          targets_in[i].doppler_hz);
            cJSON_AddNumberToObject(t, "doppler_bin", targets_in[i].doppler_bin);
            add_field_if_finite(t, "velocity",            targets_in[i].velocity);
            add_field_if_finite(t, "radial_velocity_mps", targets_in[i].radial_velocity_mps);
            add_field_if_finite(t, "ukf_speed_mps",       targets_in[i].ukf_speed_mps);
            add_field_if_finite(t, "peak_snr_db",         targets_in[i].peak_snr_db);
            add_field_if_finite(t, "confidence",          targets_in[i].confidence);
            /* The bridge uses matched_callsign to associate radar targets with
             * ADS-B truth. If the target object does not carry it, the bridge
             * will always report "No Match" even when a real ADS-B aircraft is
             * co-located. We emit it explicitly so the bridge's association
             * logic can use it when present. */
            {                
                const char *callsign_str = (targets_in[i].matched_callsign[0] != '\0')
                                       ? targets_in[i].matched_callsign
                                       : "No Match";
                cJSON_AddStringToObject(t, "matched_callsign", callsign_str);
                printf("[JSON-MATCH-DBG] uid=%u matched_callsign='%s'\n",
                       targets_in[i].track_uid, callsign_str);
                fflush(stdout);
            }

            if (targets_in[i].position_valid) {
                add_field_if_finite(t, "latitude",  targets_in[i].latitude);
                add_field_if_finite(t, "longitude", targets_in[i].longitude);
                add_field_if_finite(t, "altitude",  targets_in[i].altitude);
                add_field_if_finite(t, "azimuth",   targets_in[i].azimuth);
                add_field_if_finite(t, "elevation", targets_in[i].elevation);
                add_field_if_finite(t, "ellipse_residual_m", targets_in[i].ellipse_residual_m);
                add_field_if_finite(t, "yagi_azimuth_deg",   targets_in[i].yagi_azimuth_deg);
                cJSON_AddBoolToObject(t, "position_valid", 1);
            } else {
                cJSON_AddBoolToObject(t, "position_valid", 0);
                cJSON_AddStringToObject(t, "position_note",
                    "Position not computed: MUSIC azimuth unreliable");
            }

            printf("[JSON-EXTRA-DBG] emit idx=%d id=%d uid=%u dim=%s sdr=%d pos_valid=%d bist_m=%.1f vel=%.2f\n",
                   i, targets_in[i].id, targets_in[i].track_uid, dim_str, sdr_idx,
                   targets_in[i].position_valid ? 1 : 0, bistatic_m, targets_in[i].velocity);
            fflush(stdout);

            cJSON_AddItemToArray(top, cJSON_Duplicate(t, 1));
            if (dim_mode == 2) {
                cJSON_AddItemToArray(top_2d, cJSON_Duplicate(t, 1));
                emitted_2d++;
            } else {
                cJSON_AddItemToArray(top_3d, cJSON_Duplicate(t, 1));
                emitted_3d++;
            }
            cJSON_AddItemToArray(sdr_arrays[sdr_idx], t);
            emitted_targets++;

            if (isfinite(targets_in[i].velocity) && targets_in[i].velocity * 3.6 > cfg.min_velocity_kph) {
                event_detected = true;
            }
        }
    }
    cJSON_AddItemToObject(root, "targets", top);
    cJSON_AddItemToObject(root, "targets_3d", top_3d);
    cJSON_AddItemToObject(root, "targets_2d", top_2d);
    for (int i = 0; i < MAX_DEVICES; i++) {
        char key[10];
        snprintf(key, sizeof(key), "sdr%d", i + 1);
        cJSON_AddItemToObject(root, key, sdr_arrays[i]);
    }

    TrackedTarget one_sdr_copy[MAX_TARGETS];
    int one_sdr_cnt = get_one_sdr_validation_observations(one_sdr_copy, MAX_TARGETS);
    cJSON* one_sdr_arr = cJSON_CreateArray();
    for (int i = 0; i < one_sdr_cnt; i++) {
        int s_idx = one_sdr_copy[i].detecting_sdr;
        if (s_idx < 0 || s_idx >= MAX_DEVICES) s_idx = 0;
        double freq_mhz = cfg.transmitters[s_idx].freq_hz / 1e6;

        cJSON* o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "id", one_sdr_copy[i].id);
        cJSON_AddNumberToObject(o, "sdr_index", s_idx);
        cJSON_AddNumberToObject(o, "detecting_sdr", s_idx);
        cJSON_AddStringToObject(o, "target_dim", "1SDR");
        cJSON_AddNumberToObject(o, "dimension_mode", 1.0);
        add_field_if_finite(o, "tx_freq_mhz", freq_mhz);
        cJSON_AddNumberToObject(o, "range_bin", one_sdr_copy[i].range_bin);
        cJSON_AddNumberToObject(o, "doppler_bin", one_sdr_copy[i].doppler_bin);
        add_field_if_finite(o, "doppler_hz", one_sdr_copy[i].doppler_hz);
        add_field_if_finite(o, "excess_range_m", one_sdr_copy[i].range);
        add_field_if_finite(o, "bistatic_range_m", one_sdr_copy[i].bistatic_range_m);
        add_field_if_finite(o, "velocity", one_sdr_copy[i].velocity);
        add_field_if_finite(o, "radial_velocity_mps", one_sdr_copy[i].radial_velocity_mps);
        add_field_if_finite(o, "peak_snr_db", one_sdr_copy[i].peak_snr_db);
        add_field_if_finite(o, "confidence", one_sdr_copy[i].confidence);
        add_field_if_finite(o, "azimuth", one_sdr_copy[i].azimuth);
        add_field_if_finite(o, "elevation", one_sdr_copy[i].elevation);
        add_field_if_finite(o, "yagi_azimuth_deg", one_sdr_copy[i].yagi_azimuth_deg);
        cJSON_AddBoolToObject(o, "position_valid", 0);
        cJSON_AddStringToObject(o, "matched_callsign", "No Match");
        cJSON_AddItemToArray(one_sdr_arr, o);

        printf("[JSON-1SDR-EMIT-DBG] idx=%d sdr=%d freq_MHz=%.1f r_bin=%d d_bin=%d d_hz=%.2f bist_m=%.1f vel=%.2f snr_db=%.1f\n",
               i, s_idx, freq_mhz, one_sdr_copy[i].range_bin, one_sdr_copy[i].doppler_bin,
               one_sdr_copy[i].doppler_hz, one_sdr_copy[i].bistatic_range_m,
               one_sdr_copy[i].velocity, one_sdr_copy[i].peak_snr_db);
        fflush(stdout);
    }
    cJSON_AddItemToObject(root, "one_sdr_observations", one_sdr_arr);

    char* s = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);

    if (s) {
        send_json_to_clients(s);
        EnterCriticalSection(&buffer_cs);
        strncpy(event_buffer[buffer_index], s, MAX_JSON_FRAME_SIZE - 1);
        event_buffer[buffer_index][MAX_JSON_FRAME_SIZE - 1] = '\0';
        buffer_index = (buffer_index + 1) % EVENT_BUFFER_SIZE;
        if (event_detected) trigger_event_recording();
        if (is_recording) {
            post_trigger_counter--;
            if (post_trigger_counter <= 0) {
                is_recording = false;
                printf("[RECORDER] Post-event recording complete.\n");
                SetEvent(hRecorderEvent);
            }
        }
        LeaveCriticalSection(&buffer_cs);
        printf("[JSON-DBG] mode=%d, emitted_targets=%d (3D=%d, 2D=%d), az=%.1f, event_trigger=%d\n",
               g_mode_choice, emitted_targets, emitted_3d, emitted_2d, estimated_azimuth, event_detected ? 1 : 0);
        printf("[JSON-EMIT-DBG] exit mode=%d emitted=%d (3D=%d,2D=%d) event=%d\n",
               g_mode_choice, emitted_targets, emitted_3d, emitted_2d, event_detected ? 1 : 0);
        fflush(stdout);   
        free(s);
    }
}