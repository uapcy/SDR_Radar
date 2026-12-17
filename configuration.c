// configuration.c - Complete JSON Configuration Loader (Zero Hardcoding)
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <cJSON.h>
#include "globals.h"
#include "configuration.h"
#include "music_calibration.h"

#define CONFIG_DBG_PRINT(fmt, ...) do { \
    printf("[CONFIG-DBG] " fmt "\n", ##__VA_ARGS__); \
    fflush(stdout); \
} while (0)

#define CONFIG_EXTRA_DBG_PRINT(fmt, ...) do { \
    printf("[CONFIG-EXTRA-DBG] " fmt "\n", ##__VA_ARGS__); \
    fflush(stdout); \
} while (0)

static bool get_double_strict(cJSON *obj, const char *key, double *out, const char *ctx) {
    cJSON *item = cJSON_GetObjectItem(obj, key);
    if (!cJSON_IsNumber(item)) {
        printf("[CONFIG-ERR] Missing or invalid numeric field '%s' in %s\n", key, ctx);
        fflush(stdout);
        return false;
    }
    *out = item->valuedouble;
    CONFIG_EXTRA_DBG_PRINT("Loaded double %s.%s = %.6f", ctx, key, *out);
    return true;
}

static bool get_int_strict(cJSON *obj, const char *key, int *out, const char *ctx) {
    cJSON *item = cJSON_GetObjectItem(obj, key);
    if (!cJSON_IsNumber(item)) {
        printf("[CONFIG-ERR] Missing or invalid integer field '%s' in %s\n", key, ctx);
        fflush(stdout);
        return false;
    }
    *out = item->valueint;
    CONFIG_EXTRA_DBG_PRINT("Loaded int %s.%s = %d", ctx, key, *out);
    return true;
}

static bool get_bool_strict(cJSON *obj, const char *key, bool *out, const char *ctx) {
    cJSON *item = cJSON_GetObjectItem(obj, key);
    if (!cJSON_IsBool(item)) {
        printf("[CONFIG-ERR] Missing or invalid boolean field '%s' in %s\n", key, ctx);
        fflush(stdout);
        return false;
    }
    *out = cJSON_IsTrue(item);
    CONFIG_EXTRA_DBG_PRINT("Loaded bool %s.%s = %d", ctx, key, *out ? 1 : 0);
    return true;
}

static bool get_string_strict(cJSON *obj, const char *key, char *out, size_t max_len, const char *ctx) {
    cJSON *item = cJSON_GetObjectItem(obj, key);
    if (!cJSON_IsString(item) || !item->valuestring || item->valuestring[0] == '\0') {
        printf("[CONFIG-ERR] Missing or invalid string field '%s' in %s\n", key, ctx);
        fflush(stdout);
        return false;
    }
    strncpy(out, item->valuestring, max_len - 1);
    out[max_len - 1] = '\0';
    CONFIG_EXTRA_DBG_PRINT("Loaded string %s.%s = '%s'", ctx, key, out);
    return true;
}

bool load_config(const char *filename) {
    CONFIG_DBG_PRINT("load_config called with filename='%s'", filename ? filename : "(null)");
    if (!filename) return false;

    FILE *f = fopen(filename, "rb");
    if (!f) {
        printf("[CONFIG-ERR] Failed to open '%s'\n", filename);
        fflush(stdout);
        return false;
    }

    fseek(f, 0, SEEK_END);
    long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    CONFIG_EXTRA_DBG_PRINT("File '%s' size=%ld bytes", filename, len);

    if (len <= 0 || len > 2097152) {
        printf("[CONFIG-ERR] Invalid file size %ld for '%s'\n", len, filename);
        fflush(stdout);
        fclose(f);
        return false;
    }

    char *buf = (char *)malloc((size_t)len + 1);
    if (!buf) {
        fclose(f);
        return false;
    }
    size_t nread = fread(buf, 1, (size_t)len, f);
    fclose(f);
    buf[nread] = '\0';

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) {
        printf("[CONFIG-ERR] JSON syntax error in '%s'\n", filename);
        fflush(stdout);
        return false;
    }

    memset(&cfg, 0, sizeof(Config));
    bool ok = true;

    /* 1. Receiver / SDR Position */
    cJSON *j_rx = cJSON_GetObjectItem(root, "sdr_position");
    if (!cJSON_IsObject(j_rx)) {
        printf("[CONFIG-ERR] Missing 'sdr_position' object\n");
        ok = false;
    } else {
        ok &= get_double_strict(j_rx, "lat", &cfg.sdr_position.lat, "sdr_position");
        ok &= get_double_strict(j_rx, "lon", &cfg.sdr_position.lon, "sdr_position");
        ok &= get_double_strict(j_rx, "height", &cfg.sdr_position.height, "sdr_position");
    }

    /* 2. Antenna / Yagi Geometry */
    ok &= get_double_strict(root, "yagi_azimuth_deg", &cfg.yagi_azimuth_deg, "root");
    ok &= get_double_strict(root, "yagi_beamwidth_deg", &cfg.yagi_beamwidth_deg, "root");
    ok &= get_double_strict(root, "pole_separation_m", &cfg.pole_separation_m, "root");
    ok &= get_double_strict(root, "pole2_bearing_deg", &cfg.pole2_bearing_deg, "root");
    ok &= get_double_strict(root, "roof_height_m", &cfg.roof_height_m, "root");

    /* 3. Transmitters */
    cJSON *j_tx_arr = cJSON_GetObjectItem(root, "transmitters");
    if (!cJSON_IsArray(j_tx_arr) || cJSON_GetArraySize(j_tx_arr) < MAX_DEVICES) {
        printf("[CONFIG-ERR] 'transmitters' array must contain at least %d entries\n", MAX_DEVICES);
        ok = false;
    } else {
        for (int i = 0; i < MAX_DEVICES; i++) {
            cJSON *j_tx = cJSON_GetArrayItem(j_tx_arr, i);
            char ctx[32];
            snprintf(ctx, sizeof(ctx), "transmitters[%d]", i);
            if (!cJSON_IsObject(j_tx)) {
                ok = false;
                break;
            }
            ok &= get_string_strict(j_tx, "serial", cfg.transmitters[i].serial, sizeof(cfg.transmitters[i].serial), ctx);

            double freq_mhz = 0.0;
            if (get_double_strict(j_tx, "freq_mhz", &freq_mhz, ctx)) {
                cfg.transmitters[i].freq_hz = freq_mhz * 1e6;
                CONFIG_EXTRA_DBG_PRINT("%s freq_hz = %.1f Hz", ctx, cfg.transmitters[i].freq_hz);
            } else {
                ok = false;
            }

            ok &= get_double_strict(j_tx, "lat", &cfg.transmitters[i].lat, ctx);
            ok &= get_double_strict(j_tx, "lon", &cfg.transmitters[i].lon, ctx);
            ok &= get_double_strict(j_tx, "height", &cfg.transmitters[i].height, ctx);
            ok &= get_double_strict(j_tx, "pointing_azimuth_deg", &cfg.transmitters[i].pointing_azimuth_deg, ctx);
            ok &= get_double_strict(j_tx, "range_bias_m", &cfg.transmitters[i].range_bias_m, ctx);
            ok &= get_int_strict(j_tx, "grdb", &cfg.transmitters[i].grdb, ctx);
            ok &= get_int_strict(j_tx, "lna_state", &cfg.transmitters[i].lna_state, ctx);
        }
    }

    /* 4. Target Output */
    cJSON *j_to = cJSON_GetObjectItem(root, "target_output");
    if (!cJSON_IsObject(j_to)) {
        printf("[CONFIG-ERR] Missing 'target_output' object\n");
        ok = false;
    } else {
        ok &= get_bool_strict(j_to, "include_velocity", &cfg.target_output.include_velocity, "target_output");
        ok &= get_bool_strict(j_to, "include_angle", &cfg.target_output.include_angle, "target_output");
        ok &= get_bool_strict(j_to, "include_altitude", &cfg.target_output.include_altitude, "target_output");
        ok &= get_bool_strict(j_to, "include_timestamp", &cfg.target_output.include_timestamp, "target_output");
        ok &= get_bool_strict(j_to, "report_unrealistic_objects", &cfg.target_output.report_unrealistic_objects, "target_output");
        ok &= get_int_strict(j_to, "max_targets_per_device", &cfg.target_output.max_targets_per_device, "target_output");
    }

    /* 5. RF, CFAR & Processing Parameters */
    ok &= get_int_strict(root, "sample_rate", &cfg.sample_rate, "root");
    ok &= get_int_strict(root, "block_interval_ms", &cfg.block_interval_ms, "root");
    ok &= get_int_strict(root, "buffer_size", &cfg.buffer_size, "root");
    ok &= get_double_strict(root, "c", &cfg.c, "root");
    ok &= get_int_strict(root, "cfar_guard_cells", &cfg.cfar_guard_cells, "root");
    ok &= get_int_strict(root, "cfar_training_cells", &cfg.cfar_training_cells, "root");
    ok &= get_double_strict(root, "cfar_threshold_db", &cfg.cfar_threshold_db, "root");

    /* 6. Antenna Array */
    cJSON *j_aa = cJSON_GetObjectItem(root, "antenna_array");
    if (!cJSON_IsObject(j_aa)) {
        printf("[CONFIG-ERR] Missing 'antenna_array' object\n");
        ok = false;
    } else {
        ok &= get_int_strict(j_aa, "num_antennas", &cfg.antenna_array.num_antennas, "antenna_array");
        ok &= get_double_strict(j_aa, "wavelength", &cfg.antenna_array.wavelength, "antenna_array");

        cJSON *j_pos = cJSON_GetObjectItem(j_aa, "positions");
        if (!cJSON_IsArray(j_pos) || cJSON_GetArraySize(j_pos) < cfg.antenna_array.num_antennas) {
            printf("[CONFIG-ERR] 'antenna_array.positions' array missing or too short\n");
            ok = false;
        } else {
            for (int m = 0; m < cfg.antenna_array.num_antennas && m < MAX_DEVICES * 2; m++) {
                cJSON *pt = cJSON_GetArrayItem(j_pos, m);
                if (!cJSON_IsArray(pt) || cJSON_GetArraySize(pt) < 3) {
                    ok = false;
                    break;
                }
                for (int axis = 0; axis < 3; axis++) {
                    cJSON *val = cJSON_GetArrayItem(pt, axis);
                    if (!cJSON_IsNumber(val)) {
                        ok = false;
                        break;
                    }
                    cfg.antenna_array.positions[m][axis] = val->valuedouble;
                }
                CONFIG_EXTRA_DBG_PRINT("antenna_array.positions[%d] = [%.3f, %.3f, %.3f]",
                                       m,
                                       cfg.antenna_array.positions[m][0],
                                       cfg.antenna_array.positions[m][1],
                                       cfg.antenna_array.positions[m][2]);
            }
        }

        cJSON *j_paz = cJSON_GetObjectItem(j_aa, "pointing_azimuths_deg");
        if (!cJSON_IsArray(j_paz) || cJSON_GetArraySize(j_paz) < cfg.antenna_array.num_antennas) {
            printf("[CONFIG-ERR] 'antenna_array.pointing_azimuths_deg' array missing or too short\n");
            ok = false;
        } else {
            for (int m = 0; m < cfg.antenna_array.num_antennas && m < MAX_DEVICES * 2; m++) {
                cJSON *val = cJSON_GetArrayItem(j_paz, m);
                if (!cJSON_IsNumber(val)) {
                    ok = false;
                    break;
                }
                cfg.antenna_array.pointing_azimuths_deg[m] = val->valuedouble;
                CONFIG_EXTRA_DBG_PRINT("antenna_array.pointing_azimuths_deg[%d] = %.2f",
                                       m, cfg.antenna_array.pointing_azimuths_deg[m]);
            }
        }
    }

    /* 7. MUSIC & UKF */
    ok &= get_double_strict(root, "music_resolution_deg", &cfg.music_resolution_deg, "root");
    cJSON *j_mus_off = cJSON_GetObjectItem(root, "music_az_offset_deg");
    cfg.music_az_offset_deg = cJSON_IsNumber(j_mus_off) ? j_mus_off->valuedouble : 0.0;
    CONFIG_EXTRA_DBG_PRINT("root.music_az_offset_deg = %.3f", cfg.music_az_offset_deg);

    cJSON *j_q = cJSON_GetObjectItem(root, "ukf_process_noise");
    if (!cJSON_IsArray(j_q) || cJSON_GetArraySize(j_q) < 6) {
        printf("[CONFIG-ERR] 'ukf_process_noise' must be an array of 6 numbers\n");
        ok = false;
    } else {
        for (int i = 0; i < 6; i++) {
            cJSON *v = cJSON_GetArrayItem(j_q, i);
            if (!cJSON_IsNumber(v)) { ok = false; break; }
            cfg.ukf_process_noise[i] = v->valuedouble;
        }
        CONFIG_EXTRA_DBG_PRINT("ukf_process_noise = [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]",
                               cfg.ukf_process_noise[0], cfg.ukf_process_noise[1], cfg.ukf_process_noise[2],
                               cfg.ukf_process_noise[3], cfg.ukf_process_noise[4], cfg.ukf_process_noise[5]);
    }

    cJSON *j_r = cJSON_GetObjectItem(root, "ukf_measurement_noise");
    if (!cJSON_IsArray(j_r) || cJSON_GetArraySize(j_r) < 3) {
        printf("[CONFIG-ERR] 'ukf_measurement_noise' must be an array of 3 numbers\n");
        ok = false;
    } else {
        for (int i = 0; i < 3; i++) {
            cJSON *v = cJSON_GetArrayItem(j_r, i);
            if (!cJSON_IsNumber(v)) { ok = false; break; }
            cfg.ukf_measurement_noise[i] = v->valuedouble;
        }
        CONFIG_EXTRA_DBG_PRINT("ukf_measurement_noise = [%.6f, %.6f, %.4f]",
                               cfg.ukf_measurement_noise[0], cfg.ukf_measurement_noise[1], cfg.ukf_measurement_noise[2]);
    }

    /* 8. Tracking & Kinematic Limits */
    ok &= get_double_strict(root, "min_velocity_kph", &cfg.min_velocity_kph, "root");
    ok &= get_double_strict(root, "min_confidence", &cfg.min_confidence, "root");
    ok &= get_double_strict(root, "altitude_change_m", &cfg.altitude_change_m, "root");
    ok &= get_double_strict(root, "angle_threshold_deg", &cfg.angle_threshold_deg, "root");
    ok &= get_int_strict(root, "max_track_age_ms", &cfg.max_track_age_ms, "root");
    ok &= get_bool_strict(root, "use_music", &cfg.use_music, "root");
    ok &= get_double_strict(root, "doppler_notch_hz", &cfg.doppler_notch_hz, "root");
    ok &= get_double_strict(root, "max_speed_mps", &cfg.max_speed_mps, "root");
    ok &= get_double_strict(root, "altitude_min_m", &cfg.altitude_min_m, "root");
    ok &= get_double_strict(root, "altitude_max_m", &cfg.altitude_max_m, "root");

    /* 9. Validation Section */
    cJSON *j_val = cJSON_GetObjectItem(root, "validation");
    if (!cJSON_IsObject(j_val)) {
        printf("[CONFIG-ERR] Missing 'validation' object\n");
        ok = false;
    } else {
        ok &= get_double_strict(j_val, "adsb_api_centre_lat", &cfg.validation.adsb_api_centre_lat, "validation");
        ok &= get_double_strict(j_val, "adsb_api_centre_lon", &cfg.validation.adsb_api_centre_lon, "validation");
        ok &= get_int_strict(j_val, "adsb_api_radius_nm", &cfg.validation.adsb_api_radius_nm, "validation");
        ok &= get_double_strict(j_val, "bbox_lat_min", &cfg.validation.bbox_lat_min, "validation");
        ok &= get_double_strict(j_val, "bbox_lat_max", &cfg.validation.bbox_lat_max, "validation");
        ok &= get_double_strict(j_val, "bbox_lon_min", &cfg.validation.bbox_lon_min, "validation");
        ok &= get_double_strict(j_val, "bbox_lon_max", &cfg.validation.bbox_lon_max, "validation");
        ok &= get_double_strict(j_val, "time_window_s", &cfg.validation.time_window_s, "validation");
        ok &= get_double_strict(j_val, "range_outlier_m", &cfg.validation.range_outlier_m, "validation");
        ok &= get_double_strict(j_val, "min_range_m", &cfg.validation.min_range_m, "validation");
        ok &= get_double_strict(j_val, "min_abs_velocity_ms", &cfg.validation.min_abs_velocity_ms, "validation");
        ok &= get_double_strict(j_val, "ellipse_residual_max_m", &cfg.validation.ellipse_residual_max_m, "validation");

        cJSON *j_inc = cJSON_GetObjectItem(j_val, "include_sdr");
        if (!cJSON_IsArray(j_inc)) {
            printf("[CONFIG-ERR] 'validation.include_sdr' must be an array\n");
            ok = false;
        } else {
            int n_inc = cJSON_GetArraySize(j_inc);
            cfg.validation.include_sdr_count = n_inc;
            for (int i = 0; i < MAX_DEVICES; i++) {
                cfg.validation.include_sdr[i] = false;
            }
            for (int i = 0; i < n_inc; i++) {
                cJSON *item = cJSON_GetArrayItem(j_inc, i);
                if (cJSON_IsNumber(item)) {
                    int s_idx = item->valueint;
                    if (s_idx >= 0 && s_idx < MAX_DEVICES) {
                        cfg.validation.include_sdr[s_idx] = true;
                        CONFIG_EXTRA_DBG_PRINT("validation.include_sdr enables SDR %d", s_idx);
                    }
                }
            }
        }
    }

    cJSON_Delete(root);

    if (!ok) {
        printf("[CONFIG-FATAL] Configuration load failed due to missing or invalid fields in '%s'\n", filename);
        fflush(stdout);
        return false;
    }

    /* 10. Wire MUSIC calibration file if present */
    if (cfg.use_music) {
        if (load_music_calibration("music_calib.json") == 0) {
            CONFIG_DBG_PRINT("Wired music_calib.json inside load_config (avg_offset=%.2f deg)",
                             cfg.music_az_offset_deg);
        } else {
            CONFIG_DBG_PRINT("music_calib.json not loaded; keeping music_az_offset_deg=%.2f deg",
                             cfg.music_az_offset_deg);
        }
    }

    CONFIG_DBG_PRINT("Configuration loaded successfully from '%s'", filename);
    CONFIG_EXTRA_DBG_PRINT("Summary: rx=(%.6f,%.6f,%.1fm) fs=%dHz bw_yagi=%.1fdeg max_spd=%.1fm/s alt=[%.0f..%.0f]m music_off=%.2fdeg",
                           cfg.sdr_position.lat, cfg.sdr_position.lon, cfg.sdr_position.height,
                           cfg.sample_rate, cfg.yagi_beamwidth_deg, cfg.max_speed_mps,
                           cfg.altitude_min_m, cfg.altitude_max_m, cfg.music_az_offset_deg);
    return true;
}