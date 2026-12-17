#ifndef GLOBALS_H
#define GLOBALS_H

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include "sdrplay_api.h"
#include <gsl/gsl_complex.h>

#define MAX_DEVICES 3
#define MAX_SAMPLES 16384
#define SPECTRUM_SIZE 256
#define MAX_TARGETS 50
#define DECIMATION_FACTOR 4
#define LAGS 256
#define DOPPLERS 16384
#define DOPPLER_INTEGRATION_LEN 16384

#define CFAR_GUARD_CELLS 4
#define CFAR_TRAINING_CELLS 10
#define CFAR_THRESHOLD_DB 2.0

#define UKF_SIGMA_POINTS (2 * 6 + 1)
#define RANGE_BINS 1201
#define DOPPLER_BINS 16384

#define EVENT_BUFFER_SECONDS 40
#define DATA_RATE_HZ 10
#define EVENT_BUFFER_SIZE (EVENT_BUFFER_SECONDS * DATA_RATE_HZ)
#define MAX_JSON_FRAME_SIZE 200000
#define POST_EVENT_FRAMES (20 * DATA_RATE_HZ)

#define GLOBALS_DBG_PRINT(fmt, ...) do { \
    printf("[GLOBALS-DBG] " fmt "\n", ##__VA_ARGS__); \
    fflush(stdout); \
} while (0)

#define GLOBALS_EXTRA_DBG_PRINT(fmt, ...) do { \
    printf("[GLOBALS-EXTRA-DBG] " fmt "\n", ##__VA_ARGS__); \
    fflush(stdout); \
} while (0)

typedef size_t index_t;

typedef struct {
    int num_antennas;
    double wavelength;
    double positions[MAX_DEVICES * 2][3];
    double pointing_azimuths_deg[MAX_DEVICES * 2];
} AntennaArray;

typedef struct {
    float signal_strength;
    float snr;
    float *spectrum;
    float phase_stability;
    float avg_power;
    float peak_power;
    float noise_floor;
} SignalMetrics;

typedef struct {
    double lat, lon, height;
} Position;

typedef struct {
    char serial[64];
    double freq_hz;
    double lat, lon, height;
    double pointing_azimuth_deg;
    double range_bias_m;
    int grdb;
    int lna_state;
} Transmitter;

typedef struct {
    bool include_velocity;
    bool include_angle;
    bool include_altitude;
    bool include_timestamp;
    bool report_unrealistic_objects;
    int max_targets_per_device;
} TargetOutput;

typedef struct {
    double adsb_api_centre_lat;
    double adsb_api_centre_lon;
    int    adsb_api_radius_nm;
    double bbox_lat_min, bbox_lat_max, bbox_lon_min, bbox_lon_max;
    double time_window_s;
    double range_outlier_m;
    double min_range_m;
    double min_abs_velocity_ms;
    double ellipse_residual_max_m;
    int    include_sdr_count;
    bool   include_sdr[MAX_DEVICES];
} ValidationConfig;

typedef struct {
    Position sdr_position;
    double   yagi_azimuth_deg;
    double   yagi_beamwidth_deg;
    double   pole_separation_m;
    double   pole2_bearing_deg;
    double   roof_height_m;

    Transmitter transmitters[MAX_DEVICES];
    TargetOutput target_output;
    int sample_rate;
    int block_interval_ms;
    int buffer_size;
    double c;
    int cfar_guard_cells;
    int cfar_training_cells;
    double cfar_threshold_db;
    AntennaArray antenna_array;
    double music_resolution_deg;
    double music_az_offset_deg;
    double ukf_process_noise[6];
    double ukf_measurement_noise[3];
    double min_velocity_kph;
    double min_confidence;
    double altitude_change_m;
    double angle_threshold_deg;
    int max_track_age_ms;
    bool use_music;
    double doppler_notch_hz;
    double max_speed_mps;
    double altitude_min_m;
    double altitude_max_m;
    ValidationConfig validation;
} Config;

typedef struct {
    double latitude, longitude, altitude, velocity, confidence;
    double azimuth;
    DWORD last_time_ms;
} TargetPosition;

typedef struct {
    int deviceIndex;
    sdrplay_api_DeviceT dev;
    sdrplay_api_DeviceParamsT *params;
    sdrplay_api_CallbackFnsT cbFns;
} DeviceContext;

typedef struct UKF_t {
    double x[6], P[6][6], Q[6][6], R[3][3];
    double weights_mean[UKF_SIGMA_POINTS], weights_cov[UKF_SIGMA_POINTS];
    int id; bool active; DWORD last_update;
    double prev_azimuth;
    double prev_altitude;
    double confidence;
    unsigned int track_uid;
    int dimension_mode;
} UKF;

typedef struct TrackedTarget_t {
    int id;
    double range, velocity, azimuth, elevation, altitude, confidence;
    DWORD last_update;
    double latitude, longitude;
    int range_bin;

    char matched_callsign[16]; 

    unsigned int track_uid;
    double bistatic_range_m;
    double yagi_azimuth_deg;
    double ellipse_residual_m;
    int    detecting_sdr;

    double radial_velocity_mps;
    double ukf_speed_mps;

    /* NEW: honesty flags and raw measurements */
    bool   position_valid;      /* true only when MUSIC azimuth is trustworthy */
    double doppler_hz;          /* raw Doppler shift (Hz), always valid */
    int    doppler_bin;         /* raw Doppler bin, always valid */
    double peak_snr_db;         /* CFAR peak SNR in dB above estimated noise floor */
} TrackedTarget;

extern volatile bool running;
extern bool use_simulated_data;
extern volatile bool start_streaming;
extern bool first_reading_done;
extern bool data_is_valid;
extern DWORD last_snapshot_time;
extern Config cfg;
extern CRITICAL_SECTION cs;

extern short xi_all[MAX_DEVICES * 2][MAX_SAMPLES];
extern short xq_all[MAX_DEVICES * 2][MAX_SAMPLES];
extern int seen[MAX_DEVICES * 2];

extern SignalMetrics signal_metrics[MAX_DEVICES * 2];
extern float ambiguity_matrix_global[LAGS][DOPPLERS];
extern int sdr_started[MAX_DEVICES];

extern TargetPosition sdr_targets[MAX_DEVICES][MAX_TARGETS];
extern int sdr_target_counts[MAX_DEVICES];

extern int g_mode_choice;
extern volatile long g_processing_counter;
extern HANDLE hDataReadyEvent, hProcessingDoneEvent, hRecorderEvent;
extern double steering_vectors[360][90][MAX_DEVICES * 2][2];

extern char event_buffer[EVENT_BUFFER_SIZE][MAX_JSON_FRAME_SIZE];
extern int buffer_index;
extern volatile bool is_recording;
extern int post_trigger_counter;

extern unsigned int next_track_uid;

void initialize_globals(void);
void cleanup_globals(void);

#endif // GLOBALS_H