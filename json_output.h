#ifndef JSON_OUTPUT_H
#define JSON_OUTPUT_H

#include "globals.h"
const char* get_current_timestamp_str(void);
// Initializes the JSON output system (e.g., critical sections)
void initialize_json_output(void);

// Cleans up resources used by the JSON output system
void cleanup_json_output(void);

// The main unified function to build and send the JSON packet
void buffer_and_check_triggers(
    float rd_matrix[LAGS][DOPPLERS],
    double* azimuth_spectrum,
    double* elevation_spectrum,
    TrackedTarget* targets,
    int target_count,
    SignalMetrics* metrics,
    float estimated_azimuth
);

// Additional 1-SDR validation observations buffer (kept parallel without altering existing target arrays)
void set_one_sdr_validation_observations(const TrackedTarget* obs, int obs_count);
int get_one_sdr_validation_observations(TrackedTarget* out_obs, int max_obs);

// The thread function for handling event recording data dumps
unsigned __stdcall recorder_thread(void* arg);

#endif // JSON_OUTPUT_H