#include "globals.h"
#include <string.h>
#include <stdlib.h>

volatile bool running = true;
bool use_simulated_data = false;
volatile bool start_streaming = false;
bool first_reading_done = false;
bool data_is_valid = false;
DWORD last_snapshot_time = 0;
Config cfg;
CRITICAL_SECTION cs;

short xi_all[MAX_DEVICES * 2][MAX_SAMPLES] = {0};
short xq_all[MAX_DEVICES * 2][MAX_SAMPLES] = {0};
int seen[MAX_DEVICES * 2] = {0};

SignalMetrics signal_metrics[MAX_DEVICES * 2] = {0};
float ambiguity_matrix_global[LAGS][DOPPLERS] = {0};
int sdr_started[MAX_DEVICES] = {0};

TargetPosition sdr_targets[MAX_DEVICES][MAX_TARGETS] = {0};
int sdr_target_counts[MAX_DEVICES] = {0};

int g_mode_choice = 0;
volatile long g_processing_counter = 0;
HANDLE hDataReadyEvent = NULL;
HANDLE hProcessingDoneEvent = NULL;
HANDLE hRecorderEvent = NULL; 
double steering_vectors[360][90][MAX_DEVICES * 2][2] = {0};

char event_buffer[EVENT_BUFFER_SIZE][MAX_JSON_FRAME_SIZE];
int buffer_index = 0;
volatile bool is_recording = false;
int post_trigger_counter = 0;

void initialize_globals(void) {
    InitializeCriticalSection(&cs);
    memset(&cfg, 0, sizeof(cfg));

    hDataReadyEvent = CreateEvent(NULL, TRUE, FALSE, "DataReadyEvent");
    hProcessingDoneEvent = CreateEvent(NULL, TRUE, FALSE, "ProcessingDoneEvent");
    hRecorderEvent = CreateEvent(NULL, FALSE, FALSE, "RecorderEvent");

    memset(signal_metrics, 0, sizeof(signal_metrics));
    memset(ambiguity_matrix_global, 0, sizeof(ambiguity_matrix_global));
    memset(xi_all, 0, sizeof(xi_all));
    memset(xq_all, 0, sizeof(xq_all));
    memset(seen, 0, sizeof(seen));
    memset(sdr_targets, 0, sizeof(sdr_targets));
    memset(sdr_target_counts, 0, sizeof(sdr_target_counts));
    memset(sdr_started, 0, sizeof(sdr_started));
    memset(event_buffer, 0, sizeof(event_buffer));
    memset(steering_vectors, 0, sizeof(steering_vectors));
}

void cleanup_globals(void) {
    for (int i = 0; i < MAX_DEVICES * 2; i++) {
        if (signal_metrics[i].spectrum) {
            free(signal_metrics[i].spectrum);
            signal_metrics[i].spectrum = NULL;
        }
    }

    DeleteCriticalSection(&cs); 

    if (hDataReadyEvent) { CloseHandle(hDataReadyEvent); hDataReadyEvent = NULL; }
    if (hProcessingDoneEvent) { CloseHandle(hProcessingDoneEvent); hProcessingDoneEvent = NULL; }
    if (hRecorderEvent) { CloseHandle(hRecorderEvent); hRecorderEvent = NULL; }
}