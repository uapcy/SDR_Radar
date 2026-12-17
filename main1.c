#include <winsock2.h>
#include <ws2tcpip.h>
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include <process.h>
#include <windows.h>
#include "globals.h"
#include "ambiguity.h"
#include "detection.h"
#include "modules.h"
#include "UKF_tracking.h"
#include "json_output.h"
#include "sockets.h"
#include "MUSIC_algorithm.h"
#include "music_calibration.h"
#include "data_validator.h"
#include "cuda_accel.h"

int load_config(const char *filename);
unsigned __stdcall RunDevice(void *arg);

/* Range-bias calibration entry point implemented in music_calibration.c */
int calibrate_range_bias_per_sdr(int reference_tx_index, int num_frames,
                                 double out_bias_m[MAX_DEVICES],
                                 double out_corr_lag[MAX_DEVICES],
                                 double out_geom_lag[MAX_DEVICES],
                                 int    out_valid_frames[MAX_DEVICES]);

#pragma warning(disable: 4996)

// --- Global Thread Control & State ---
DeviceContext devContexts[MAX_DEVICES];
HANDLE hThreads[MAX_DEVICES] = { NULL };
HANDLE hNetworkThread = NULL;
HANDLE hProcessingThread = NULL;
HANDLE hRecorderThread = NULL;
HANDLE hTriggerThread = NULL;

unsigned __stdcall RunSimulator(void *arg);

unsigned __stdcall ProcessingTriggerThread(void *arg) {
    (void)arg;
    printf("[TRIGGER] Processing trigger thread started.\n");
    while (running) {
        Sleep(100);
        if (!running) break;

        if (!use_simulated_data) {
            EnterCriticalSection(&cs);
            int total_started = 0;
            int ready_sdrs = 0;
            for (int i = 0; i < MAX_DEVICES; i++) {
                if (sdr_started[i]) {
                    total_started++;
                    if (seen[i * 2] == 1 && seen[i * 2 + 1] == 1) {
                        ready_sdrs++;
                    }
                }
            }
            int threshold = total_started;
            if (threshold < 1) threshold = 1;
            bool all_ready = (ready_sdrs >= threshold);
            LeaveCriticalSection(&cs);

            if (!all_ready) continue;
        }

        if (g_mode_choice == 0) {
            continue;
        }

        long prev_cnt = InterlockedCompareExchange(&g_processing_counter, g_processing_counter, g_processing_counter);
        SetEvent(hDataReadyEvent);

        DWORD waitRes = WaitForSingleObject(hProcessingDoneEvent, 10000);
        if (waitRes == WAIT_OBJECT_0) {
            ResetEvent(hProcessingDoneEvent);
            long cur_cnt = InterlockedCompareExchange(&g_processing_counter, g_processing_counter, g_processing_counter);
            printf("[MAIN-FIX-DBG] Done event received (prev_cnt=%ld -> cur_cnt=%ld)\n", prev_cnt, cur_cnt);
            fflush(stdout);
        } else if (waitRes == WAIT_TIMEOUT) {
            printf("[TRIGGER] WARN: Processing timed out on counter=%ld\n", g_processing_counter);
            printf("[MAIN-SYNC-DBG] Timeout on counter=%ld; leaving seen[] intact until worker consumes\n",
                   g_processing_counter);
            fflush(stdout);
            continue;
        }

        if (!use_simulated_data) {
            EnterCriticalSection(&cs);
            for (int i = 0; i < MAX_DEVICES * 2; i++) seen[i] = 0;
            data_is_valid = false;
            LeaveCriticalSection(&cs);
            printf("[MAIN-SYNC-DBG] Cleared seen[] and data_is_valid after counter=%ld\n",
                   g_processing_counter);
            fflush(stdout);
        }
    }
    printf("[TRIGGER] Processing trigger thread stopped.\n");
    return 0;
}

static void print_usage(const char *prog) {
    printf("Usage: %s [real|sim] [mode: 0|1|2|3]\n", prog);
    printf("       %s --calibrate [tx_index] [num_frames]\n", prog);
    printf("       %s --calibrate-range [ref_tx_index] [num_frames]\n", prog);
    printf("  Modes:\n");
    printf("    0 : Mode 0 (2D CFAR + JSON output only)\n");
    printf("    1 : Module 1 (MUSIC + 3-TX Multilateration + 6-state UKF)\n");
    printf("    2 : Module 2 (1D OS-CFAR + 1D UKF range/velocity)\n");
    printf("    3 : Module 3 (Aggregated multi-SDR + MUSIC + 3-TX Multilateration + UKF)\n");
    printf("  Calibration:\n");
    printf("    --calibrate [tx|all] [frames]        : MUSIC azimuth offset (per-SDR) -> music_calib.json\n");
    printf("    --calibrate-range [ref_tx] [frames]  : per-SDR range_bias_m (uses direct_path_lag_raw) -> music_calib.json\n");
}

static bool parse_sdr_indices_line(const char *line, int expected_count,
                                   bool out_mask[MAX_DEVICES], int *out_selected_count) {
    bool temp_mask[MAX_DEVICES] = { false };
    int count = 0;
    const char *p = line;

    while (*p != '\0') {
        while (*p != '\0' && (isspace((unsigned char)*p) || *p == ',' || *p == ';')) {
            p++;
        }
        if (*p == '\0') break;

        if (!isdigit((unsigned char)*p)) {
            return false;
        }

        char *endptr = NULL;
        long val = strtol(p, &endptr, 10);
        if (endptr == p || val < 0 || val >= MAX_DEVICES) {
            return false;
        }

        if (!temp_mask[(int)val]) {
            temp_mask[(int)val] = true;
            count++;
        }
        p = endptr;
    }

    if (count != expected_count) {
        return false;
    }

    for (int i = 0; i < MAX_DEVICES; i++) {
        out_mask[i] = temp_mask[i];
    }
    if (out_selected_count) {
        *out_selected_count = count;
    }
    return true;
}

int main(int argc, char *argv[]) {
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("[MAIN-DBG] Build check: MAX_DEVICES=%d MAX_TARGETS=%d LAGS=%d DOPPLERS=%d\n",
           MAX_DEVICES, MAX_TARGETS, LAGS, DOPPLERS);
    fflush(stdout);

    bool calib_mode = false;
    int calib_tx = 0;
    int calib_frames = 15;

    bool range_calib_mode = false;
    int  range_calib_tx = 0;
    int  range_calib_frames = 15;

    bool selected_sdr_mask[MAX_DEVICES] = { false };
    int  num_selected_sdrs = 0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--calibrate-range") == 0 || strcmp(argv[i], "-cr") == 0) {
            range_calib_mode = true;
            if (i + 1 < argc && (argv[i + 1][0] != '-' || isdigit((unsigned char)argv[i + 1][1]))) {
                range_calib_tx = atoi(argv[++i]);
            }
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                range_calib_frames = atoi(argv[++i]);
            }
        } else if (strcmp(argv[i], "--calibrate") == 0 || strcmp(argv[i], "-c") == 0) {
            calib_mode = true;
            if (i + 1 < argc) {
                if (_stricmp(argv[i + 1], "all") == 0) {
                    calib_tx = -1;
                    i++;
                } else if (argv[i + 1][0] != '-' || isdigit((unsigned char)argv[i + 1][1])) {
                    calib_tx = atoi(argv[++i]);
                }
            }
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                calib_frames = atoi(argv[++i]);
            }
        } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        }
    }

    if (!calib_mode && !range_calib_mode) {
        if (argc >= 2) {
            if (_stricmp(argv[1], "sim") == 0) {
                use_simulated_data = true;
            } else if (_stricmp(argv[1], "real") == 0) {
                use_simulated_data = false;
            } else {
                printf("Invalid data source '%s'. Expected 'real' or 'sim'.\n", argv[1]);
                print_usage(argv[0]);
                return 1;
            }
        } else {
            char choice[16];
            printf("Select data source (real / sim) [default: real]: ");
            if (fgets(choice, sizeof(choice), stdin)) {
                choice[strcspn(choice, "\r\n")] = 0;
                if (_stricmp(choice, "sim") == 0) {
                    use_simulated_data = true;
                } else {
                    use_simulated_data = false;
                }
            }
        }

        if (argc >= 3) {
            g_mode_choice = atoi(argv[2]);
        } else {
            char mode_buf[16];
            printf("Select operating mode (0=Mode0, 1=Mod1, 2=Mod2, 3=Mod3) [default: 3]: ");
            if (fgets(mode_buf, sizeof(mode_buf), stdin)) {
                mode_buf[strcspn(mode_buf, "\r\n")] = 0;
                if (mode_buf[0] != '\0') {
                    g_mode_choice = atoi(mode_buf);
                } else {
                    g_mode_choice = 3;
                }
            } else {
                g_mode_choice = 3;
            }
        }

        int requested_sdr_count = 1;
        while (true) {
            char count_buf[16];
            printf("How many SDRs to use (1..%d) [default: 1]: ", MAX_DEVICES);
            if (!fgets(count_buf, sizeof(count_buf), stdin)) {
                requested_sdr_count = 1;
                break;
            }
            count_buf[strcspn(count_buf, "\r\n")] = 0;
            if (count_buf[0] == '\0') {
                requested_sdr_count = 1;
                break;
            }
            char *endptr = NULL;
            long val = strtol(count_buf, &endptr, 10);
            if (endptr != count_buf && *endptr == '\0' && val >= 1 && val <= MAX_DEVICES) {
                requested_sdr_count = (int)val;
                break;
            }
            printf("Invalid input '%s'. Please enter a number from 1 to %d.\n",
                   count_buf, MAX_DEVICES);
        }

        if (requested_sdr_count == MAX_DEVICES) {
            for (int i = 0; i < MAX_DEVICES; i++) {
                selected_sdr_mask[i] = true;
            }
            num_selected_sdrs = MAX_DEVICES;
        } else {
            while (true) {
                char list_buf[128];
                printf("Specify %d SDR index/indices (0..%d, e.g. %s): ",
                       requested_sdr_count,
                       MAX_DEVICES - 1,
                       (requested_sdr_count == 1) ? "0" : "0, 1");
                if (!fgets(list_buf, sizeof(list_buf), stdin)) {
                    memset(selected_sdr_mask, 0, sizeof(selected_sdr_mask));
                    for (int i = 0; i < requested_sdr_count; i++) {
                        selected_sdr_mask[i] = true;
                    }
                    num_selected_sdrs = requested_sdr_count;
                    break;
                }
                list_buf[strcspn(list_buf, "\r\n")] = 0;
                if (parse_sdr_indices_line(list_buf, requested_sdr_count,
                                           selected_sdr_mask, &num_selected_sdrs)) {
                    break;
                }
                printf("Invalid selection. Enter %d distinct valid SDR indices in 0..%d.\n",
                       requested_sdr_count, MAX_DEVICES - 1);
            }
        }

        printf("[MAIN-SDR-DBG] Selected %d SDR(s):", num_selected_sdrs);
        for (int i = 0; i < MAX_DEVICES; i++) {
            if (selected_sdr_mask[i]) {
                printf(" %d", i);
            }
        }
        printf("\n");
        fflush(stdout);
    } else if (calib_mode) {
        use_simulated_data = false;
        g_mode_choice = 1;
        printf("[MAIN-CAL-DBG] Calibration CLI parsed: calib_tx=%d calib_frames=%d\n",
               calib_tx, calib_frames);
        fflush(stdout);
    } else if (range_calib_mode) {
        use_simulated_data = false;
        g_mode_choice = 1;
        printf("[MAIN-RANGE-CAL-DBG] Range calibration CLI parsed: range_calib_tx=%d range_calib_frames=%d\n",
               range_calib_tx, range_calib_frames);
        fflush(stdout);
    }

    initialize_globals();
    initialize_json_output();

    const char *config_file = use_simulated_data ? "PRadar_sim.json" : "PRadar.json";
    if (!load_config(config_file)) {
        printf("[FATAL] Failed to load configuration from %s\n", config_file);
        printf("[MAIN-CFG-DBG] Cleaning up globals and JSON output after load_config failure\n");
        fflush(stdout);
        cleanup_json_output();
        cleanup_globals();
        return 1;
    }
    printf("[MAIN-CAL-FIX-DBG] Calibration loaded once inside load_config (offset=%.2f deg)\n",
           cfg.music_az_offset_deg);
    fflush(stdout);

    precompute_steering_vectors();
    printf("[MAIN-FIX-DBG] Precomputed steering vectors after load_config\n");
    fflush(stdout);

    if (cuda_accel_init()) {
        printf("[MAIN-DBG] CUDA acceleration initialized\n");
    } else {
        printf("[MAIN-DBG] CUDA acceleration unavailable; using CPU fallback\n");
    }
    fflush(stdout);

    initialize_sockets();
    SOCKET sock_main = INVALID_SOCKET;
    setup_listener(&sock_main, 5051);

    unsigned netThreadId = 0;
    hNetworkThread = (HANDLE)_beginthreadex(NULL, 0, network_thread, NULL, 0, &netThreadId);

    unsigned recThreadId = 0;
    hRecorderThread = (HANDLE)_beginthreadex(NULL, 0, recorder_thread, NULL, 0, &recThreadId);

    if (use_simulated_data) {
        unsigned simThreadId = 0;
        hThreads[0] = (HANDLE)_beginthreadex(NULL, 0, RunSimulator, NULL, 0, &simThreadId);
    } else {
        sdrplay_api_ErrT err = sdrplay_api_Open();
        if (err != sdrplay_api_Success) {
            printf("[FATAL] sdrplay_api_Open failed: %s\n", sdrplay_api_GetErrorString(err));
            running = false;
            goto cleanup;
        }
        sdrplay_api_LockDeviceApi();

        sdrplay_api_DeviceT devs[SDRPLAY_MAX_DEVICES];
        unsigned int numDevs = 0;
        err = sdrplay_api_GetDevices(devs, &numDevs, SDRPLAY_MAX_DEVICES);
        if (err != sdrplay_api_Success || numDevs == 0) {
            printf("[FATAL] No SDRplay devices found (err=%d, numDevs=%u)\n", err, numDevs);
            sdrplay_api_UnlockDeviceApi();
            sdrplay_api_Close();
            running = false;
            goto cleanup;
        }

        for (int i = 0; i < MAX_DEVICES; i++) {
            devContexts[i].deviceIndex = i;
            if (!calib_mode && !range_calib_mode && !selected_sdr_mask[i]) {
                printf("[MAIN-SDR-DBG] Skipping SDR slot %d (not in selected set)\n", i);
                fflush(stdout);
                continue;
            }
            if (cfg.transmitters[i].serial[0] != '\0') {
                bool matched = false;
                for (unsigned int d = 0; d < numDevs; d++) {
                    if (strcmp(devs[d].SerNo, cfg.transmitters[i].serial) == 0) {
                        devContexts[i].dev = devs[d];
                        matched = true;
                        break;
                    }
                }
                if (!matched) {
                    printf("[SDR-DBG] No device matches serial '%s' for slot %d — skipping\n",
                           cfg.transmitters[i].serial, i);
                    fflush(stdout);
                    continue;
                }
                unsigned tid = 0;
                hThreads[i] = (HANDLE)_beginthreadex(NULL, 0, RunDevice, &devContexts[i], 0, &tid);
            }
        }
        sdrplay_api_UnlockDeviceApi();
    }

    if (calib_mode) {
        int wait_started_ms = 0;
        int started_cnt = 0;
        while (wait_started_ms < 5000 && running) {
            started_cnt = 0;
            EnterCriticalSection(&cs);
            for (int i = 0; i < MAX_DEVICES; i++) {
                if (sdr_started[i]) started_cnt++;
            }
            LeaveCriticalSection(&cs);
            if (started_cnt > 0) break;
            Sleep(50);
            wait_started_ms += 50;
        }
        printf("[MAIN-CAL-DBG] Pre-calibration device wait finished: waited_ms=%d started_cnt=%d\n",
               wait_started_ms, started_cnt);
        fflush(stdout);

        double off = 0.0, az_m = 0.0, az_t = 0.0;
        if (calib_tx < 0) {
            double avg_off = 0.0;
            int rc_all = calibrate_all_sdrs_offset(calib_frames, &avg_off);
            printf("[MAIN-CAL-DBG] calibrate_all_sdrs_offset returned rc=%d avg_off=%.2f deg\n",
                   rc_all, avg_off);
            fflush(stdout);
            if (rc_all == 0) {
                int s_rc = save_music_calibration("music_calib.json");
                printf("[MAIN-CAL-DBG] save_music_calibration(all) returned s_rc=%d\n", s_rc);
                fflush(stdout);
            }
        } else {
            int rc_tx = calibrate_music_offset(calib_tx, calib_frames, &off, &az_m, &az_t);
            printf("[MAIN-CAL-DBG] calibrate_music_offset(tx=%d) returned rc=%d off=%.2f az_m=%.2f az_t=%.2f\n",
                   calib_tx, rc_tx, off, az_m, az_t);
            fflush(stdout);
            if (rc_tx == 0) {
                int s_rc = save_music_calibration("music_calib.json");
                printf("[MAIN-CAL-DBG] save_music_calibration(tx=%d) returned s_rc=%d\n", calib_tx, s_rc);
                fflush(stdout);
            }
        }
        running = false;
        goto cleanup;
    } else if (range_calib_mode) {
        int wait_started_ms = 0;
        int started_cnt = 0;
        while (wait_started_ms < 5000 && running) {
            started_cnt = 0;
            EnterCriticalSection(&cs);
            for (int i = 0; i < MAX_DEVICES; i++) {
                if (sdr_started[i]) started_cnt++;
            }
            LeaveCriticalSection(&cs);
            if (started_cnt > 0) break;
            Sleep(50);
            wait_started_ms += 50;
        }
        printf("[MAIN-RANGE-CAL-DBG] Pre-calibration device wait finished: waited_ms=%d started_cnt=%d\n",
               wait_started_ms, started_cnt);
        fflush(stdout);

        double bias_m[MAX_DEVICES];
        double corr_lag[MAX_DEVICES];
        double geom_lag[MAX_DEVICES];
        int    valid_frames[MAX_DEVICES];
        int rc = calibrate_range_bias_per_sdr(range_calib_tx, range_calib_frames,
                                              bias_m, corr_lag, geom_lag, valid_frames);
        printf("[MAIN-RANGE-CAL-DBG] calibrate_range_bias_per_sdr(tx=%d, frames=%d) returned rc=%d\n",
               range_calib_tx, range_calib_frames, rc);
        for (int i = 0; i < MAX_DEVICES; i++) {
            printf("[MAIN-RANGE-CAL-DBG] sdr=%d bias_m=%.6f corr_lag=%.6f geom_lag=%.6f valid_frames=%d\n",
                   i, bias_m[i], corr_lag[i], geom_lag[i], valid_frames[i]);
        }
        fflush(stdout);
        if (rc == 0) {
            int s_rc = save_music_calibration("music_calib.json");
            printf("[MAIN-RANGE-CAL-DBG] save_music_calibration returned s_rc=%d\n", s_rc);
            fflush(stdout);
        }
        running = false;
        goto cleanup;
    }

    unsigned trigThreadId = 0;
    hTriggerThread = (HANDLE)_beginthreadex(NULL, 0, ProcessingTriggerThread, NULL, 0, &trigThreadId);

    unsigned procThreadId = 0;
    if (g_mode_choice == 1) {
        hProcessingThread = (HANDLE)_beginthreadex(NULL, 0, run_module_1, NULL, 0, &procThreadId);
    } else if (g_mode_choice == 2) {
        hProcessingThread = (HANDLE)_beginthreadex(NULL, 0, run_module_2, NULL, 0, &procThreadId);
    } else if (g_mode_choice == 3) {
        hProcessingThread = (HANDLE)_beginthreadex(NULL, 0, run_module_3, NULL, 0, &procThreadId);
    } else {
        printf("[MAIN] Running in Mode 0 (CFAR + JSON output).\n");
    }

    printf("[MAIN] Press ENTER to stop...\n");
    getchar();
    running = false;

cleanup:
    SetEvent(hDataReadyEvent);
    SetEvent(hProcessingDoneEvent);
    SetEvent(hRecorderEvent);

    if (hTriggerThread) {
        WaitForSingleObject(hTriggerThread, 2000);
        CloseHandle(hTriggerThread);
    }
    if (hProcessingThread) {
        WaitForSingleObject(hProcessingThread, 2000);
        CloseHandle(hProcessingThread);
    }
    if (hRecorderThread) {
        WaitForSingleObject(hRecorderThread, 2000);
        CloseHandle(hRecorderThread);
    }
    if (hNetworkThread) {
        WaitForSingleObject(hNetworkThread, 2000);
        CloseHandle(hNetworkThread);
    }
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (hThreads[i]) {
            WaitForSingleObject(hThreads[i], 3000);
            CloseHandle(hThreads[i]);
        }
    }

    if (!use_simulated_data) {
        sdrplay_api_Close();
    }

    cuda_accel_shutdown();
    close_all_sockets();
    cleanup_json_output();
    cleanup_globals();

    printf("[MAIN] Shutdown complete.\n");
    return 0;
}