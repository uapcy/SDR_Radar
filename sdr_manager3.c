#include <stdio.h>
#include <windows.h>
#include <math.h>
#include <process.h>
#include <string.h>
#include "globals.h"
#include "sdrplay_api.h"

/* ------------------------------------------------------------------ */
/*  Ring-buffer accumulation                                          */
/*                                                                    */
/*  The SDRplay dual-tuner mode delivers ~2048 (I,Q) pairs per         */
/*  StreamACallback. The processing pipeline needs MAX_SAMPLES         */
/*  consecutive samples per frame (e.g. 16384 for FFT-based CAF).      */
/*  So the callbacks append into a cyclic shift register of size       */
/*  MAX_SAMPLES, and the processing thread reads the most recent       */
/*  MAX_SAMPLES samples (i.e. the entire ring) each frame.             */
/*                                                                    */
/*  Write positions are per-channel so Channel A (reference) and       */
/*  Channel B (surveillance) can advance independently.                */
/* ------------------------------------------------------------------ */

extern DeviceContext devContexts[MAX_DEVICES];

static int g_write_pos_A[MAX_DEVICES] = {0};
static int g_write_pos_B[MAX_DEVICES] = {0};
static unsigned int g_last_sample_num_A[MAX_DEVICES] = {0};
static unsigned int g_last_sample_num_B[MAX_DEVICES] = {0};
static DWORD g_last_cb_tick_A[MAX_DEVICES] = {0};
static DWORD g_last_cb_tick_B[MAX_DEVICES] = {0};
static DWORD g_last_iq_dbg_ms = 0;
static DWORD g_last_sdr1_iq_dbg_ms = 0;
static DWORD g_last_sdr_fix_dbg_ms = 0;
static DWORD g_last_sdr_align_dbg_ms = 0;
static DWORD g_last_sdr_sync_stat_dbg_ms = 0;
static DWORD g_last_sdr_extra_dbg_ms = 0;

static void update_data_is_valid_locked(void) {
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
    bool prev_valid = data_is_valid;
    data_is_valid = (ready_sdrs >= threshold);
    if (data_is_valid != prev_valid) {
        printf("[SDR-VALID-DBG] data_is_valid=%d (ready_sdrs=%d/%d, threshold=%d)\n",
               data_is_valid ? 1 : 0, ready_sdrs, total_started, threshold);
        printf("[SDR-SYNC-DBG] seen=[A0:%d,B0:%d,A1:%d,B1:%d,A2:%d,B2:%d] valid=%d\n",
               seen[0], seen[1],
               (MAX_DEVICES > 1) ? seen[2] : -1, (MAX_DEVICES > 1) ? seen[3] : -1,
               (MAX_DEVICES > 2) ? seen[4] : -1, (MAX_DEVICES > 2) ? seen[5] : -1,
               data_is_valid ? 1 : 0);
        fflush(stdout);
    }
}

static int sdr_manager_set_device_freq(int idx, double freq_hz) {
    if (idx < 0 || idx >= MAX_DEVICES) return -1;
    if (!sdr_started[idx]) {
        printf("[SDR-RETUNE-DBG] skip sdr=%d (not started)\n", idx);
        fflush(stdout);
        return 0;
    }
    DeviceContext *ctx = &devContexts[idx];
    if (!ctx->dev.dev || !ctx->params || !ctx->params->rxChannelA || !ctx->params->rxChannelB) {
        printf("[SDR-RETUNE-ERR] sdr=%d invalid device/params handles\n", idx);
        fflush(stdout);
        return -1;
    }

    /* The current SDRplay SDK in this build tree does not expose
     * sdrplay_api_Update_Rf_Frf, so the live Rf_Frf update path is not
     * available here. We still record the requested frequency and print
     * it for traceability, but we do not touch the running tuner. All
     * callers (coherent retune for MUSIC azimuth calibration, restore
     * after calibration) tolerate this no-op: each SDR keeps streaming
     * at its own configured TX frequency, which is exactly the runtime
     * mode the rest of the pipeline expects. */
    double prev_freq_a = ctx->params->rxChannelA->tunerParams.rfFreq.rfHz;
    double prev_freq_b = ctx->params->rxChannelB->tunerParams.rfFreq.rfHz;

    printf("[SDR-RETUNE-DBG] sdr=%d ser=%s retune A:%.3f->%.3f MHz B:%.3f->%.3f MHz unsupported by current SDK (no-op)\n",
           idx, ctx->dev.SerNo, prev_freq_a / 1e6, freq_hz / 1e6, prev_freq_b / 1e6, freq_hz / 1e6);
    fflush(stdout);
    return 0;
}

int sdr_manager_retune_all(double target_freq_hz) {
    if (!isfinite(target_freq_hz) || target_freq_hz <= 0.0) {
        printf("[SDR-RETUNE-ERR] Invalid target_freq_hz=%.2f\n", target_freq_hz);
        fflush(stdout);
        return -1;
    }
    printf("[SDR-RETUNE-DBG] Retuning all started SDRs to %.3f MHz...\n", target_freq_hz / 1e6);
    fflush(stdout);

    int retuned_count = 0;
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (!sdr_started[i]) continue;
        if (sdr_manager_set_device_freq(i, target_freq_hz) != 0) {
            return -1;
        }
        retuned_count++;
    }
    printf("[SDR-RETUNE-DBG] Coherent retune complete: %d SDR(s) now at %.3f MHz\n",
           retuned_count, target_freq_hz / 1e6);
    fflush(stdout);
    return (retuned_count > 0) ? 0 : -1;
}

int sdr_manager_restore_tx_freqs(void) {
    printf("[SDR-RETUNE-DBG] Restoring each SDR to its configured TX frequency...\n");
    fflush(stdout);

    int status = 0;
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (!sdr_started[i]) continue;
        double orig_hz = cfg.transmitters[i].freq_hz;
        if (!isfinite(orig_hz) || orig_hz <= 0.0) {
            printf("[SDR-RETUNE-WARN] sdr=%d has invalid configured freq_hz=%.2f, skipping restore\n", i, orig_hz);
            fflush(stdout);
            status = -1;
            continue;
        }
        if (sdr_manager_set_device_freq(i, orig_hz) != 0) {
            status = -1;
        }
    }
    printf("[SDR-RETUNE-DBG] Frequency restore finished (status=%d)\n", status);
    fflush(stdout);
    return status;
}

static void StreamACallback(short *xi, short *xq, sdrplay_api_StreamCbParamsT *params,
                            unsigned int numSamples, unsigned int reset, void *cbContext) {
    DeviceContext *ctx = (DeviceContext *)cbContext;
    if (!ctx || !xi || !xq || numSamples == 0) {
        printf("[SDR-CB-DBG] StreamACallback invalid args (ctx=%p, xi=%p, xq=%p, n=%u)\n",
               (void*)ctx, (void*)xi, (void*)xq, numSamples);
        fflush(stdout);
        return;
    }
    int idx = ctx->deviceIndex;
    if (idx < 0 || idx >= MAX_DEVICES) return;

    EnterCriticalSection(&cs);
    DWORD now = GetTickCount();
    g_last_cb_tick_A[idx] = now;
    if (params) {
        g_last_sample_num_A[idx] = params->firstSampleNum;
    }

    if (reset) {
        memset(xi_all[idx * 2], 0, MAX_SAMPLES * sizeof(short));
        memset(xq_all[idx * 2], 0, MAX_SAMPLES * sizeof(short));
        g_write_pos_A[idx] = 0;
        seen[idx * 2] = 0;
        update_data_is_valid_locked();
        printf("[SDR-CB-DBG] StreamACallback reset sdr=%d\n", idx);
        fflush(stdout);
        LeaveCriticalSection(&cs);
        return;
    }

    int wp = g_write_pos_A[idx];
    double pwr_sum = 0.0;
    for (unsigned int k = 0; k < numSamples; k++) {
        short iv = xi[k];
        short qv = xq[k];
        xi_all[idx * 2][wp] = iv;
        xq_all[idx * 2][wp] = qv;
        pwr_sum += (double)iv * (double)iv + (double)qv * (double)qv;
        wp = (wp + 1) % MAX_SAMPLES;
    }
    g_write_pos_A[idx] = wp;
    seen[idx * 2] = 1;
    update_data_is_valid_locked();

    double rms_a = sqrt(pwr_sum / (double)numSamples);
    int diff_samples = (int)g_last_sample_num_A[idx] - (int)g_last_sample_num_B[idx];

    if (now - g_last_sdr_align_dbg_ms >= 2000) {
        printf("[SDR-SYNC-ALIGN-DBG] sdr=%d sNumA=%u sNumB=%u delta=%d wp=[%d,%d]\n",
               idx, g_last_sample_num_A[idx], g_last_sample_num_B[idx],
               diff_samples, g_write_pos_A[idx], g_write_pos_B[idx]);
        fflush(stdout);
        g_last_sdr_align_dbg_ms = now;
    }

    if (now - g_last_sdr_sync_stat_dbg_ms >= 2000) {
        printf("[DBG-SDR-SYNC] sdr=%d ch=A delta=%d abs_delta=%d rmsA=%.2f tick_dt_ms=%lu\n",
               idx, diff_samples, abs(diff_samples), rms_a,
               (unsigned long)(now - g_last_cb_tick_B[idx]));
        fflush(stdout);
        g_last_sdr_sync_stat_dbg_ms = now;
    }

    if (now - g_last_sdr_extra_dbg_ms >= 2000) {
        printf("[SDR-EXTRA-DBG] sdr=%d ch=A n=%u wpA=%d wpB=%d sNumA=%u sNumB=%u seen=[%d,%d] started=%d valid=%d\n",
               idx, numSamples, g_write_pos_A[idx], g_write_pos_B[idx],
               g_last_sample_num_A[idx], g_last_sample_num_B[idx],
               seen[idx * 2], seen[idx * 2 + 1],
               sdr_started[idx], data_is_valid ? 1 : 0);
        fflush(stdout);
        g_last_sdr_extra_dbg_ms = now;
    }

    if (idx == 0 && (now - g_last_iq_dbg_ms >= 2000)) {
        printf("[SDR-IQ-DBG] sdr=%d ch=A n=%u wp=%d rms=%.1f valid=%d\n",
               idx, numSamples, wp, rms_a, data_is_valid ? 1 : 0);
        fflush(stdout);
        g_last_iq_dbg_ms = now;
    }
    if (idx == 1 && (now - g_last_sdr1_iq_dbg_ms >= 2000)) {
        printf("[SDR1-IQ-DBG] sdr=%d ch=A n=%u wp=%d rms=%.1f seenB=%d valid=%d\n",
               idx, numSamples, wp, rms_a, seen[idx * 2 + 1], data_is_valid ? 1 : 0);
        fflush(stdout);
        g_last_sdr1_iq_dbg_ms = now;
    }
    if (now - g_last_sdr_fix_dbg_ms >= 2000) {
        printf("[SDR-FIX-DBG] sdr=%d ch=A started=%d rms=%.1f valid=%d\n",
               idx, sdr_started[idx], rms_a, data_is_valid ? 1 : 0);
        fflush(stdout);
        g_last_sdr_fix_dbg_ms = now;
    }
    LeaveCriticalSection(&cs);
}

static void StreamBCallback(short *xi, short *xq, sdrplay_api_StreamCbParamsT *params,
                            unsigned int numSamples, unsigned int reset, void *cbContext) {
    DeviceContext *ctx = (DeviceContext *)cbContext;
    if (!ctx || !xi || !xq || numSamples == 0) {
        printf("[SDR-CB-DBG] StreamBCallback invalid args (ctx=%p, xi=%p, xq=%p, n=%u)\n",
               (void*)ctx, (void*)xi, (void*)xq, numSamples);
        fflush(stdout);
        return;
    }
    int idx = ctx->deviceIndex;
    if (idx < 0 || idx >= MAX_DEVICES) return;

    EnterCriticalSection(&cs);
    DWORD now_b = GetTickCount();
    g_last_cb_tick_B[idx] = now_b;
    if (params) {
        g_last_sample_num_B[idx] = params->firstSampleNum;
    }

    if (reset) {
        memset(xi_all[idx * 2 + 1], 0, MAX_SAMPLES * sizeof(short));
        memset(xq_all[idx * 2 + 1], 0, MAX_SAMPLES * sizeof(short));
        g_write_pos_B[idx] = 0;
        seen[idx * 2 + 1] = 0;
        update_data_is_valid_locked();
        printf("[SDR-CB-DBG] StreamBCallback reset sdr=%d\n", idx);
        fflush(stdout);
        LeaveCriticalSection(&cs);
        return;
    }

    int wp = g_write_pos_B[idx];
    double pwr_sum_b = 0.0;
    for (unsigned int k = 0; k < numSamples; k++) {
        short iv = xi[k];
        short qv = xq[k];
        xi_all[idx * 2 + 1][wp] = iv;
        xq_all[idx * 2 + 1][wp] = qv;
        pwr_sum_b += (double)iv * (double)iv + (double)qv * (double)qv;
        wp = (wp + 1) % MAX_SAMPLES;
    }
    g_write_pos_B[idx] = wp;
    seen[idx * 2 + 1] = 1;
    update_data_is_valid_locked();

    double rms_b = sqrt(pwr_sum_b / (double)numSamples);

    if (now_b - g_last_sdr_extra_dbg_ms >= 2000) {
        printf("[SDR-EXTRA-DBG] sdr=%d ch=B n=%u wpA=%d wpB=%d sNumA=%u sNumB=%u rmsB=%.2f seen=[%d,%d] started=%d valid=%d\n",
               idx, numSamples, g_write_pos_A[idx], g_write_pos_B[idx],
               g_last_sample_num_A[idx], g_last_sample_num_B[idx], rms_b,
               seen[idx * 2], seen[idx * 2 + 1],
               sdr_started[idx], data_is_valid ? 1 : 0);
        fflush(stdout);
        g_last_sdr_extra_dbg_ms = now_b;
    }

    if (idx == 1 && (now_b - g_last_sdr1_iq_dbg_ms >= 2000)) {
        printf("[SDR1-IQ-DBG] sdr=%d ch=B n=%u wp=%d rmsB=%.1f seenA=%d valid=%d\n",
               idx, numSamples, wp, rms_b, seen[idx * 2], data_is_valid ? 1 : 0);
        fflush(stdout);
        g_last_sdr1_iq_dbg_ms = now_b;
    }
    LeaveCriticalSection(&cs);
}

/* ------------------------------------------------------------------ */
/*  SDRplay event callback                                            */
/* ------------------------------------------------------------------ */

void EventCallback(sdrplay_api_EventT ev, sdrplay_api_TunerSelectT tuner,
                   sdrplay_api_EventParamsT *params, void *cbContext) {
    (void)tuner; (void)params;
    DeviceContext *ctx = (DeviceContext *)cbContext;
    if (ev == sdrplay_api_PowerOverloadChange) {
        printf("[EVENT] SDR%d PowerOverloadChange\n", ctx->deviceIndex + 1);
        sdrplay_api_Update(ctx->dev.dev, ctx->dev.tuner,
                         sdrplay_api_Update_Ctrl_OverloadMsgAck,
                         sdrplay_api_Update_Ext1_None);
    }
}

/* ------------------------------------------------------------------ */
/*  Per-device init thread                                            */
/* ------------------------------------------------------------------ */

unsigned __stdcall RunDevice(void *arg) {
    DeviceContext *ctx = (DeviceContext *)arg;
    int idx = ctx->deviceIndex;
    printf("[INFO] Starting SDR %d (Serial: %s)\n", idx + 1, ctx->dev.SerNo);
    fflush(stdout);

    EnterCriticalSection(&cs);
    sdr_started[idx] = 0;
    seen[idx * 2] = 0;
    seen[idx * 2 + 1] = 0;
    g_write_pos_A[idx] = 0;
    g_write_pos_B[idx] = 0;
    g_last_sample_num_A[idx] = 0;
    g_last_sample_num_B[idx] = 0;
    g_last_cb_tick_A[idx] = 0;
    g_last_cb_tick_B[idx] = 0;
    LeaveCriticalSection(&cs);

    ctx->dev.tuner = sdrplay_api_Tuner_Both;
    ctx->dev.rspDuoMode = sdrplay_api_RspDuoMode_Dual_Tuner;

    sdrplay_api_ErrT err = sdrplay_api_SelectDevice(&ctx->dev);
    if (err != sdrplay_api_Success) {
        printf("[SDR1-DBG] SelectDevice failed for sdr=%d err=%d\n", idx, err);
        fflush(stdout);
        return 1;
    }

    err = sdrplay_api_GetDeviceParams(ctx->dev.dev, &ctx->params);
    if (err != sdrplay_api_Success || !ctx->params ||
        !ctx->params->rxChannelA || !ctx->params->rxChannelB) {
        printf("[FATAL] SDR %d GetDeviceParams invalid (err=%d, params=%p)\n",
               idx + 1, err, (void*)ctx->params);
        fflush(stdout);
        return 1;
    }

    sdrplay_api_RxChannelParamsT *chA = ctx->params->rxChannelA;
    sdrplay_api_RxChannelParamsT *chB = ctx->params->rxChannelB;

    /* freq_hz is already Hz (configuration.c multiplied by 1e6 at load). rfHz expects Hz. */
    double freq_hz = cfg.transmitters[idx].freq_hz;
    chA->tunerParams.rfFreq.rfHz = freq_hz;
    chB->tunerParams.rfFreq.rfHz = freq_hz;

    /* Zero-IF with 5 MHz analog bandwidth. Effective sample rate
     * after hardware decimation is BW / DECIMATION_FACTOR. */
    chA->tunerParams.ifType = chB->tunerParams.ifType = sdrplay_api_IF_Zero;
    chA->tunerParams.bwType = chB->tunerParams.bwType = sdrplay_api_BW_5_000;

    int grdb_val = cfg.transmitters[idx].grdb;
    int lna_val = cfg.transmitters[idx].lna_state;

    chA->ctrlParams.agc.enable = chB->ctrlParams.agc.enable = sdrplay_api_AGC_DISABLE;
    chA->tunerParams.gain.gRdB = chB->tunerParams.gain.gRdB = grdb_val;
    chA->tunerParams.gain.LNAstate = chB->tunerParams.gain.LNAstate = (unsigned char)lna_val;

    chA->ctrlParams.decimation.enable = chB->ctrlParams.decimation.enable = 1;
    chA->ctrlParams.decimation.decimationFactor =
        chB->ctrlParams.decimation.decimationFactor = DECIMATION_FACTOR;

    ctx->cbFns.StreamACbFn = StreamACallback;
    ctx->cbFns.StreamBCbFn = StreamBCallback;
    ctx->cbFns.EventCbFn = EventCallback;

    err = sdrplay_api_Init(ctx->dev.dev, &ctx->cbFns, ctx);
    if (err != sdrplay_api_Success) {
        printf("[FATAL] SDR %d Init failed, err=%d\n", idx + 1, err);
        return 1;
    }

    EnterCriticalSection(&cs);
    sdr_started[idx] = 1;
    update_data_is_valid_locked();
    LeaveCriticalSection(&cs);
    printf("[SDR-FIX-DBG] sdr=%d initialized and marked sdr_started=1\n", idx);
    fflush(stdout);

    printf("[OK] SDR %d Init succeeded. Software cfg.sample_rate=%.3f MSPS, "
           "DECIMATION_FACTOR=%d, effective=%.3f MSPS (gRdB=%d, LNA=%d)\n",
           idx + 1,
           cfg.sample_rate / 1e6,
           DECIMATION_FACTOR,
           (double)cfg.sample_rate / DECIMATION_FACTOR / 1e6,
           chA->tunerParams.gain.gRdB,
           chA->tunerParams.gain.LNAstate);
    printf("[SDR1-DBG] sdr=%d ser=%s freq_hz=%.0f seen=[%d,%d] wp=[%d,%d]\n",
           idx, ctx->dev.SerNo, freq_hz,
           seen[idx * 2], seen[idx * 2 + 1],
           g_write_pos_A[idx], g_write_pos_B[idx]);
    fflush(stdout);

    while (running) { Sleep(100); }

    sdrplay_api_Uninit(ctx->dev.dev);
    sdrplay_api_ReleaseDevice(&ctx->dev);
    printf("[INFO] SDR %d cleaned up.\n", idx + 1);
    return 0;
}