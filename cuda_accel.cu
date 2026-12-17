// cuda_accel.cu
#include "cuda_accel.h"
#include <cuda_runtime.h>
#include <cufft.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <windows.h>

static bool g_cuda_ready = false;
static bool g_cuda_init_attempted = false;
static cufftHandle g_cufft_plan = 0;
static int g_cufft_planned_nfft = 0;
static int g_cufft_planned_batch = 0;

static cufftComplex *d_fft_buf = NULL;
static float *d_out_matrix = NULL;
static double *d_window = NULL;
static short *d_xi_A = NULL;
static short *d_xq_A = NULL;
static float *d_clean_xi_B = NULL;
static float *d_clean_xq_B = NULL;
static size_t g_alloc_samples = 0;
static size_t g_alloc_out_floats = 0;

static double *d_sv_re = NULL;
static double *d_sv_im = NULL;
static double *d_evec_re = NULL;
static double *d_evec_im = NULL;
static double *d_spec_grid = NULL;
static bool g_music_gpu_allocated = false;
static bool g_sv_uploaded = false;
static double *g_cached_sv_re = NULL;
static double *g_cached_sv_im = NULL;

static DWORD g_last_cuda_dbg_ms = 0;
static DWORD g_last_cuda_fix_dbg_ms = 0;
static DWORD g_last_cuda_rd_fix_dbg_ms = 0;
static DWORD g_last_cuda_mag_dbg_ms = 0;

static void cuda_free_all(void) {
    if (g_cufft_plan) {
        cufftDestroy(g_cufft_plan);
        g_cufft_plan = 0;
    }
    g_cufft_planned_nfft = 0;
    g_cufft_planned_batch = 0;

    if (d_fft_buf) { cudaFree(d_fft_buf); d_fft_buf = NULL; }
    if (d_out_matrix) { cudaFree(d_out_matrix); d_out_matrix = NULL; }
    if (d_window) { cudaFree(d_window); d_window = NULL; }
    if (d_xi_A) { cudaFree(d_xi_A); d_xi_A = NULL; }
    if (d_xq_A) { cudaFree(d_xq_A); d_xq_A = NULL; }
    if (d_clean_xi_B) { cudaFree(d_clean_xi_B); d_clean_xi_B = NULL; }
    if (d_clean_xq_B) { cudaFree(d_clean_xq_B); d_clean_xq_B = NULL; }
    g_alloc_samples = 0;
    g_alloc_out_floats = 0;

    if (d_sv_re) { cudaFree(d_sv_re); d_sv_re = NULL; }
    if (d_sv_im) { cudaFree(d_sv_im); d_sv_im = NULL; }
    if (d_evec_re) { cudaFree(d_evec_re); d_evec_re = NULL; }
    if (d_evec_im) { cudaFree(d_evec_im); d_evec_im = NULL; }
    if (d_spec_grid) { cudaFree(d_spec_grid); d_spec_grid = NULL; }
    if (g_cached_sv_re) { free(g_cached_sv_re); g_cached_sv_re = NULL; }
    if (g_cached_sv_im) { free(g_cached_sv_im); g_cached_sv_im = NULL; }
    g_music_gpu_allocated = false;
    g_sv_uploaded = false;
    g_cuda_ready = false;
}

bool cuda_accel_init(void) {
    if (g_cuda_init_attempted) return g_cuda_ready;
    g_cuda_init_attempted = true;

    int device_count = 0;
    cudaError_t err = cudaGetDeviceCount(&device_count);
    if (err != cudaSuccess || device_count <= 0) {
        printf("[ACCEL-DBG] CUDA unavailable (err=%d, devs=%d) -> CPU fallback active\n",
               (int)err, device_count);
        fflush(stdout);
        g_cuda_ready = false;
        return false;
    }

    err = cudaSetDevice(0);
    if (err != cudaSuccess) {
        printf("[ACCEL-DBG] cudaSetDevice(0) failed (err=%d) -> CPU fallback active\n", (int)err);
        fflush(stdout);
        g_cuda_ready = false;
        return false;
    }

    struct cudaDeviceProp prop;
    if (cudaGetDeviceProperties(&prop, 0) == cudaSuccess) {
        printf("[ACCEL-DBG] CUDA enabled on %s (CC %d.%d, %.1f GB)\n",
               prop.name, prop.major, prop.minor,
               (double)prop.totalGlobalMem / (1024.0 * 1024.0 * 1024.0));
        fflush(stdout);
    }

    g_cuda_ready = true;
    return true;
}

void cuda_accel_shutdown(void) {
    cuda_free_all();
    g_cuda_init_attempted = false;
}

bool cuda_accel_is_available(void) {
    if (!g_cuda_init_attempted) return cuda_accel_init();
    return g_cuda_ready;
}

__global__ void build_lag_fft_input_kernel(int lag_count,
                                           int doppler_len,
                                           int integration_len,
                                           const double *window,
                                           double norm_factor,
                                           const short *xi_A,
                                           const short *xq_A,
                                           const float *clean_xi_B,
                                           const float *clean_xq_B,
                                           cufftComplex *fft_in) {
    int lag = blockIdx.x;
    int k = threadIdx.x + blockIdx.y * blockDim.x;
    if (lag >= lag_count || k >= doppler_len) return;

    int valid_len = integration_len - lag;
    if (valid_len <= 1) {
        fft_in[lag * doppler_len + k].x = 0.0f;
        fft_in[lag * doppler_len + k].y = 0.0f;
        return;
    }
    if (valid_len > doppler_len) valid_len = doppler_len;

    if (k < valid_len) {
        double ia = (double)xi_A[k];
        double qa = (double)xq_A[k];
        double ib = (double)clean_xi_B[k + lag];
        double qb = (double)clean_xq_B[k + lag];
        double cr = ia * ib + qa * qb;
        double ci = qa * ib - ia * qb;
        double w = window[k];
        fft_in[lag * doppler_len + k].x = (float)(cr * w * norm_factor);
        fft_in[lag * doppler_len + k].y = (float)(ci * w * norm_factor);
    } else {
        fft_in[lag * doppler_len + k].x = 0.0f;
        fft_in[lag * doppler_len + k].y = 0.0f;
    }
}

__global__ void fft_shift_mag_notch_kernel(int lag_count,
                                           int doppler_len,
                                           int doppler_center,
                                           int notch_half_bins,
                                           const cufftComplex *fft_out,
                                           float *out_matrix) {
    int lag = blockIdx.x;
    int dop = threadIdx.x + blockIdx.y * blockDim.x;
    if (lag >= lag_count || dop >= doppler_len) return;

    int out_idx = lag * doppler_len + dop;
    if (dop >= doppler_center - notch_half_bins && dop <= doppler_center + notch_half_bins) {
        out_matrix[out_idx] = 0.0f;
        return;
    }

    int fft_idx = (dop + doppler_len / 2) % doppler_len;
    float re = fft_out[lag * doppler_len + fft_idx].x;
    float im = fft_out[lag * doppler_len + fft_idx].y;
    float mag = sqrtf(re * re + im * im);
    out_matrix[out_idx] = isfinite(mag) ? mag : 0.0f;
}

static bool ensure_rd_gpu_resources(int lag_count, int doppler_len, int sample_len) {
    if (g_cufft_planned_nfft != doppler_len || g_cufft_planned_batch != lag_count) {
        if (g_cufft_plan) {
            cufftDestroy(g_cufft_plan);
            g_cufft_plan = 0;
        }
        int n[1] = { doppler_len };
        cufftResult cres = cufftPlanMany(&g_cufft_plan, 1, n,
                                         NULL, 1, doppler_len,
                                         NULL, 1, doppler_len,
                                         CUFFT_C2C, lag_count);
        if (cres != CUFFT_SUCCESS) {
            g_cufft_plan = 0;
            return false;
        }
        g_cufft_planned_nfft = doppler_len;
        g_cufft_planned_batch = lag_count;
    }

    size_t total_fft_elems = (size_t)lag_count * (size_t)doppler_len;
    if (g_alloc_out_floats < total_fft_elems) {
        if (d_fft_buf) cudaFree(d_fft_buf);
        if (d_out_matrix) cudaFree(d_out_matrix);
        if (cudaMalloc(&d_fft_buf, total_fft_elems * sizeof(cufftComplex)) != cudaSuccess ||
            cudaMalloc(&d_out_matrix, total_fft_elems * sizeof(float)) != cudaSuccess) {
            d_fft_buf = NULL;
            d_out_matrix = NULL;
            g_alloc_out_floats = 0;
            return false;
        }
        g_alloc_out_floats = total_fft_elems;
    }

    size_t req_samples = (size_t)((sample_len > doppler_len) ? sample_len : doppler_len);
    if (g_alloc_samples < req_samples) {
        if (d_window) cudaFree(d_window);
        if (d_xi_A) cudaFree(d_xi_A);
        if (d_xq_A) cudaFree(d_xq_A);
        if (d_clean_xi_B) cudaFree(d_clean_xi_B);
        if (d_clean_xq_B) cudaFree(d_clean_xq_B);

        if (cudaMalloc(&d_window, req_samples * sizeof(double)) != cudaSuccess ||
            cudaMalloc(&d_xi_A, req_samples * sizeof(short)) != cudaSuccess ||
            cudaMalloc(&d_xq_A, req_samples * sizeof(short)) != cudaSuccess ||
            cudaMalloc(&d_clean_xi_B, req_samples * sizeof(float)) != cudaSuccess ||
            cudaMalloc(&d_clean_xq_B, req_samples * sizeof(float)) != cudaSuccess) {
            d_window = NULL; d_xi_A = NULL; d_xq_A = NULL;
            d_clean_xi_B = NULL; d_clean_xq_B = NULL;
            g_alloc_samples = 0;
            return false;
        }
        g_alloc_samples = req_samples;
    }
    return true;
}

bool cuda_accel_range_doppler_ffts(int lag_count,
                                   int doppler_len,
                                   int integration_len,
                                   int doppler_center,
                                   int notch_half_bins,
                                   const double *window,
                                   double norm_factor,
                                   const short *xi_A,
                                   const short *xq_A,
                                   const float *clean_xi_B,
                                   const float *clean_xq_B,
                                   float out_matrix[LAGS][DOPPLERS]) {
    if (!cuda_accel_is_available()) return false;
    if (!window || !xi_A || !xq_A || !clean_xi_B || !clean_xq_B || !out_matrix) return false;
    if (lag_count <= 0 || lag_count > LAGS || doppler_len <= 0 || doppler_len > DOPPLERS) return false;

    int copy_samples = (integration_len + lag_count < MAX_SAMPLES) ? (integration_len + lag_count) : MAX_SAMPLES;
    if (copy_samples < integration_len) copy_samples = integration_len;

    if (!ensure_rd_gpu_resources(lag_count, doppler_len, copy_samples)) return false;

    DWORD t0 = GetTickCount();
    if (cudaMemcpy(d_window, window, (size_t)integration_len * sizeof(double), cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(d_xi_A, xi_A, (size_t)copy_samples * sizeof(short), cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(d_xq_A, xq_A, (size_t)copy_samples * sizeof(short), cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(d_clean_xi_B, clean_xi_B, (size_t)copy_samples * sizeof(float), cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(d_clean_xq_B, clean_xq_B, (size_t)copy_samples * sizeof(float), cudaMemcpyHostToDevice) != cudaSuccess) {
        return false;
    }

    const int threads = 256;
    dim3 grid((unsigned int)lag_count, (unsigned int)((doppler_len + threads - 1) / threads), 1);

    build_lag_fft_input_kernel<<<grid, threads>>>(lag_count, doppler_len, integration_len,
                                                  d_window, norm_factor,
                                                  d_xi_A, d_xq_A, d_clean_xi_B, d_clean_xq_B,
                                                  d_fft_buf);
    if (cudaGetLastError() != cudaSuccess) return false;

    if (cufftExecC2C(g_cufft_plan, d_fft_buf, d_fft_buf, CUFFT_FORWARD) != CUFFT_SUCCESS) {
        return false;
    }

    fft_shift_mag_notch_kernel<<<grid, threads>>>(lag_count, doppler_len,
                                                  doppler_center, notch_half_bins,
                                                  d_fft_buf, d_out_matrix);
    if (cudaGetLastError() != cudaSuccess) return false;

    if (cudaMemcpy(out_matrix, d_out_matrix,
                   (size_t)lag_count * (size_t)doppler_len * sizeof(float),
                   cudaMemcpyDeviceToHost) != cudaSuccess) {
        return false;
    }
    cudaDeviceSynchronize();

    DWORD now = GetTickCount();
    if (now - g_last_cuda_mag_dbg_ms >= 2000) {
        float gpu_max = 0.0f;
        long nz_cnt = 0;
        for (int r = 0; r < lag_count; r++) {
            for (int c = 0; c < doppler_len; c++) {
                float v = out_matrix[r][c];
                if (v > 0.0f) {
                    nz_cnt++;
                    if (v > gpu_max) gpu_max = v;
                }
            }
        }
        printf("[DBG-CUDA-RD] copy_samps=%d norm=%.3e gpu_max=%.4e nz=%ld\n",
               copy_samples, norm_factor, (double)gpu_max, nz_cnt);
        fflush(stdout);
        g_last_cuda_mag_dbg_ms = now;
    }

    if (now - g_last_cuda_dbg_ms >= 2000) {
        printf("[CUDA-DBG] Batched RD FFT complete: lags=%d, nfft=%d, gpu_ms=%lu\n",
               lag_count, doppler_len, (unsigned long)(now - t0));
        fflush(stdout);
        g_last_cuda_dbg_ms = now;
    }
    if (now - g_last_cuda_rd_fix_dbg_ms >= 2000) {
        printf("[CUDA-RD-FIX-DBG] norm_factor=%.3e int_len=%d notch_bins=%d\n",
               norm_factor, integration_len, notch_half_bins);
        fflush(stdout);
        g_last_cuda_rd_fix_dbg_ms = now;
    }
    return true;
}

__global__ void music_spectrum_kernel(int num_ant,
                                    unsigned int noise_start,
                                    int resolution,
                                    const double *sv_re,
                                    const double *sv_im,
                                    const double *evec_re,
                                    const double *evec_im,
                                    double *spec_grid) {
    int az = blockIdx.x;
    int el = threadIdx.x;
    if (az >= 360 || el >= 90) return;

    if (el > 25) {
        spec_grid[az * 90 + el] = 0.0;
        return;
    }

    int q_az = (az / resolution) * resolution;
    int q_el = (el / resolution) * resolution;
    if (q_az >= 360) q_az = 360 - resolution;
    if (q_el > 25) q_el = 25;

    double denominator = 0.0;
    const int sv_stride_ant = MAX_DEVICES * 2;
    const int sv_stride_el = sv_stride_ant * 2;
    const int sv_stride_az = 90 * sv_stride_el;

    for (unsigned int noise_idx = noise_start; noise_idx < (unsigned int)num_ant; noise_idx++) {
        double proj_re = 0.0;
        double proj_im = 0.0;
        for (int a = 0; a < num_ant; a++) {
            int sv_base = q_az * sv_stride_az + q_el * sv_stride_el + a * 2;
            double s_re = sv_re[sv_base];
            double s_im = sv_im[sv_base + 1];

            /* conj(sv_a) * evec_val: (s_re - j*s_im)*(e_re + j*e_im) */
            double e_re = evec_re[(int)noise_idx * num_ant + a];
            double e_im = evec_im[(int)noise_idx * num_ant + a];

            proj_re += s_re * e_re + s_im * e_im;
            proj_im += s_re * e_im - s_im * e_re;
        }
        denominator += proj_re * proj_re + proj_im * proj_im;
    }

    spec_grid[az * 90 + el] = (denominator > 1e-12) ? (1.0 / denominator) : 0.0;
}

bool cuda_accel_music_spectrum(int num_ant,
                               unsigned int noise_start,
                               int resolution,
                               const double steering_sv[360][90][MAX_DEVICES * 2][2],
                               const double *evec_re,
                               const double *evec_im,
                               double *azimuth_spectrum,
                               double *elevation_spectrum) {
    if (!cuda_accel_is_available()) return false;
    if (!steering_sv || !evec_re || !evec_im || !azimuth_spectrum || !elevation_spectrum) return false;
    if (num_ant <= 0 || num_ant > MAX_DEVICES * 2 || resolution < 1) return false;

    const size_t grid_elems = 360 * 90;
    const size_t sv_elems = 360 * 90 * (MAX_DEVICES * 2) * 2;

    if (!g_music_gpu_allocated) {
        if (cudaMalloc(&d_sv_re, sv_elems * sizeof(double)) != cudaSuccess ||
            cudaMalloc(&d_sv_im, sv_elems * sizeof(double)) != cudaSuccess ||
            cudaMalloc(&d_evec_re, (size_t)(MAX_DEVICES * 2) * (MAX_DEVICES * 2) * sizeof(double)) != cudaSuccess ||
            cudaMalloc(&d_evec_im, (size_t)(MAX_DEVICES * 2) * (MAX_DEVICES * 2) * sizeof(double)) != cudaSuccess ||
            cudaMalloc(&d_spec_grid, grid_elems * sizeof(double)) != cudaSuccess) {
            cuda_free_all();
            return false;
        }
        g_cached_sv_re = (double*)malloc(sv_elems * sizeof(double));
        g_cached_sv_im = (double*)malloc(sv_elems * sizeof(double));
        g_music_gpu_allocated = true;
    }

    bool sv_changed = !g_sv_uploaded || !g_cached_sv_re || !g_cached_sv_im;
    double *h_sv_re = (double*)malloc(sv_elems * sizeof(double));
    double *h_sv_im = (double*)malloc(sv_elems * sizeof(double));
    if (!h_sv_re || !h_sv_im) {
        free(h_sv_re);
        free(h_sv_im);
        return false;
    }

    for (int az = 0; az < 360; az++) {
        for (int el = 0; el < 90; el++) {
            for (int a = 0; a < MAX_DEVICES * 2; a++) {
                int idx = ((az * 90 + el) * (MAX_DEVICES * 2) + a) * 2;
                h_sv_re[idx] = steering_sv[az][el][a][0];
                h_sv_im[idx + 1] = steering_sv[az][el][a][1];
                if (!sv_changed &&
                    (h_sv_re[idx] != g_cached_sv_re[idx] ||
                     h_sv_im[idx + 1] != g_cached_sv_im[idx + 1])) {
                    sv_changed = true;
                }
            }
        }
    }

    if (sv_changed) {
        cudaError_t c1 = cudaMemcpy(d_sv_re, h_sv_re, sv_elems * sizeof(double), cudaMemcpyHostToDevice);
        cudaError_t c2 = cudaMemcpy(d_sv_im, h_sv_im, sv_elems * sizeof(double), cudaMemcpyHostToDevice);
        if (c1 != cudaSuccess || c2 != cudaSuccess) {
            free(h_sv_re);
            free(h_sv_im);
            return false;
        }
        if (g_cached_sv_re && g_cached_sv_im) {
            memcpy(g_cached_sv_re, h_sv_re, sv_elems * sizeof(double));
            memcpy(g_cached_sv_im, h_sv_im, sv_elems * sizeof(double));
        }
        g_sv_uploaded = true;
    }
    free(h_sv_re);
    free(h_sv_im);

    if (cudaMemcpy(d_evec_re, evec_re, (size_t)num_ant * num_ant * sizeof(double), cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(d_evec_im, evec_im, (size_t)num_ant * num_ant * sizeof(double), cudaMemcpyHostToDevice) != cudaSuccess) {
        return false;
    }

    dim3 grid(360, 1, 1);
    dim3 block(90, 1, 1);
    music_spectrum_kernel<<<grid, block>>>(num_ant, noise_start, resolution,
                                           d_sv_re, d_sv_im, d_evec_re, d_evec_im, d_spec_grid);
    if (cudaGetLastError() != cudaSuccess) return false;

    double *h_grid = (double*)malloc(grid_elems * sizeof(double));
    if (!h_grid) return false;

    if (cudaMemcpy(h_grid, d_spec_grid, grid_elems * sizeof(double), cudaMemcpyDeviceToHost) != cudaSuccess) {
        free(h_grid);
        return false;
    }
    cudaDeviceSynchronize();

    memset(azimuth_spectrum, 0, sizeof(double) * 360);
    memset(elevation_spectrum, 0, sizeof(double) * 90);
    double grid_max = 0.0;
    for (int az = 0; az < 360; az++) {
        for (int el = 0; el < 90; el++) {
            double v = h_grid[az * 90 + el];
            if (v > grid_max) grid_max = v;
            azimuth_spectrum[az] += v;
            elevation_spectrum[el] += v;
        }
    }
    free(h_grid);

    DWORD now = GetTickCount();
    if (now - g_last_cuda_fix_dbg_ms >= 2000) {
        printf("[CUDA-FIX-DBG] music_spectrum sv_uploaded=%d sv_changed=%d grid_max=%.3e\n",
               g_sv_uploaded ? 1 : 0, sv_changed ? 1 : 0, grid_max);
        fflush(stdout);
        g_last_cuda_fix_dbg_ms = now;
    }
    return true;
}
