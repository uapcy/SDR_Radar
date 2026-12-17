# PRgraphs.py — SDR label fix + RD-map diagnostics from JSON
import socket
import json
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
from matplotlib.animation import FuncAnimation
import matplotlib.gridspec as gridspec
import threading
import time
from collections import deque

# --- CONFIGURATION ---
HOST = '127.0.0.1'
PORT = 5051
RECONNECT_DELAY_S = 3.0

# --- Physical & Plotting Constants ---
SAMPLE_RATE = 6000000.0
DECIMATION_FACTOR = 4
DOPPLERS = 256
LAGS = 1201
C = 299792458.0
MAX_CHANNELS = 6
DIAGNOSTIC_HISTORY = 50
PEAK_HISTORY = 100

# --- ACTIVE SOURCE (must match modules2DS2.c) ---
ACTIVE_SDR_INDEX   = 1        # 0-based
ACTIVE_SDR_NAME    = "SDR 2"
ACTIVE_SDR_SERIAL  = "2403012234"
ACTIVE_TX_FREQ_HZ  = 506.0e6  # transmitter index 1 in PRadar.json

# --- Global State ---
exit_flag = False
data_queue = deque(maxlen=5)
diagnostic_data = {
    'timestamps': deque(maxlen=DIAGNOSTIC_HISTORY),
    'signal_strength': [deque(maxlen=DIAGNOSTIC_HISTORY) for _ in range(MAX_CHANNELS)],
    'snr': [deque(maxlen=DIAGNOSTIC_HISTORY) for _ in range(MAX_CHANNELS)],
}
peak_history = deque(maxlen=PEAK_HISTORY)

# --- Plot Initialization (3x2 Grid: 6 panels) ---
fig = plt.figure(figsize=(22, 14))
fig.suptitle("Passive Radar Live Dashboard", fontsize=16)

gs = gridspec.GridSpec(3, 2, figure=fig, hspace=0.4, wspace=0.3)
ax_rd = fig.add_subplot(gs[0, 0])
ax_music = fig.add_subplot(gs[0, 1], projection='3d')
ax_wave = fig.add_subplot(gs[1, 0])
ax_peak = fig.add_subplot(gs[1, 1])
ax_signal = fig.add_subplot(gs[2, 0])
ax_ukf = fig.add_subplot(gs[2, 1])


# --- Helper Functions ---
def km_formatter(x, pos):
    effective_sample_rate = SAMPLE_RATE / DECIMATION_FACTOR
    range_m = (x * C) / (2.0 * effective_sample_rate)
    return f'{range_m / 1000:.1f}'

def mhz_formatter(x, pos):
    effective_sample_rate = SAMPLE_RATE / DECIMATION_FACTOR
    doppler_freq_resolution = effective_sample_rate / DOPPLERS
    doppler_shift_hz = (x - (DOPPLERS / 2.0)) * doppler_freq_resolution
    return f'{doppler_shift_hz / 1e6:.3f}'

def latlon_to_xy_km(lat, lon, ref_lat, ref_lon):
    R = 6371.0
    x = (lon - ref_lon) * np.pi/180 * R * np.cos(ref_lat * np.pi/180)
    y = (lat - ref_lat) * np.pi/180 * R
    return x, y


# --- PLOT 1: Range-Doppler Map ---
def plot_range_doppler(ax, data, sdr_name):
    ax.clear()
    if not data:
        ax.set_title(f"Range-Doppler Map ({sdr_name}) — waiting")
        ax.text(0.5, 0.5, "Waiting for data...", ha='center', va='center', transform=ax.transAxes)
        return

    try:
        matrix = np.array(data, dtype=float)
        matrix = np.nan_to_num(matrix, nan=0.0, posinf=0.0, neginf=0.0)
        if matrix.size == 0:
            ax.set_title(f"Range-Doppler Map ({sdr_name}) — empty")
            return

        # Diagnostics: where is the max, and what is the 1D-CFAR row-max profile?
        max_idx = np.unravel_index(np.argmax(matrix), matrix.shape)
        max_r, max_d = int(max_idx[0]), int(max_idx[1])
        profile_1d = matrix.max(axis=1)
        # same logic as os_cfar_detection's threshold, for reporting only
        ax.set_title(
            f"Range-Doppler Map ({sdr_name}) — "
            f"global max @ (lag={max_r}, dop={max_d}), "
            f"bin0={profile_1d[0]:.1f}, bin12={profile_1d[min(12,len(profile_1d)-1)]:.1f}, "
            f"bin50={profile_1d[min(50,len(profile_1d)-1)]:.1f}"
        )

        matrix_db = 10 * np.log10(matrix + 1e-9)
        matrix_db = matrix_db - matrix_db.max()
        im = ax.imshow(matrix_db, aspect='auto', cmap='viridis', origin='lower',
                       vmin=-30, vmax=0,
                       extent=[0, matrix.shape[1], 0, matrix.shape[0]])
        ax.set_xlabel("Doppler (MHz)")
        ax.set_ylabel("Range (km)")
        ax.xaxis.set_major_formatter(FuncFormatter(mhz_formatter))
        ax.yaxis.set_major_formatter(FuncFormatter(km_formatter))

        if not hasattr(ax, 'colorbar_rd'):
            ax.colorbar_rd = fig.colorbar(im, ax=ax, label="Relative Power (dB)", shrink=0.8)
        else:
            ax.colorbar_rd.mappable.set_clim(vmin=-30, vmax=0)
            ax.colorbar_rd.update_normal(im)
    except Exception as e:
        ax.text(0.5, 0.5, f"Error: {e}", ha='center', va='center', transform=ax.transAxes, fontsize=8)


# --- PLOT 2: MUSIC 3D ---
def plot_music_spectrum(ax, az_spec, el_spec):
    ax.clear()
    ax.set_title("MUSIC Pseudospectrum (3D)")
    if not az_spec or not el_spec:
        ax.text2D(0.5, 0.5, "Waiting for data...", ha='center', va='center', transform=ax.transAxes)
        return
    try:
        az_arr = np.array(az_spec, dtype=float)
        el_arr = np.array(el_spec, dtype=float)
        if az_arr.max() < 1e-6 and el_arr.max() < 1e-6:
            ax.text2D(0.5, 0.5, "MUSIC disabled\n(real-data mode)",
                      ha='center', va='center', transform=ax.transAxes, fontsize=14, color='orange')
            return
        azimuths = np.arange(len(az_arr))
        elevations = np.arange(len(el_arr))
        az_grid, el_grid = np.meshgrid(azimuths, elevations)
        pseudospectrum = np.outer(el_arr, az_arr)
        pseudospectrum_db = 10 * np.log10(pseudospectrum + 1e-9)
        ax.plot_surface(az_grid, el_grid, pseudospectrum_db, cmap='viridis', rstride=5, cstride=5)
        ax.set_xlabel("\nAzimuth (deg)", linespacing=2.5)
        ax.set_ylabel("\nElevation (deg)", linespacing=2.5)
        ax.set_zlabel("Pseudospectrum (dB)")
        ax.view_init(elev=30, azim=-60)
    except Exception as e:
        ax.text2D(0.5, 0.5, f"Error: {e}", ha='center', va='center', transform=ax.transAxes, fontsize=8)


# --- PLOT 3: Active SDR Reference vs Surveillance Spectrum (FIXED) ---
def plot_raw_waveform(ax, metrics_data, sdr_index):
    ax.clear()
    ax.set_title(f"{ACTIVE_SDR_NAME} (Ser {ACTIVE_SDR_SERIAL}) — Reference vs Surveillance Spectrum")
    ax.set_xlabel("Frequency Bin")
    ax.set_ylabel("Power (dB)")
    ax.grid(True)

    if not metrics_data:
        ax.text(0.5, 0.5, "Waiting for data...", ha='center', va='center', transform=ax.transAxes)
        return

    try:
        ref_idx = sdr_index * 2
        surv_idx = sdr_index * 2 + 1

        ref_spectrum = metrics_data[ref_idx].get('spectrum', []) if len(metrics_data) > ref_idx else []
        surv_spectrum = metrics_data[surv_idx].get('spectrum', []) if len(metrics_data) > surv_idx else []

        ref_mean_db = surv_mean_db = float('nan')
        if ref_spectrum:
            ref_arr = np.array(ref_spectrum, dtype=float)
            ref_db = 10 * np.log10(ref_arr + 1e-9)
            ref_mean_db = ref_db.mean()
            ax.plot(ref_db, color='tab:blue', linewidth=1.2,
                    label=f'Ch{ref_idx+1}: Reference (Tuner A) mean={ref_mean_db:.1f} dB')
        if surv_spectrum:
            surv_arr = np.array(surv_spectrum, dtype=float)
            surv_db = 10 * np.log10(surv_arr + 1e-9)
            surv_mean_db = surv_db.mean()
            ax.plot(surv_db, color='tab:orange', linewidth=1.2,
                    label=f'Ch{surv_idx+1}: Surveillance (Tuner B) mean={surv_mean_db:.1f} dB')

        # Update the title with the means, so you can read SDR-specific SNR without a legend dive
        ax.set_title(
            f"{ACTIVE_SDR_NAME} (Ser {ACTIVE_SDR_SERIAL}) — "
            f"Ref mean={ref_mean_db:.1f} dB, Surv mean={surv_mean_db:.1f} dB"
        )

        ax.legend(fontsize='small', loc='upper right')
        max_len = max(len(ref_spectrum), len(surv_spectrum), 100)
        ax.set_xlim(0, max_len)
    except Exception as e:
        ax.text(0.5, 0.5, f"Error: {e}", ha='center', va='center', transform=ax.transAxes, fontsize=8)


# --- PLOT 4: Ambiguity Peak Tracking ---
def plot_peak_tracking(ax, ambiguity_data):
    ax.clear()
    ax.set_title(f"Ambiguity Peak Correlation — Last {PEAK_HISTORY} Frames")
    ax.set_xlabel("Frame")
    ax.set_ylabel("Peak Correlation")
    ax.grid(True)

    if ambiguity_data:
        try:
            matrix = np.array(ambiguity_data, dtype=float)
            matrix = np.nan_to_num(matrix, nan=0.0, posinf=0.0, neginf=0.0)
            peak = float(matrix.max())
            if not np.isfinite(peak):
                peak = 0.0
            peak_history.append(peak)
        except Exception as e:
            print(f"[WARN] plot_peak_tracking parse error: {e}")

    if not peak_history:
        ax.text(0.5, 0.5, "Waiting for frames...", ha='center', va='center', transform=ax.transAxes)
        return

    peaks = np.array(peak_history)
    peaks = np.nan_to_num(peaks, nan=0.0, posinf=0.0, neginf=0.0)
    peaks_plot = peaks[peaks > 0]
    if peaks_plot.size == 0:
        peaks_plot = np.zeros(1)

    ax.plot(peaks_plot, color='tab:red', linewidth=1.5)
    ax.fill_between(range(len(peaks_plot)), peaks_plot, alpha=0.3, color='tab:red')
    ax.axhline(y=0.008, color='green', linestyle='--', alpha=0.6, label='Detection threshold')
    ax.legend(fontsize='small')
    ax.set_xlim(0, max(PEAK_HISTORY, len(peaks_plot)))
    ymax = peaks_plot.max()
    if not np.isfinite(ymax) or ymax <= 0:
        ymax = 0.05
    ax.set_ylim(0, max(ymax * 1.2, 0.05))


# --- PLOT 5: Signal Quality (highlight the active SDR's two channels) ---
def plot_signal_quality(ax, metrics_data):
    ax.clear()
    ax.set_title(f"Signal Quality (dB) - {time.strftime('%H:%M:%S')}")
    if not metrics_data:
        ax.text(0.5, 0.5, "Waiting for data...", ha='center', va='center', transform=ax.transAxes)
        return
    try:
        diagnostic_data['timestamps'].append(time.time())
        cmap = plt.colormaps['tab10']

        active_a = ACTIVE_SDR_INDEX * 2
        active_b = ACTIVE_SDR_INDEX * 2 + 1

        for i, metric in enumerate(metrics_data[:MAX_CHANNELS]):
            diagnostic_data['signal_strength'][i].append(metric.get('signal_strength', 0))
            diagnostic_data['snr'][i].append(metric.get('snr', 0))
            time_vals = list(diagnostic_data['timestamps'])[-len(diagnostic_data['snr'][i]):]
            is_active = (i == active_a or i == active_b)
            lw = 2.0 if is_active else 0.8
            alpha = 1.0 if is_active else 0.30
            ch_label = f"Ch{i+1}{' ← ACTIVE SDR' if is_active else ''}"
            ax.plot(time_vals, list(diagnostic_data['signal_strength'][i]), '-',
                    color=cmap(i), linewidth=lw, alpha=alpha, label=f"Sig {ch_label}")
            ax.plot(time_vals, list(diagnostic_data['snr'][i]), '--',
                    color=cmap(i), linewidth=lw, alpha=alpha, label=f"SNR {ch_label}")

        if any(any(q) for q in diagnostic_data['snr']):
            ax.legend(fontsize='x-small', loc='upper left', ncol=2)
        ax.grid(True)
        ax.set_xlabel("Time")
        ax.set_ylabel("Power (dB)")
    except Exception as e:
        ax.text(0.5, 0.5, f"Error: {e}", ha='center', va='center', transform=ax.transAxes, fontsize=8)


# --- PLOT 6: UKF Tracks ---
def plot_ukf_tracks(ax, targets_data):
    ax.clear()
    ax.set_title("UKF Target Tracks (Top-Down View)")
    if not targets_data:
        ax.text(0.5, 0.5, "No active tracks — waiting for target",
                ha='center', va='center', transform=ax.transAxes, fontsize=12)
        ax.set_xlim(-50, 50)
        ax.set_ylim(-50, 50)
        ax.set_xlabel("X Position (km)")
        ax.set_ylabel("Y Position (km)")
        ax.grid(True)
        return
    try:
        # Use the fixed RX position as reference so the map doesn't jitter each frame
        ref_lat = 35.066052
        ref_lon = 33.541771
        all_points_km = []
        for target in targets_data:
            lat = target.get('latitude', ref_lat)
            lon = target.get('longitude', ref_lon)
            x, y = latlon_to_xy_km(lat, lon, ref_lat, ref_lon)
            all_points_km.append((x, y))

        all_points_km = np.array(all_points_km)
        # Reject points farther than 300 km from RX
        mask = np.sqrt(all_points_km[:,0]**2 + all_points_km[:,1]**2) < 300.0
        filtered = all_points_km[mask]

        if len(filtered) == 0:
            ax.text(0.5, 0.5, "No valid targets in view", ha='center', va='center', transform=ax.transAxes)
            return

        ax.scatter(filtered[:, 0], filtered[:, 1], c='blue', label=f'{len(filtered)} targets')
        ax.scatter([0], [0], c='red', marker='x', s=100, label='RX')
        ax.set_xlabel("X Position (km)")
        ax.set_ylabel("Y Position (km)")
        ax.grid(True)
        ax.set_aspect('equal', adjustable='box')
        ax.legend()
    except Exception as e:
        ax.text(0.5, 0.5, f"Error: {e}", ha='center', va='center', transform=ax.transAxes, fontsize=8)


# --- Networking Thread ---
def client_thread_func():
    global exit_flag
    while not exit_flag:
        try:
            fig.suptitle("Connecting to C Program...", color='orange', fontsize=16)
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.connect((HOST, PORT))
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 * 1024 * 1024)
                fig.suptitle(f"Connected to C Program on port {PORT}", color="green", fontsize=16)
                buffer = ""
                frames_received = 0
                while not exit_flag:
                    data = sock.recv(65536)
                    if not data:
                        break
                    buffer += data.decode('utf-8', errors='ignore')
                    while '\n' in buffer:
                        message, buffer = buffer.split('\n', 1)
                        if message:
                            try:
                                json_data = json.loads(message)
                                data_queue.append(json_data)
                                frames_received += 1
                                if frames_received % 10 == 0:
                                    print(f"[OK] Frame {frames_received} received ({len(message)} bytes), queue={len(data_queue)}")
                            except json.JSONDecodeError as e:
                                print(f"[WARN] JSON parse error (len={len(message)}): {e}")
        except Exception as e:
            print(f"Network error: {e}")
        finally:
            if not exit_flag:
                fig.suptitle(f"Connection Lost. Retrying...", color='red', fontsize=16)
                time.sleep(RECONNECT_DELAY_S)


# --- Main Update Loop ---
def update_plots(frame):
    if not data_queue:
        fig.suptitle("Waiting for data... (0 frames in queue)", color='orange', fontsize=16)
        return
    json_data = data_queue.popleft()
    fig.suptitle(f"Connected — Frames flowing (queue size = {len(data_queue)})", color='green', fontsize=16)

    plot_range_doppler(ax_rd, json_data.get("ambiguity_matrix"), ACTIVE_SDR_NAME)
    plot_music_spectrum(ax_music, json_data.get("azimuth_spectrum"), json_data.get("elevation_spectrum"))
    plot_raw_waveform(ax_wave, json_data.get("signal_metrics"), ACTIVE_SDR_INDEX)
    plot_peak_tracking(ax_peak, json_data.get("ambiguity_matrix"))
    plot_signal_quality(ax_signal, json_data.get("signal_metrics"))
    plot_ukf_tracks(ax_ukf, json_data.get("targets"))

    fig.tight_layout(rect=[0, 0, 1, 0.96])


def main():
    print("=== Passive Radar Live Dashboard ===")
    print(f"Connecting to {HOST}:{PORT}...")
    network_thread = threading.Thread(target=client_thread_func, daemon=True)
    network_thread.start()
    ani = FuncAnimation(fig, update_plots, interval=200, cache_frame_data=False)
    plt.show()
    global exit_flag
    exit_flag = True
    print("Shutting down...")


if __name__ == '__main__':
    main()