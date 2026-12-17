# SDRdetectMod.py — Fully corrected version with safe f-string formatting
import matplotlib.pyplot as plt
import matplotlib.image as mpimg
from matplotlib.animation import FuncAnimation
import matplotlib.gridspec as gridspec
import socket
import json
import os
import threading
import time
from collections import deque
import sys
import keyboard
import math

# --- Configuration ---
HOST, PORT = '127.0.0.1', 5052
MAP_IMAGE = "CYMap.png"
CONFIG_FILE = "PRadar.json"
LON_LEFT, LON_RIGHT = 32.2, 34.7
LAT_BOTTOM, LAT_TOP = 34.5, 35.8
MAX_TRAIL_LENGTH = 50
DIAGNOSTIC_HISTORY = 30
RECONNECT_DELAY = 3.0
MAX_CHANNELS = 6
NUM_TARGETS = 7

# --- Global State & Setup ---
exit_flag = False
connection_active = False
data_queue = deque(maxlen=10)

plt.ion()
fig = plt.figure(figsize=(20, 8), facecolor='white')
gs = gridspec.GridSpec(3, 3, figure=fig, hspace=0.4, wspace=0.3, top=0.92, bottom=0.08, left=0.08, right=0.92)

ax1 = fig.add_subplot(gs[0:2, 0])
ax2 = fig.add_subplot(gs[0:2, 1])
ax3 = fig.add_subplot(gs[0:2, 2])
ax_signal = fig.add_subplot(gs[2, 0])
ax_spectrum = fig.add_subplot(gs[2, 1])
ax_doppler = fig.add_subplot(gs[2, 2])

diagnostic_data = {
    'timestamps': deque(maxlen=DIAGNOSTIC_HISTORY),
    'signal_strength': [deque(maxlen=DIAGNOSTIC_HISTORY) for _ in range(MAX_CHANNELS)],
    'snr': [deque(maxlen=DIAGNOSTIC_HISTORY) for _ in range(MAX_CHANNELS)],
}
target_trails = [[deque(maxlen=MAX_TRAIL_LENGTH) for _ in range(NUM_TARGETS)] for _ in range(3)]

if os.path.exists(CONFIG_FILE):
    with open(CONFIG_FILE) as f:
        config = json.load(f)
    transmitters = config.get("transmitters", [])
    sdr_pos = config.get("sdr_position", {"lat": 35.066, "lon": 33.541})
else:
    transmitters = [
        {"freq": 634.0, "lat": 35.381745, "lon": 33.882698},
        {"freq": 506.0, "lat": 35.319489, "lon": 33.161260},
        {"freq": 586.0, "lat": 34.914564, "lon": 32.882091}
    ]
    sdr_pos = {"lat": 35.066052, "lon": 33.541771}

map_axes = [ax1, ax2, ax3]
script_dir = os.path.dirname(os.path.abspath(__file__))
absolute_map_path = os.path.join(script_dir, MAP_IMAGE)

for i, ax in enumerate(map_axes):
    tx = transmitters[i] if i < len(transmitters) else {"freq": 500.0, "lat": 35.0, "lon": 33.0}
    ax.set_title(f"SDR{i+1} - {tx['freq']:.1f} MHz")
    ax.set_xlim(LON_LEFT, LON_RIGHT)
    ax.set_ylim(LAT_BOTTOM, LAT_TOP)
    ax.grid(True)
    if os.path.exists(absolute_map_path):
        img = mpimg.imread(absolute_map_path)
        ax.imshow(img, extent=[LON_LEFT, LON_RIGHT, LAT_BOTTOM, LAT_TOP], aspect='equal')
    ax.plot(tx["lon"], tx["lat"], 'b^', markersize=6, label=f"TX {tx['freq']:.1f} MHz")
    ax.plot(sdr_pos["lon"], sdr_pos["lat"], 'bs', markersize=5, label='SDR Receiver')
    ax.legend(fontsize='small')

ax_signal.set_title("Signal Quality (dB)")
ax_signal.grid(True)
ax_spectrum.set_title("Frequency Spectrum")
ax_spectrum.grid(True)
ax_doppler.set_title("Doppler Shift (m/s)")
ax_doppler.grid(True)

TARGET_COLORS = ['r', 'g', 'b', 'm', 'c', 'y', 'k']
target_dots = [[ax.plot([], [], 'o', color=c, markersize=6, alpha=0.8)[0] for c in TARGET_COLORS] for ax in map_axes]
target_labels = [[ax.text(0, 0, '', fontsize=7, color='white', bbox=dict(facecolor='black', alpha=0.6, pad=1)) for _ in range(NUM_TARGETS)] for ax in map_axes]
trail_lines = [[ax.plot([], [], '-', color=c, alpha=0.6, linewidth=1.5)[0] for c in TARGET_COLORS] for ax in map_axes]

def quit_program():
    global exit_flag
    exit_flag = True

try:
    keyboard.add_hotkey('q', quit_program)
except Exception:
    pass

def receive_data_thread():
    global connection_active
    while not exit_flag:
        try:
            fig.suptitle(f"Connecting to C Program on port {PORT}...", color='orange')
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.connect((HOST, PORT))
                connection_active = True
                print(f"[CLIENT] Connected to C Program on port {PORT}!")
                fig.suptitle("Connected - Receiving Data", color="green")
                f = sock.makefile('r')
                while not exit_flag:
                    line = f.readline()
                    if not line:
                        print("[WARN] Connection closed by server.")
                        break
                    try:
                        data = json.loads(line)
                        data_queue.append(data)
                    except json.JSONDecodeError:
                        pass
        except Exception:
            pass
        finally:
            connection_active = False
            if not exit_flag:
                fig.suptitle(f"Connection Lost. Retrying in {RECONNECT_DELAY}s...", color='red')
                time.sleep(RECONNECT_DELAY)
    print("[CLIENT] Data thread terminated.")

def _safe_float(val, default=None):
    """Safely convert JSON value to float. Returns default if None/NaN/invalid."""
    if val is None:
        return default
    try:
        f = float(val)
        if math.isnan(f) or math.isinf(f):
            return default
        return f
    except (ValueError, TypeError):
        return default

def update(frame):
    if exit_flag or not data_queue:
        return []

    data = data_queue[-1]
    
    if data.get('signal_metrics'):
        metrics = data['signal_metrics']
        diagnostic_data['timestamps'].append(time.time())
        colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd', '#8c564b']
        ax_signal.clear()
        ax_signal.set_title(f"Signal Quality (dB) - {time.strftime('%H:%M:%S')}")
        for i, metric in enumerate(metrics[:MAX_CHANNELS]):
            diagnostic_data['signal_strength'][i].append(metric.get('signal_strength', 0))
            diagnostic_data['snr'][i].append(metric.get('snr', 0))
            time_vals = list(diagnostic_data['timestamps'])[-len(diagnostic_data['snr'][i]):]
            ax_signal.plot(time_vals, list(diagnostic_data['signal_strength'][i]), '-', color=colors[i], label=f"Sig Ch{i+1}")
            ax_signal.plot(time_vals, list(diagnostic_data['snr'][i]), '--', color=colors[i], label=f"SNR Ch{i+1}")
        ax_signal.legend(fontsize='small', loc='upper left')
        ax_signal.grid(True)
        
        ax_spectrum.clear()
        ax_spectrum.set_title(f"Frequency Spectrum - {time.strftime('%H:%M:%S')}")
        for i, metric in enumerate(metrics[:MAX_CHANNELS]):
            spectrum_data = metric.get('spectrum', [])
            if spectrum_data:
                 ax_spectrum.plot(spectrum_data, color=colors[i], label=f"Ch {i+1}")
        ax_spectrum.legend(fontsize='small')
        ax_spectrum.grid(True)

    all_targets = data.get('targets', [])

    for sdr_idx in range(3):
        for i in range(NUM_TARGETS):
            target_dots[sdr_idx][i].set_data([], [])
            target_labels[sdr_idx][i].set_text('')
            trail_lines[sdr_idx][i].set_data([], [])

        for i, target in enumerate(all_targets[:NUM_TARGETS]):
            try:
                lat = _safe_float(target.get('latitude'))
                lon = _safe_float(target.get('longitude'))
                if lat is None or lon is None:
                    continue

                velocity = _safe_float(target.get('velocity'), 0.0)
                if velocity is None:
                    velocity = 0.0
                if abs(velocity) < 0.1:
                    continue

                alt = _safe_float(target.get('altitude'))
                
                label_text = f" {velocity:.1f} m/s"
                if alt is not None and alt > 0:
                    label_text += f"\n {alt:.0f}m (3D)"
                    
                target_dots[sdr_idx][i].set_data([lon], [lat])
                target_labels[sdr_idx][i].set_text(label_text)
                target_labels[sdr_idx][i].set_position((lon, lat))
                
                target_trails[sdr_idx][i].append((lon, lat))
                if len(target_trails[sdr_idx][i]) > 1:
                    trail_x, trail_y = zip(*target_trails[sdr_idx][i])
                    trail_lines[sdr_idx][i].set_data(trail_x, trail_y)
                    
            except (KeyError, ValueError, TypeError):
                continue

    # --- Doppler Plot (SAFE) ---
    ax_doppler.clear()
    ax_doppler.set_title(f"Doppler Shift (m/s) - {time.strftime('%H:%M:%S')}")
    ax_doppler.grid(True)
    ax_doppler.set_xlabel("Target Index")
    ax_doppler.set_ylabel("Velocity (m/s)")
    
    valid_labels = []
    valid_velocities = []
    
    for i, target in enumerate(all_targets[:NUM_TARGETS]):
        # FIX: use _safe_float; None/NaN is skipped, not passed to math.isnan
        v = _safe_float(target.get('velocity'))
        if v is None or abs(v) < 0.1:
            continue
        valid_labels.append(f"T{i+1}")
        valid_velocities.append(v)
        
    if valid_velocities:
        ax_doppler.bar(valid_labels, valid_velocities)
    else:
        ax_doppler.text(0.5, 0.5, "Waiting for velocity...", ha='center', va='center')
    return []

def main():
    print("=== SDRdetectMod - Multi-SDR Radar Visualizer ===")
    print(f"Connecting to C Server on port {PORT}...")
    print("Press 'q' to quit at any time.")

    client_thread = threading.Thread(target=receive_data_thread, daemon=True)
    client_thread.start()
    
    ani = FuncAnimation(fig, update, interval=200, blit=False, cache_frame_data=False)
    plt.show(block=True)
    
    global exit_flag
    exit_flag = True
    print("Shutting down...")
    client_thread.join(timeout=1.0)
    sys.exit(0)

if __name__ == "__main__":
    main()