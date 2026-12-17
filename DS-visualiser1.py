import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import matplotlib.gridspec as gridspec
import socket
import json
import threading
import time
from collections import deque
import numpy as np

# Configuration
HOST, PORT = '127.0.0.1', 5053
RECONNECT_DELAY = 3.0
SAMPLE_RATE = 6000000.0
SPEED_OF_LIGHT = 299792458.0
DOPPLER_BINS = 64
RANGE_BINS = 256
MAX_DEVICES = 3

# Calculate plot extents
max_range_m = (RANGE_BINS / SAMPLE_RATE) * SPEED_OF_LIGHT / 2.0  # Divided by 2 for round-trip
max_range_km = max_range_m / 1000.0
max_doppler_hz = SAMPLE_RATE / 2.0

# Global state
exit_flag = False
data_queue = deque(maxlen=10)
current_data = None

# Plot setup
plt.style.use('seaborn-v0_8-darkgrid')
fig = plt.figure(figsize=(18, 16))
fig.suptitle("Connecting...", color='orange', fontsize=16)
gs = gridspec.GridSpec(3, 2, figure=fig, hspace=0.5, wspace=0.3)

# Create all axes
ax_ambiguity = fig.add_subplot(gs[0, 0])
ax_music = fig.add_subplot(gs[0, 1])
# Changed this to Combined System Detections plot (from Four-Modes.py)
ax_combined = fig.add_subplot(gs[1, 0], projection='polar')
ax_ukf = fig.add_subplot(gs[1, 1])
ax_range_profile = fig.add_subplot(gs[2, 0])
ax_doppler_profile = fig.add_subplot(gs[2, 1])

# Initialize plots with better defaults
ambiguity_map_img = ax_ambiguity.imshow(
    np.zeros((RANGE_BINS, DOPPLER_BINS)),  # Note the order change
    cmap='jet', 
    aspect='auto', 
    origin='lower',
    extent=[-max_doppler_hz, max_doppler_hz, 0, max_range_km]
)
fig.colorbar(ambiguity_map_img, ax=ax_ambiguity, label='Correlation')
ax_ambiguity.set_xlabel('Doppler (Hz)')
ax_ambiguity.set_ylabel('Range (km)')

music_az_line, = ax_music.plot([], [], label='Azimuth')
music_el_line, = ax_music.plot([], [], label='Elevation')
ax_music.legend()
ax_music.set_title('MUSIC Spectrum')
ax_music.set_xlabel('Angle (deg)')
ax_music.set_ylabel('Power')

# Combined System Detections plot (modified from Four-Modes.py)
combined_beam_line, = ax_combined.plot([], [], color='cyan', lw=2, label='Est. Azimuth')
combined_targets_scatter = ax_combined.scatter([], [], c='red', s=50, label='Targets')
ax_combined.set_title('Combined System Detections')
ax_combined.set_theta_zero_location('N')
ax_combined.set_theta_direction(-1)
ax_combined.set_ylim(0, RANGE_BINS)  # Set radial limit to max range bins
ax_combined.legend(loc='upper right', bbox_to_anchor=(1.3, 1.1))

# UKF plot (velocities)
ukf_bars = ax_ukf.bar(range(MAX_DEVICES), [0]*MAX_DEVICES)
ax_ukf.set_title('Target Velocities')
ax_ukf.set_ylabel('Velocity (m/s)')
ax_ukf.set_xticks(range(MAX_DEVICES))
ax_ukf.set_xticklabels([f'SDR {i+1}' for i in range(MAX_DEVICES)])
ax_ukf.set_ylim(0, 100)  # Initial velocity limit

# Range profile plot
range_profile_line, = ax_range_profile.plot([], [], 'b-')
ax_range_profile.set_title('Range Profile')
ax_range_profile.set_xlabel('Range (km)')
ax_range_profile.set_ylabel('Power')
ax_range_profile.set_xlim(0, max_range_km)
ax_range_profile.grid(True)

# Doppler profile plot
doppler_profile_line, = ax_doppler_profile.plot([], [], 'g-')
ax_doppler_profile.set_title('Doppler Profile')
ax_doppler_profile.set_xlabel('Doppler (Hz)')
ax_doppler_profile.set_ylabel('Power')
ax_doppler_profile.set_xlim(-max_doppler_hz, max_doppler_hz)
ax_doppler_profile.grid(True)

# Networking thread
def client_thread_func():
    global current_data
    while not exit_flag:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.connect((HOST, PORT))
                fig.suptitle(f"Connected to port {PORT}", color="green", fontsize=16)
                f = sock.makefile('r')
                while not exit_flag:
                    line = f.readline()
                    if not line: break
                    try:
                        data = json.loads(line)
                        current_data = data
                        data_queue.append(data)
                        print("Data keys:", data.keys())  # Debug print
                    except json.JSONDecodeError:
                        continue
        except Exception as e:
            print(f"Connection error: {e}")
            if not exit_flag:
                time.sleep(RECONNECT_DELAY)

# Plot update functions (unchanged for working plots)
def update_ambiguity_plot(data):
    matrix = data.get('ambiguity_matrix', [])
    if matrix and len(matrix) == RANGE_BINS and all(len(row) == DOPPLER_BINS for row in matrix):
        matrix = np.array(matrix, dtype=np.float32)
        ambiguity_map_img.set_data(matrix.T)
        ambiguity_map_img.set_clim(vmin=np.min(matrix), vmax=np.max(matrix))

def update_music_plot(data):
    az_spec = data.get('azimuth_spectrum', [])
    el_spec = data.get('elevation_spectrum', [])
    if az_spec: 
        music_az_line.set_data(np.arange(len(az_spec)), az_spec)
    if el_spec: 
        music_el_line.set_data(np.arange(len(el_spec)), el_spec)
    ax_music.relim()
    ax_music.autoscale_view()

# Modified plot update functions for lower plots
def update_range_profile(data):
    # Create synthetic range profile from ambiguity matrix if not available
    matrix = data.get('ambiguity_matrix', [])
    if matrix and len(matrix) == RANGE_BINS and all(len(row) == DOPPLER_BINS for row in matrix):
        rp_data = np.max(matrix, axis=1)  # Take max along Doppler axis
        x_axis = np.linspace(0, max_range_km, RANGE_BINS)
        range_profile_line.set_data(x_axis, rp_data)
        ax_range_profile.relim()
        ax_range_profile.autoscale_view()
        ax_range_profile.set_ylim(np.min(rp_data), np.max(rp_data)*1.1)

def update_doppler_profile(data):
    # Create synthetic Doppler profile from ambiguity matrix if not available
    matrix = data.get('ambiguity_matrix', [])
    if matrix and len(matrix) == RANGE_BINS and all(len(row) == DOPPLER_BINS for row in matrix):
        dp_data = np.max(matrix, axis=0)  # Take max along Range axis
        x_axis = np.linspace(-max_doppler_hz, max_doppler_hz, DOPPLER_BINS)
        doppler_profile_line.set_data(x_axis, dp_data)
        ax_doppler_profile.relim()
        ax_doppler_profile.autoscale_view()
        ax_doppler_profile.set_ylim(np.min(dp_data), np.max(dp_data)*1.1)

def update_combined_plot(data):
    """Updates the polar radar scope with proper target visualization."""
    azimuth_deg = data.get('estimated_azimuth', 0)
    azimuth_rad = np.deg2rad(azimuth_deg)
    
    combined_beam_line.set_data([azimuth_rad, azimuth_rad], [0, RANGE_BINS])
    
    all_ranges = []
    for i in range(MAX_DEVICES):
        sdr_key = f"sdr{i+1}"
        targets = data.get(sdr_key, [])
        for target in targets:
            all_ranges.append(target.get('range_bin', 0))

    if all_ranges:
        angles = [azimuth_rad] * len(all_ranges)
        combined_targets_scatter.set_offsets(np.c_[angles, all_ranges])
    else:
        combined_targets_scatter.set_offsets(np.empty((0, 2)))

def update_ukf_plot(data):
    velocities = [0] * MAX_DEVICES
    if 'targets' in data:
        for i, target in enumerate(data['targets'][:MAX_DEVICES]):
            velocities[i] = target.get('velocity', 0)
    
    for bar, height in zip(ukf_bars, velocities):
        bar.set_height(height)
    ax_ukf.relim()
    ax_ukf.autoscale_view()
    ax_ukf.set_ylim(0, max(10, max(velocities)*1.1))

def update(frame):
    global current_data
    if current_data is None:
        return
    
    try:
        update_ambiguity_plot(current_data)
        update_music_plot(current_data)
        update_combined_plot(current_data)
        update_ukf_plot(current_data)
        update_range_profile(current_data)
        update_doppler_profile(current_data)
    except Exception as e:
        print(f"Plot update error: {e}")

def main():
    client_thread = threading.Thread(target=client_thread_func, daemon=True)
    client_thread.start()
    
    ani = FuncAnimation(fig, update, interval=100)
    
    try:
        plt.subplots_adjust(left=0.05, right=0.95, top=0.95, bottom=0.05, hspace=0.4, wspace=0.3)
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        global exit_flag
        exit_flag = True
        client_thread.join()

if __name__ == "__main__":
    main()