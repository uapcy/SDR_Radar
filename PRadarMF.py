# PRadarM.py — Reordered Plots
import socket
import json
import threading
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import matplotlib.image as mpimg
import matplotlib.animation as animation
from collections import deque
import sys
import time
import keyboard
from datetime import datetime

# === SETTINGS ===
HOST, PORT = '127.0.0.1', 5052
MAP_IMAGE = "CYMap.png"
RECONNECT_DELAY = 3.0
UPDATE_INTERVAL_MS = 100
HISTORY_LENGTH = 100
DATA_TIMEOUT = 1.0

# --- UNCHANGED SETTINGS ---
TARGET_COLORS = ['r', 'g', 'b', 'm', 'c', 'y', 'k']
LON_LEFT, LON_RIGHT = 32.2, 34.7
LAT_BOTTOM, LAT_TOP = 34.5, 35.8

# === GLOBAL STATE & DATA QUEUES ===
latest_data = deque(maxlen=1)
position_history = deque(maxlen=HISTORY_LENGTH)
velocity_history = deque(maxlen=HISTORY_LENGTH)
altitude_history = deque(maxlen=HISTORY_LENGTH)
confidence_history = deque(maxlen=HISTORY_LENGTH)
azimuth_history = deque(maxlen=HISTORY_LENGTH)
connection_active = False
exit_flag = False

# === MATPLOTLIB SETUP ---
fig = plt.figure(figsize=(16, 10))
gs = plt.GridSpec(4, 3, figure=fig)
ax_map = fig.add_subplot(gs[:, :2])

# --- MODIFIED: Swapped grid positions for Azimuth and Confidence ---
ax_vel = fig.add_subplot(gs[0, 2])
ax_alt = fig.add_subplot(gs[1, 2])
ax_azi = fig.add_subplot(gs[2, 2]) # Azimuth is now the 3rd plot
ax_conf = fig.add_subplot(gs[3, 2])# Confidence is now the 4th plot
# --- END MODIFICATION ---

# Status notes
no_target_note = ax_map.text(33.7, 34.9, "", fontsize=12, color='red', fontweight='bold')
no_data_note = ax_map.text(33.7, 34.7, "Connected - invalid data received", fontsize=12, fontweight='bold', color='red', visible=False)
new_data_note = ax_map.text(33.7, 34.7, "New data received!", fontsize=12, fontweight='bold', color='green', visible=False)
timestamp_note = ax_map.text(33.7, 34.65, "", fontsize=10, color='green', visible=False)

# Blinking control
last_blink_toggle = time.time()
blink_state = False
last_data_time = 0
last_data_timestamp = ""

# --- MODIFIED: Reordered the titles to match the new axes ---
for ax, title in zip([ax_vel, ax_alt, ax_azi, ax_conf], ["Velocity (km/h)", "Altitude (m)", "Azimuth (°)", "Confidence (%)"]):
# --- END MODIFICATION ---
    ax.set_title(title)
    ax.grid(True)
    if title == "Confidence (%)": ax.set_ylim(0, 100)
    if title == "Azimuth (°)": ax.set_ylim(0, 360)


# (The map loading and setup code remains the same)
try:
    img = mpimg.imread(MAP_IMAGE)
    ax_map.imshow(img, extent=[LON_LEFT, LON_RIGHT, LAT_BOTTOM, LAT_TOP])
    with open("PRadar.json") as f:
        config = json.load(f)
        tx_colors = ['darkorange', 'darkgreen', 'gold']
        for i, tx in enumerate(config["transmitters"]):
            lon, lat, freq = tx["lon"], tx["lat"], tx["freq"]
            color = tx_colors[i % len(tx_colors)]
            ax_map.plot(lon, lat, marker='^', color=color, markersize=12, label=f'TX {freq:.1f} MHz')
            ax_map.text(lon + 0.03, lat + 0.03, f'{freq:.1f} MHz',
                      color='black', fontsize=10, weight='bold',
                      bbox=dict(facecolor='white', edgecolor='gray', pad=2, alpha=0.8))
        sdr = config["sdr_position"]
        ax_map.plot(sdr["lon"], sdr["lat"], 'bs', markersize=12, label='SDR Receiver')
        ax_map.legend(loc='upper right')
except Exception as e:
    print(f"⚠️ Error loading map/config: {str(e)}")

ax_map.set_xlim(LON_LEFT, LON_RIGHT)
ax_map.set_ylim(LAT_BOTTOM, LAT_TOP)
ax_map.set_xlabel("Longitude")
ax_map.set_ylabel("Latitude")
ax_map.set_title("Passive Radar Target Tracking")

# Visualization elements
trail_line, = ax_map.plot([], [], 'r-', linewidth=2, alpha=0.7)
velocity_line, = ax_vel.plot([], [], 'b-')
altitude_line, = ax_alt.plot([], [], 'g-')
confidence_line, = ax_conf.plot([], [], 'm-')
azimuth_line, = ax_azi.plot([], [], 'c-')
target_dots = [ax_map.plot([], [], marker='o', color=c, markersize=10)[0] for c in TARGET_COLORS]
target_labels = [ax_map.text(0, 0, '', fontsize=9, color='black') for _ in range(len(target_dots))]


# (The client_connection_thread remains the same)
def client_connection_thread():
    global connection_active, last_data_time, last_data_timestamp
    while not exit_flag:
        try:
            fig.suptitle("Connecting to C Program...", color='orange')
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.connect((HOST, PORT))
                connection_active = True
                fig.suptitle("Connected - Waiting for Data", color="green")
                f = sock.makefile('r')
                while not exit_flag:
                    line = f.readline()
                    if not line: break
                    try:
                        latest_data.append(json.loads(line))
                    except json.JSONDecodeError:
                        continue
        except Exception:
            pass
        finally:
            connection_active = False
            last_data_time = 0
            if not exit_flag:
                fig.suptitle(f"Connection Lost. Retrying...", color='red')
                time.sleep(RECONNECT_DELAY)

# === MAIN UPDATE FUNCTION ===
def update(frame):
    global blink_state, last_blink_toggle, last_data_time, last_data_timestamp

    # (Blinking and data status logic remains the same)
    current_time = time.time()
    if current_time - last_blink_toggle >= 0.5:
        blink_state = not blink_state
        last_blink_toggle = current_time
    no_data_note.set_visible(False)
    new_data_note.set_visible(False)
    timestamp_note.set_visible(False)
    no_target_note.set_text("")
    receiving_data = False
    if connection_active and latest_data:
        current_timestamp = latest_data[-1].get("timestamp", "")
        if current_timestamp and current_timestamp != last_data_timestamp:
            last_data_time = current_time
            last_data_timestamp = current_timestamp
        receiving_data = (current_time - last_data_time) <= DATA_TIMEOUT
    if not connection_active or not receiving_data:
        no_data_note.set_visible(blink_state)
    else:
        new_data_note.set_visible(blink_state)
        timestamp_note.set_text(datetime.now().strftime("%H:%M:%S"))
        timestamp_note.set_visible(blink_state)

    all_targets = []
    if receiving_data:
        data = latest_data[-1]
        all_targets.extend(data.get("targets", [])) # Use the same key as RadarLogger
        
    if not receiving_data:
        no_target_note.set_text("⚠ SDR data failure")
    elif not all_targets:
        no_target_note.set_text("⚠ No targets detected")
    else:
        # (Target plotting on map remains the same)
        for dot in target_dots: dot.set_data([], [])
        for label in target_labels: label.set_text("")
        trail_line.set_data([], [])
        position_history.clear(); velocity_history.clear(); altitude_history.clear(); confidence_history.clear();
        azimuth_history.clear()

        latlon = [(t.get("latitude",0), t.get("longitude",0)) for t in all_targets]
        for i, (lat, lon) in enumerate(latlon):
            if i >= len(target_dots): break
            target_dots[i].set_data([lon], [lat])
            target_labels[i].set_position((lon, lat))
            target_labels[i].set_text(f"T{i+1}")
            position_history.append((lon, lat))
        if len(position_history) > 1:
            trail_line.set_data(*zip(*position_history))
        else:
            trail_line.set_data([], [])

        for target in all_targets:
            for key, hist, scale in [
                ("velocity", velocity_history, 3.6),
                ("altitude", altitude_history, 1),
                ("confidence", confidence_history, 100),
                ("azimuth", azimuth_history, 1)]:
                if key in target:
                    hist.append(target[key] * scale)

        velocity_line.set_data(range(len(velocity_history)), velocity_history)
        altitude_line.set_data(range(len(altitude_history)), altitude_history)
        confidence_line.set_data(range(len(confidence_history)), confidence_history)
        azimuth_line.set_data(range(len(azimuth_history)), azimuth_history)
        
        # --- MODIFIED: Reordered the axes in the rescaling loop ---
        for ax in [ax_vel, ax_alt, ax_azi, ax_conf]:
        # --- END MODIFICATION ---
            ax.relim()
            ax.autoscale_view()

    # --- MODIFIED: Reordered to match artists to axes ---
    return target_dots + target_labels + [trail_line, velocity_line, altitude_line,
           confidence_line, azimuth_line, no_target_note, no_data_note, new_data_note, timestamp_note]
    # --- END MODIFICATION ---

# (Program control and main execution remains the same)
def quit_program():
    global exit_flag
    exit_flag = True
    plt.close('all')
    sys.exit(0)

def on_key(event):
    if event.key.lower() == 'q':
        quit_program()

if __name__ == "__main__":
    fig.canvas.mpl_connect('key_press_event', on_key)
    try:
        keyboard.add_hotkey('q', quit_program)
    except Exception: pass
    threading.Thread(target=client_connection_thread, daemon=True).start()
    ani = animation.FuncAnimation(fig, update, interval=UPDATE_INTERVAL_MS, blit=True)
    plt.tight_layout(rect=[0, 0.03, 1, 0.95])
    plt.show()
    quit_program()