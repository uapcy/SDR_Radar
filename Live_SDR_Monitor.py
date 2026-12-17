import socket
import json
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
import threading
import time

# --- CONFIGURATION ---
HOST = '127.0.0.1'
PORT = 5051  # CHANGED to the main radar port
MAX_CHANNELS = 6
HISTORY = 150

# --- Global State ---
data_queue = deque(maxlen=2)
signal_history = [deque(maxlen=HISTORY) for _ in range(MAX_CHANNELS)]
exit_flag = False

# --- Networking Thread ---
def client_thread():
    global exit_flag
    while not exit_flag:
        try:
            print(f"Connecting to {HOST}:{PORT}...")
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.connect((HOST, PORT))
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 * 1024 * 1024)
                print("Connected! Waiting for data...")
                
                buffer = ""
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
                            except json.JSONDecodeError:
                                pass
        except Exception as e:
            print(f"Network Error: {e}")
            time.sleep(2)

# --- Plot Setup ---
fig, axs = plt.subplots(3, 2, figsize=(16, 12))
fig.suptitle("Live SDR Hardware Monitor (Port 5051)", fontsize=16, fontweight='bold')

sdr_names = ["SDR 1 (634 MHz)", "SDR 2 (506 MHz)", "SDR 3 (586 MHz)"]
colors = ['tab:blue', 'tab:orange']

lines_spec = []
lines_time = []

for i in range(3):
    # --- Column 1: Signal Quality ---
    ax_time = axs[i, 0]
    ax_time.set_title(f"{sdr_names[i]} - Signal Quality", fontsize=12)
    ax_time.set_ylabel("Power (dB)")
    ax_time.set_xlabel("Frame")
    ax_time.grid(True)
    ax_time.set_ylim(-90, 20)
    ax_time.set_xlim(0, HISTORY)
    
    l_ref_time, = ax_time.plot([], [], color=colors[0], label="Reference", linewidth=1.2)
    l_surv_time, = ax_time.plot([], [], color=colors[1], label="Surveillance", linewidth=1.2)
    ax_time.legend(loc='upper right', fontsize=8)
    lines_time.append((l_ref_time, l_surv_time))

    # --- Column 2: Spectrum ---
    ax_spec = axs[i, 1]
    ax_spec.set_title(f"{sdr_names[i]} - Spectrum", fontsize=12)
    ax_spec.set_ylabel("Power (dB)")
    ax_spec.set_xlabel("Frequency Bin")
    ax_spec.grid(True)
    ax_spec.set_ylim(-100, 30)
    ax_spec.set_xlim(0, 512)
    
    l_ref_spec, = ax_spec.plot([], [], color=colors[0], label="Reference", linewidth=1.2)
    l_surv_spec, = ax_spec.plot([], [], color=colors[1], label="Surveillance", linewidth=1.2)
    ax_spec.legend(loc='upper right', fontsize=8)
    lines_spec.append((l_ref_spec, l_surv_spec))

fig.tight_layout(rect=[0, 0.03, 1, 0.95])

# --- Animation Update ---
def update(frame):
    if not data_queue:
        return

    json_data = data_queue.popleft()
    metrics = json_data.get("signal_metrics")
    
    if not metrics or len(metrics) < MAX_CHANNELS:
        return

    for i in range(3):
        ch_ref = i * 2
        ch_surv = i * 2 + 1

        # --- Update Signal Quality ---
        sig_ref = metrics[ch_ref].get("signal_strength", -90)
        sig_surv = metrics[ch_surv].get("signal_strength", -90)
        
        signal_history[ch_ref].append(sig_ref)
        signal_history[ch_surv].append(sig_surv)
        
        lines_time[i][0].set_data(np.arange(len(signal_history[ch_ref])), list(signal_history[ch_ref]))
        lines_time[i][1].set_data(np.arange(len(signal_history[ch_surv])), list(signal_history[ch_surv]))

        # --- Update Spectrum ---
        spec_ref = metrics[ch_ref].get("spectrum", [])
        spec_surv = metrics[ch_surv].get("spectrum", [])
        
        if spec_ref:
            spec_ref_db = 10 * np.log10(np.array(spec_ref) + 1e-9)
            lines_spec[i][0].set_data(np.arange(len(spec_ref_db)), spec_ref_db)
            
        if spec_surv:
            spec_surv_db = 10 * np.log10(np.array(spec_surv) + 1e-9)
            lines_spec[i][1].set_data(np.arange(len(spec_surv_db)), spec_surv_db)

# --- Main ---
if __name__ == '__main__':
    net_thread = threading.Thread(target=client_thread, daemon=True)
    net_thread.start()
    
    ani = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        exit_flag = True