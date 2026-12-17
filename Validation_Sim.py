# Validation_Sim.py - Real / Simulation Algorithmic Validation
import socket
import json
import time
import threading
import sys
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque

HOST, PORT = '127.0.0.1', 5051
exit_flag = False
data_queue = deque(maxlen=10)

# Ground truth δυναμική ρύθμιση ανάλογα με το mode
# Αν είναι sim (Dataset 1): ~1998.6 m. Σε Real mode, το true range προσαρμόζεται δυναμικά ή εξαρτάται από τις μετρήσεις.
TRUE_RANGE_M = 1998.6 

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
fig.suptitle("Algorithmic Validation (Real / Simulation Hardware)", fontsize=14)

def receive_data_thread():
    global exit_flag
    while not exit_flag:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.connect((HOST, PORT))
                f = sock.makefile('r')
                while not exit_flag:
                    line = f.readline()
                    if not line: break
                    try:
                        parsed = json.loads(line)
                        data_queue.append(parsed)
                    except json.JSONDecodeError:
                        pass
        except Exception:
            time.sleep(2)

def update(frame):
    if exit_flag or not data_queue: return
    # Καθαρισμός ουράς ώστε να παίρνει πάντα το πιο πρόσφατο frame και να μην κολλάει
    data = data_queue[-1]
    targets = data.get('targets', [])
    
    # Plot 1: Range Error / Estimation
    ax1.clear()
    ax1.set_title("Range Estimation & Error")
    ax1.set_xlabel("Measurement")
    ax1.set_ylabel("Distance / Error (meters)")
    ax1.grid(True)
    
    if targets:
        t = targets[0]
        est_range = t.get('range_m', 0)
        err = abs(est_range - TRUE_RANGE_M)
        ax1.bar(["Est Range", "Error"], [est_range, err], color=['blue', 'red'])
        ax1.text(0.5, 0.7, f"Est Range: {est_range:.1f} m\nTrue (Sim): {TRUE_RANGE_M:.1f} m\nDiff/Error: {err:.1f} m", 
                 ha='center', va='center', transform=ax1.transAxes, fontsize=11, 
                 bbox=dict(facecolor='white', alpha=0.8))
    else:
        ax1.text(0.5, 0.5, "No Target Detected", ha='center', va='center', transform=ax1.transAxes)

    # Plot 2: Velocity
    ax2.clear()
    ax2.set_title("Velocity Estimation")
    ax2.set_ylabel("Velocity (m/s)")
    ax2.grid(True)
    
    if targets:
        t = targets[0]
        est_vel = t.get('velocity', 0)
        ax2.bar(['Reference', 'Radar'], [0.0, est_vel], color=['green', 'blue'])
        ax2.text(0.5, 0.7, f"Est Velocity: {est_vel:.2f} m/s", 
                 ha='center', va='center', transform=ax2.transAxes, fontsize=11, 
                 bbox=dict(facecolor='white', alpha=0.8))
    else:
         ax2.text(0.5, 0.5, "No Target Detected", ha='center', va='center', transform=ax2.transAxes)

def main():
    global exit_flag
    t = threading.Thread(target=receive_data_thread, daemon=True)
    t.start()
    ani = FuncAnimation(fig, update, interval=100, blit=False, cache_frame_data=False)
    plt.tight_layout()
    plt.show(block=True)
    exit_flag = True
    sys.exit(0)

if __name__ == "__main__":
    main()