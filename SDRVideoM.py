import os
import json
import matplotlib.pyplot as plt
from matplotlib import gridspec
import matplotlib.image as mpimg
import matplotlib.patheffects as pe
import imageio.v2 as imageio
import tempfile
import numpy as np

# Configuration
RECORDINGS_DIR = "recordings"
MAP_IMAGE = "CYMap.png"
# --- FIX 1 of 2: Use the correct configuration file name ---
PRADAR_JSON = "mod.json"
# --- END OF FIX 1 ---
LON_LEFT, LON_RIGHT = 32.2, 34.7
LAT_BOTTOM, LAT_TOP = 34.5, 35.8
MAX_TARGETS = 10
VIDEO_SIZE = (1600, 900)  # Dimensions divisible by 2 for H.2
def get_color(index):
    colors = ['r', 'g', 'b', 'c', 'm', 'y', 'orange', 'purple', 'pink', 'lime']
    return colors[index % len(colors)]

def list_events():
    return sorted(
        [f for f in os.listdir(RECORDINGS_DIR) if f.endswith(".json")],
        key=lambda x: os.path.getmtime(os.path.join(RECORDINGS_DIR, x)),
        reverse=True
    )

def choose_event():
    events = list_events()
    if not events:
        print("[ERROR] No event files found.")
        return None
    print("\nAvailable recorded events:")
    for i, file in enumerate(events):
        print(f"  [{i}] {file}")
    while True:
        try:
            choice = input("Select an event number to play (or 'q' to quit): ").strip()
            if choice.lower() == 'q':
                return None
            index = int(choice)
            if 0 <= index < len(events):
                return os.path.join(RECORDINGS_DIR, events[index])
        except:
            pass
        print("Invalid choice. Try again.")

def extract_frames(data):
    frames = []
    for frame in data:
        all_targets = frame.get("sdr1", []) + frame.get("sdr2", []) + frame.get("sdr3", [])
        timestamp = frame.get("timestamp", "unknown")
        frames.append((timestamp, all_targets[:MAX_TARGETS]))
    return frames

def load_tx_rx():
    try:
        with open(PRADAR_JSON, "r") as f:
            config = json.load(f)
        return config.get("transmitters", []), config.get("sdr_position", {})
    except Exception as e:
        print(f"[WARN] Failed to load {PRADAR_JSON}: {e}")
        return [], {}

def summarize_event(frames):
    timestamps = [ts for ts, _ in frames if ts != "unknown"]
    total_targets = sum(len(targets) for _, targets in frames)
    print("\n=== Event Summary ===")
    print(f"Frames: {len(frames)}")
    print(f"Total targets (capped to 10 per frame): {total_targets}")
    if timestamps:
        print(f"Timestamps: {timestamps[0]} → {timestamps[-1]}")
    print("======================")

def get_playback_duration():
    while True:
        try:
            secs = int(input("\nEnter playback duration in seconds: ").strip())
            if secs > 0:
                return secs
        except:
            pass
        print("Invalid input. Please enter a positive number.")

def create_figure(with_side_plots=True, fixed_size=False):
    fig = plt.figure(figsize=(16, 9))
    gs = gridspec.GridSpec(3, 3, figure=fig)
    ax_map = fig.add_subplot(gs[:, :2])
    ax_vel = fig.add_subplot(gs[0, 2])
    ax_head = fig.add_subplot(gs[1, 2])
    ax_alt = fig.add_subplot(gs[2, 2])
    for ax, title in zip([ax_vel, ax_head, ax_alt], 
                         ["Velocity (km/h)", "Heading (°)", "Altitude (m)"]):
        ax.set_title(title)
        ax.grid(True)
        ax.set_xlabel("Frame")
    return fig, ax_map, ax_vel, ax_head, ax_alt

def setup_map(ax_map):
    lat_span = LAT_TOP - LAT_BOTTOM
    lon_center = (LON_LEFT + LON_RIGHT) / 2
    lat_center = (LAT_BOTTOM + LAT_TOP) / 2
    ax_map.set_aspect(1 / np.cos(np.radians(lat_center)))
    ax_map.set_xlim(LON_LEFT, LON_RIGHT)
    ax_map.set_ylim(LAT_BOTTOM, LAT_TOP)
    ax_map.set_xlabel("Longitude")
    ax_map.set_ylabel("Latitude")
    ax_map.set_title("Passive Radar Target Tracking")
    ax_map.grid(True)
    if os.path.exists(MAP_IMAGE):
        img = mpimg.imread(MAP_IMAGE)
        ax_map.imshow(img, extent=[LON_LEFT, LON_RIGHT, LAT_BOTTOM, LAT_TOP], aspect="auto")
    tx_list, sdr_pos = load_tx_rx()
    if sdr_pos:
        ax_map.plot(sdr_pos["lon"], sdr_pos["lat"], marker="s", color="green", markersize=8, linestyle='None')
        ax_map.text(sdr_pos["lon"], sdr_pos["lat"] + 0.01, "RX", fontsize=7, color="green", ha="center",
                  path_effects=[pe.withStroke(linewidth=3, foreground='black')])
    for tx in tx_list:
        ax_map.plot(tx["lon"], tx["lat"], marker="^", color="blue", markersize=8, linestyle='None')
        ax_map.text(tx["lon"], tx["lat"] + 0.01, f"TX {tx['freq']:.1f} MHz", fontsize=7, color="blue", ha="center",
                  path_effects=[pe.withStroke(linewidth=3, foreground='black')])
    return tx_list, sdr_pos

def prompt_export(frames, duration_sec, basename):
    print("\nExport Options:")
    print("  [1] MP4")
    print("  [2] GIF")
    print("  [Enter] Skip export")
    choice = input("Select export format: ").strip().lower()
    if choice not in ("1", "2"):
        return

    fps = min(30, max(5, len(frames) / max(1, duration_sec)))
    out_path = os.path.join(RECORDINGS_DIR, f"{basename}.{'mp4' if choice == '1' else 'gif'}")
    os.makedirs(RECORDINGS_DIR, exist_ok=True)

    with tempfile.TemporaryDirectory() as tmpdir:
        fig, ax_map, ax_vel, ax_head, ax_alt = create_figure(with_side_plots=True, fixed_size=True)
        setup_map(ax_map)
        
        target_data = {}
        images = []
        base_height, base_width = None, None
        
        print(f"\nExporting {len(frames)} frames at {fps:.1f} FPS...")
        
        vel_min, vel_max = float('inf'), -float('inf')
        head_min, head_max = float('inf'), -float('inf')
        alt_min, alt_max = float('inf'), -float('inf')
        
        for idx, (ts, targets) in enumerate(frames):
            ax_map.clear(); ax_vel.clear(); ax_head.clear(); ax_alt.clear()
            setup_map(ax_map)
            ax_map.set_title(f"Frame {idx+1}/{len(frames)} — {ts}", fontsize=12)
            for ax in [ax_vel, ax_head, ax_alt]: ax.grid(True); ax.set_xlabel("Frame")
            ax_vel.set_title("Velocity (km/h)", fontsize=9)
            ax_head.set_title("Heading (°)", fontsize=9)
            ax_alt.set_title("Altitude (m)", fontsize=9)
            
            for t_idx, target in enumerate(targets):
                lat = target["latitude"]
                lon = target["longitude"]
                vel = target["velocity"] * 3.6
                # --- FIX 2 of 2: Use .get() for heading to prevent KeyError ---
                head = target.get("heading", 0) # Provides a default value of 0 if key is missing
                # --- END OF FIX 2 ---
                alt = target.get("altitude", 0)
                color = get_color(t_idx)

                if t_idx not in target_data:
                    target_data[t_idx] = {'frames':[],'velocity':[],'heading':[],'altitude':[],'trail':[],'color':color}
                
                target_data[t_idx]['frames'].append(idx)
                target_data[t_idx]['velocity'].append(vel)
                target_data[t_idx]['heading'].append(head)
                target_data[t_idx]['altitude'].append(alt)
                target_data[t_idx]['trail'].append((lon, lat))

                vel_min=min(vel_min,vel); vel_max=max(vel_max,vel)
                head_min=min(head_min,head); head_max=max(head_max,head)
                alt_min=min(alt_min,alt); alt_max=max(alt_max,alt)

                ax_map.plot(lon, lat, 'o', color=color, markersize=6)
                ax_map.text(lon, lat+0.01, f"V:{vel:.1f}\nH:{head:.0f}°\nA:{alt:.0f}", 
                            fontsize=7, color=color, ha='center', path_effects=[pe.withStroke(linewidth=3, foreground='black')])
                
                if len(target_data[t_idx]['trail']) > 1:
                    trail_x, trail_y = zip(*target_data[t_idx]['trail'])
                    ax_map.plot(trail_x, trail_y, color=color, linestyle='--', linewidth=1)

            for t_idx, data in target_data.items():
                if data['frames']:
                    ax_vel.plot(data['frames'],data['velocity'],color=data['color'],linewidth=1.5,label=f"T{t_idx}")
                    ax_head.plot(data['frames'],data['heading'],color=data['color'],linewidth=1.5)
                    ax_alt.plot(data['frames'],data['altitude'],color=data['color'],linewidth=1.5)
            
            if vel_min != float('inf'): ax_vel.set_ylim(max(0,vel_min*0.9), vel_max*1.1)
            if head_min != float('inf'): ax_head.set_ylim(max(0,head_min*0.9), head_max*1.1)
            if alt_min != float('inf'): ax_alt.set_ylim(max(0,alt_min*0.9), alt_max*1.1)
            ax_vel.legend(fontsize=6, loc='upper right')
            
            path = os.path.join(tmpdir, f"frame_{idx:04d}.png")
            fig.tight_layout()
            fig.savefig(path, dpi=100)
            img = imageio.imread(path)
            
            height, width = img.shape[:2]
            if height % 2 != 0: height -= 1
            if width % 2 != 0: width -= 1
            img = img[:height, :width]
            
            if idx == 0:
                base_height, base_width = height, width
            elif height != base_height or width != base_width:
                img = np.resize(img, (base_height, base_width, img.shape[2]))
            
            images.append(img)

            if (idx + 1) % 10 == 0 or (idx + 1) == len(frames):
                print(f"Processed frame {idx + 1}/{len(frames)}")

        print("Finalizing video export...")
        try:
            with imageio.get_writer(out_path, fps=fps, macro_block_size=None) as writer:
                for i, img in enumerate(images):
                    writer.append_data(img)
                    if (i + 1) % 10 == 0 or (i + 1) == len(images):
                        print(f"Written frame {i + 1}/{len(images)} to video")
            print(f"[SUCCESS] Exported to {out_path}")
        except Exception as e:
            print(f"[ERROR] Export failed: {str(e)}")
            if os.path.exists(out_path): os.remove(out_path)

def playback(frames, duration_sec, filename):
    fig, ax_map, ax_vel, ax_head, ax_alt = create_figure(with_side_plots=True)
    setup_map(ax_map)
    target_data = {}
    stop_flag = [False]
    fig.canvas.mpl_connect('key_press_event', lambda e: stop_flag.__setitem__(0, True) if e.key == 'q' else None)
    step = max(1, int(len(frames) / duration_sec))
    used = frames[::step]
    interval = max(0.01, duration_sec / len(used))
    vel_min, vel_max = float('inf'), -float('inf')
    head_min, head_max = float('inf'), -float('inf')
    alt_min, alt_max = float('inf'), -float('inf')

    for i, (ts, targets) in enumerate(used):
        if stop_flag[0]:
            print("[INFO] Playback stopped by user.")
            plt.close()
            return
            
        ax_map.clear(); ax_vel.clear(); ax_head.clear(); ax_alt.clear()
        setup_map(ax_map)
        ax_map.set_title(f"Frame {i+1}/{len(used)} — {ts}", fontsize=12)
        for ax in [ax_vel, ax_head, ax_alt]: ax.grid(True); ax.set_xlabel("Frame")
        ax_vel.set_title("Velocity (km/h)", fontsize=9)
        ax_head.set_title("Heading (°)", fontsize=9)
        ax_alt.set_title("Altitude (m)", fontsize=9)
        
        for j, target in enumerate(targets):
            lat = target["latitude"]
            lon = target["longitude"]
            vel = target["velocity"] * 3.6
            # --- FIX 2 of 2: Use .get() for heading to prevent KeyError ---
            head = target.get("heading", 0) # Provides a default value of 0 if key is missing
            # --- END OF FIX 2 ---
            alt = target.get("altitude", 0)
            color = get_color(j)

            if j not in target_data:
                target_data[j] = {'frames':[],'velocity':[],'heading':[],'altitude':[],'trail':[],'color':color}
            
            target_data[j]['frames'].append(i)
            target_data[j]['velocity'].append(vel)
            target_data[j]['heading'].append(head)
            target_data[j]['altitude'].append(alt)
            target_data[j]['trail'].append((lon, lat))

            vel_min=min(vel_min,vel); vel_max=max(vel_max,vel)
            head_min=min(head_min,head); head_max=max(head_max,head)
            alt_min=min(alt_min,alt); alt_max=max(alt_max,alt)

            ax_map.plot(lon, lat, 'o', color=color, markersize=6)
            ax_map.text(lon, lat+0.01, f"V:{vel:.1f}\nH:{head:.0f}°\nA:{alt:.0f}", 
                        fontsize=7, color=color, ha='center', path_effects=[pe.withStroke(linewidth=3, foreground='black')])
            
            if len(target_data[j]['trail']) > 1:
                trail_x, trail_y = zip(*target_data[j]['trail'])
                ax_map.plot(trail_x, trail_y, color=color, linestyle='--', linewidth=1)

        for j, data in target_data.items():
            if data['frames']:
                ax_vel.plot(data['frames'],data['velocity'],color=data['color'],linewidth=1.5,label=f"T{j}")
                ax_head.plot(data['frames'],data['heading'],color=data['color'],linewidth=1.5)
                ax_alt.plot(data['frames'],data['altitude'],color=data['color'],linewidth=1.5)
        
        if vel_min != float('inf'): ax_vel.set_ylim(max(0, vel_min*0.9), vel_max*1.1)
        if head_min != float('inf'): ax_head.set_ylim(max(0, head_min*0.9), head_max*1.1)
        if alt_min != float('inf'): ax_alt.set_ylim(max(0, alt_min*0.9), alt_max*1.1)
        
        ax_vel.legend(fontsize=6, loc='upper right')
        fig.tight_layout()
        plt.pause(interval)

    plt.close()
    prompt_export(used, duration_sec, os.path.splitext(os.path.basename(filename))[0])

def main():
    print("=== SDRVideo.py Playback ===")
    while True:
        path = choose_event()
        if not path:
            print("[INFO] Exiting.")
            break
        try:
            with open(path) as f:
                data = json.load(f)
            frames = extract_frames(data)
            if not frames:
                print("[WARN] No valid targets found in the event file.")
                continue
            summarize_event(frames)
            duration = get_playback_duration()
            playback(frames, duration, path)
        except Exception as e:
            print(f"[ERROR] An unexpected error occurred: {e}")

if __name__ == "__main__":
    main()