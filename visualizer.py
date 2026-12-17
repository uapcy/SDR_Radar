"""
NEMESIS PRADAR - Complete Real-Time Visualizer
Reads directly from the radar TCP socket stream and renders every field
that is present, with explicit connection/data-reception and "NO DATA" indicators.
"""

import json
import math
import os
import socket
import threading
import time
import tkinter as tk
from tkinter import ttk
import numpy as np
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

HOST = os.environ.get("RADAR_HOST", "127.0.0.1")
PORT = int(os.environ.get("RADAR_PORT", "5051"))
POLL_MS = 250
RECONNECT_DELAY_S = 1.5
STALE_DATA_SEC = 2.0

# Matches AMB_DOWNSAMPLE_LAG_STEP and AMB_DOWNSAMPLE_DOP_STEP in json_outputDS.c
AMB_DOWNSAMPLE_LAG_STEP = int(os.environ.get("AMB_LAG_STEP", "4"))
AMB_DOWNSAMPLE_DOP_STEP = int(os.environ.get("AMB_DOP_STEP", "32"))
DOPPLER_CENTER_BIN = int(os.environ.get("DOPPLER_CENTER_BIN", "8192"))
MIN_MOVING_DOPPLER_HZ = float(os.environ.get("MIN_MOVING_DOPPLER_HZ", "5.0"))
MIN_MOVING_SPEED_MPS = float(os.environ.get("MIN_MOVING_SPEED_MPS", "0.5"))

RX_LAT, RX_LON = 35.066052, 33.541771


def safe_float(v, default=float("nan")):
    try:
        if v is None:
            return default
        f = float(v)
        if math.isnan(f) or math.isinf(f):
            return default
        return f
    except Exception:
        return default


def is_moving_target(t):
    dop_hz = safe_float(t.get("doppler_hz"), 0.0)
    vel = safe_float(t.get("velocity"), 0.0)
    ukf_spd = safe_float(t.get("ukf_speed_mps"), 0.0)
    rad_vel = safe_float(t.get("radial_velocity_mps"), 0.0)

    if abs(dop_hz) >= MIN_MOVING_DOPPLER_HZ:
        return True
    if abs(vel) >= MIN_MOVING_SPEED_MPS or abs(ukf_spd) >= MIN_MOVING_SPEED_MPS or abs(rad_vel) >= MIN_MOVING_SPEED_MPS:
        return True

    dop_bin = safe_float(t.get("doppler_bin"), float("nan"))
    if not math.isnan(dop_bin) and abs(dop_bin - DOPPLER_CENTER_BIN) > 4:
        return True

    return False


def no_data(ax, msg="NO DATA — not available in this mode"):
    ax.clear()
    ax.set_facecolor("#1a1a1a")
    ax.text(0.5, 0.5, msg, ha="center", va="center",
            fontsize=13, color="#ff5555", weight="bold",
            transform=ax.transAxes)
    ax.set_xticks([])
    ax.set_yticks([])


class SocketReceiver:
    def __init__(self, host, port):
        self.host = host
        self.port = port
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

        self.connected = False
        self.conn_status = f"Disconnected ({self.host}:{self.port})"
        self.last_error = ""
        self.latest_data = None
        self.last_rx_time = None
        self.frames_received = 0
        self.bytes_received = 0
        self.parse_errors = 0

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop_event.set()

    def snapshot(self):
        with self._lock:
            return {
                "connected": self.connected,
                "conn_status": self.conn_status,
                "last_error": self.last_error,
                "data": self.latest_data,
                "last_rx_time": self.last_rx_time,
                "frames_received": self.frames_received,
                "bytes_received": self.bytes_received,
                "parse_errors": self.parse_errors,
            }

    def _set_disconnected(self, status_msg, err_msg=""):
        with self._lock:
            self.connected = False
            self.conn_status = status_msg
            if err_msg:
                self.last_error = err_msg

    def _run(self):
        while not self._stop_event.is_set():
            sock = None
            try:
                self._set_disconnected(f"Connecting to {self.host}:{self.port}...")
                sock = socket.create_connection((self.host, self.port), timeout=3.0)
                sock.settimeout(0.5)

                with self._lock:
                    self.connected = True
                    self.conn_status = f"Connected ({self.host}:{self.port})"
                    self.last_error = ""

                buffer = ""
                while not self._stop_event.is_set():
                    try:
                        chunk = sock.recv(65536)
                        if not chunk:
                            self._set_disconnected(
                                f"Disconnected from {self.host}:{self.port}",
                                "Server closed socket"
                            )
                            break

                        now = time.monotonic()
                        with self._lock:
                            self.bytes_received += len(chunk)
                            self.last_rx_time = now

                        buffer += chunk.decode("utf-8", errors="replace")
                        while "\n" in buffer:
                            line, buffer = buffer.split("\n", 1)
                            line = line.strip()
                            if not line:
                                continue
                            try:
                                parsed = json.loads(line)
                                with self._lock:
                                    self.latest_data = parsed
                                    self.frames_received += 1
                                    self.last_rx_time = time.monotonic()
                            except json.JSONDecodeError as exc:
                                with self._lock:
                                    self.parse_errors += 1
                                    self.last_error = f"JSON error: {exc}"

                    except socket.timeout:
                        continue

            except OSError as exc:
                self._set_disconnected(
                    f"Disconnected ({self.host}:{self.port})",
                    str(exc)
                )
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

            if not self._stop_event.is_set():
                time.sleep(RECONNECT_DELAY_S)


class Visualizer:
    def __init__(self, root, receiver):
        self.root = root
        self.receiver = receiver
        self.root.title("NEMESIS PRADAR - Live Visualizer")
        self.root.geometry("1600x950")
        self.root.configure(bg="#0b0f1a")

        # State signatures to prevent redundant Matplotlib redraws
        self._last_empty_state = None
        self._last_rd_sig = None
        self._last_pos_sig = None
        self._last_az_sig = None
        self._last_drawn_frame = -1

        # ---- Top toolbar ----
        bar = tk.Frame(root, bg="#0b0f1a")
        bar.pack(side=tk.TOP, fill=tk.X, padx=10, pady=6)

        self.mode_lbl = tk.Label(bar, text="Mode: —", fg="#38bdf8",
                                 bg="#0b0f1a", font=("Consolas", 12, "bold"))
        self.mode_lbl.pack(side=tk.LEFT, padx=10)

        self.conn_lbl = tk.Label(bar, text=f"Socket: Connecting ({HOST}:{PORT})",
                                 fg="#facc15", bg="#0b0f1a",
                                 font=("Consolas", 11, "bold"))
        self.conn_lbl.pack(side=tk.LEFT, padx=10)

        self.status_lbl = tk.Label(bar, text="Data: waiting for stream",
                                   fg="#f87171", bg="#0b0f1a",
                                   font=("Consolas", 11))
        self.status_lbl.pack(side=tk.LEFT, padx=10)

        self.counts_lbl = tk.Label(bar, text="Targets: 0 | Tracks: 0 | Position-valid: 0",
                                   fg="#facc15", bg="#0b0f1a",
                                   font=("Consolas", 11))
        self.counts_lbl.pack(side=tk.RIGHT, padx=10)

        # ---- Body: 2 x 3 grid of panels ----
        body = tk.Frame(root, bg="#0b0f1a")
        body.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=8, pady=4)

        for r in range(2):
            body.rowconfigure(r, weight=1)
        for c in range(3):
            body.columnconfigure(c, weight=1)

        # --------------------------------------------------------------
        # Panel 1: Range-Doppler map
        # --------------------------------------------------------------
        f1 = tk.Frame(body, bg="#0b0f1a", bd=2, relief=tk.RIDGE)
        tk.Label(f1, text="Range–Doppler Map (Red Dot = Moving Target)", fg="#38bdf8",
                 bg="#0b0f1a", font=("Consolas", 11, "bold")).pack(anchor="w", padx=4)
        self.fig_rd = Figure(figsize=(5, 3.2), dpi=90, facecolor="#0b0f1a")
        self.ax_rd = self.fig_rd.add_subplot(111)
        self.ax_rd.set_facecolor("#1a1a1a")
        self.canvas_rd = FigureCanvasTkAgg(self.fig_rd, master=f1)
        self.canvas_rd.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        f1.grid(row=0, column=0, sticky="nsew", padx=4, pady=4)

        # --------------------------------------------------------------
        # Panel 2: Detection list
        # --------------------------------------------------------------
        f2 = tk.Frame(body, bg="#0b0f1a", bd=2, relief=tk.RIDGE)
        tk.Label(f2, text="Detections (CFAR peaks)", fg="#38bdf8", bg="#0b0f1a",
                 font=("Consolas", 11, "bold")).pack(anchor="w", padx=4)
        cols = ("id", "range_bin", "doppler_bin", "range_m", "doppler_hz", "power")
        self.tree_det = ttk.Treeview(f2, columns=cols, show="headings", height=10)
        for c, w in zip(cols, (40, 80, 90, 90, 100, 70)):
            self.tree_det.heading(c, text=c)
            self.tree_det.column(c, width=w, anchor="center")
        self.tree_det.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)
        f2.grid(row=0, column=1, sticky="nsew", padx=4, pady=4)

        # --------------------------------------------------------------
        # Panel 3: Track list
        # --------------------------------------------------------------
        f3 = tk.Frame(body, bg="#0b0f1a", bd=2, relief=tk.RIDGE)
        tk.Label(f3, text="Tracks", fg="#38bdf8", bg="#0b0f1a",
                 font=("Consolas", 11, "bold")).pack(anchor="w", padx=4)
        cols2 = ("track_uid", "range_m", "velocity", "confidence", "valid_pos")
        self.tree_trk = ttk.Treeview(f3, columns=cols2, show="headings", height=10)
        for c, w in zip(cols2, (80, 90, 80, 90, 90)):
            self.tree_trk.heading(c, text=c)
            self.tree_trk.column(c, width=w, anchor="center")
        self.tree_trk.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)
        f3.grid(row=0, column=2, sticky="nsew", padx=4, pady=4)

        # --------------------------------------------------------------
        # Panel 4: Position map
        # --------------------------------------------------------------
        f4 = tk.Frame(body, bg="#0b0f1a", bd=2, relief=tk.RIDGE)
        tk.Label(f4, text="Position (Lat/Lon)", fg="#38bdf8", bg="#0b0f1a",
                 font=("Consolas", 11, "bold")).pack(anchor="w", padx=4)
        self.fig_pos = Figure(figsize=(5, 3.2), dpi=90, facecolor="#0b0f1a")
        self.ax_pos = self.fig_pos.add_subplot(111)
        self.ax_pos.set_facecolor("#1a1a1a")
        self.canvas_pos = FigureCanvasTkAgg(self.fig_pos, master=f4)
        self.canvas_pos.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        f4.grid(row=1, column=0, sticky="nsew", padx=4, pady=4)

        # --------------------------------------------------------------
        # Panel 5: Azimuth spectrum (polar)
        # --------------------------------------------------------------
        f5 = tk.Frame(body, bg="#0b0f1a", bd=2, relief=tk.RIDGE)
        tk.Label(f5, text="Azimuth Spectrum (MUSIC)", fg="#38bdf8", bg="#0b0f1a",
                 font=("Consolas", 11, "bold")).pack(anchor="w", padx=4)
        self.fig_az = Figure(figsize=(5, 3.2), dpi=90, facecolor="#0b0f1a")
        self.ax_az = self.fig_az.add_subplot(111, projection="polar")
        self.ax_az.set_facecolor("#1a1a1a")
        self.canvas_az = FigureCanvasTkAgg(self.fig_az, master=f5)
        self.canvas_az.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        f5.grid(row=1, column=1, sticky="nsew", padx=4, pady=4)

        # --------------------------------------------------------------
        # Panel 6: System metrics
        # --------------------------------------------------------------
        f6 = tk.Frame(body, bg="#0b0f1a", bd=2, relief=tk.RIDGE)
        tk.Label(f6, text="System Status", fg="#38bdf8", bg="#0b0f1a",
                 font=("Consolas", 11, "bold")).pack(anchor="w", padx=4)
        self.metrics_txt = tk.Text(f6, bg="#0f172a", fg="#e5e7eb",
                                   font=("Consolas", 11), height=15, bd=0)
        self.metrics_txt.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)
        f6.grid(row=1, column=2, sticky="nsew", padx=4, pady=4)

        self.root.after(200, self.poll)

    def poll(self):
        snap = self.receiver.snapshot()
        connected = snap["connected"]
        data = snap["data"]
        last_rx_time = snap["last_rx_time"]
        frames_rx = snap["frames_received"]

        if connected:
            self.conn_lbl.config(text=f"Socket: {snap['conn_status']}", fg="#4ade80")
        else:
            self.conn_lbl.config(text=f"Socket: {snap['conn_status']}", fg="#f87171")

        age_s = (time.monotonic() - last_rx_time) if last_rx_time is not None else None
        receiving_fresh = (last_rx_time is not None) and (age_s is not None) and (age_s <= STALE_DATA_SEC)

        if data is None or frames_rx == 0:
            self.mode_lbl.config(text="Mode: —")
            self.status_lbl.config(
                text="Data: CONNECTED — waiting for first JSON frame" if connected
                     else "Data: NO DATA (socket not connected)",
                fg="#facc15" if connected else "#f87171"
            )
            self._render_empty(snap)
            self.root.after(POLL_MS, self.poll)
            return

        self._last_empty_state = None

        targets = data.get("targets", [])
        if receiving_fresh:
            self.status_lbl.config(
                text=f"Data: RECEIVING (frame #{frames_rx}, {age_s:.1f}s ago) | {len(targets)} targets",
                fg="#4ade80"
            )
        else:
            age_str = f"{age_s:.1f}s ago" if age_s is not None else "never"
            self.status_lbl.config(
                text=f"Data: STALE / NO NEW DATA (last {age_str})",
                fg="#facc15"
            )

        mode = self._detect_mode(data)
        self.mode_lbl.config(text=f"Mode: {mode}")

        # Only re-render heavy data/plots when a new frame arrives
        if frames_rx != self._last_drawn_frame:
            self._last_drawn_frame = frames_rx
            self._render_rd(data)
            self._render_detections(data)
            self._render_tracks(data)
            self._render_positions(data)
            self._render_azimuth(data)

        self._render_metrics(data, snap, receiving_fresh, age_s)

        pos_valid = sum(1 for t in targets if t.get("position_valid", False))
        tracks = len({t.get("track_uid", 0) for t in targets if t.get("track_uid")})
        self.counts_lbl.config(
            text=f"Targets: {len(targets)} | Tracks: {tracks} | Position-valid: {pos_valid}")

        self.root.after(POLL_MS, self.poll)

    def _detect_mode(self, data):
        m = data.get("mode", None)
        if m is not None:
            labels = {0: "0 (detection only)",
                      1: "1 (Combined: CFAR + MUSIC + UKF)",
                      2: "2 (Detect and Locate)",
                      3: "3 (Range-only)"}
            return labels.get(int(m), f"{m}")
        targets = data.get("targets", [])
        if not targets:
            return "0 (no targets)"
        if any(t.get("position_valid", False) for t in targets):
            return "1/2 (position)"
        if any(t.get("track_uid", 0) > 0 for t in targets):
            return "3 (range-only)"
        return "1/2 (range + Doppler)"

    def _render_empty(self, snap):
        msg = "CONNECTED — WAITING FOR DATA" if snap["connected"] else "NO SOCKET CONNECTION"
        state_key = (snap["connected"], msg)
        if self._last_empty_state != state_key:
            self._last_empty_state = state_key
            self._last_rd_sig = None
            self._last_pos_sig = None
            self._last_az_sig = None
            for ax in (self.ax_rd, self.ax_pos, self.ax_az):
                no_data(ax, msg)
            self.canvas_rd.draw_idle()
            self.canvas_pos.draw_idle()
            self.canvas_az.draw_idle()
            self.tree_det.delete(*self.tree_det.get_children())
            self.tree_trk.delete(*self.tree_trk.get_children())

        self.metrics_txt.delete("1.0", tk.END)
        self.metrics_txt.insert(tk.END, f"Socket status : {snap['conn_status']}\n")
        self.metrics_txt.insert(tk.END, f"Frames rx     : {snap['frames_received']}\n")
        self.metrics_txt.insert(tk.END, f"Bytes rx      : {snap['bytes_received']}\n")
        if snap["last_error"]:
            self.metrics_txt.insert(tk.END, f"Last error    : {snap['last_error']}\n")

    def _render_rd(self, data):
        amb = data.get("ambiguity_matrix")
        if not amb:
            sig = ("no_amb",)
            if sig != self._last_rd_sig:
                self._last_rd_sig = sig
                no_data(self.ax_rd, "NO DATA\n(no ambiguity_matrix in frame)")
                self.canvas_rd.draw_idle()
            return

        try:
            arr = np.array(amb, dtype=np.float32)
        except Exception:
            sig = ("invalid_amb",)
            if sig != self._last_rd_sig:
                self._last_rd_sig = sig
                no_data(self.ax_rd, "Invalid ambiguity_matrix")
                self.canvas_rd.draw_idle()
            return

        if arr.ndim != 2 or arr.shape[0] == 0 or arr.shape[1] == 0:
            sig = ("empty_amb",)
            if sig != self._last_rd_sig:
                self._last_rd_sig = sig
                no_data(self.ax_rd, "Empty ambiguity_matrix")
                self.canvas_rd.draw_idle()
            return

        # Original shape is (n_range_ds, n_doppler_ds).
        # Reverse axes so Doppler bin (ds) is on y-axis and Range bin (ds) is on x-axis.
        arr_reversed = np.swapaxes(arr, 0, 1)
        n_dop_ds, n_rng_ds = arr_reversed.shape

        lag_step = max(1, AMB_DOWNSAMPLE_LAG_STEP)
        dop_step = max(1, AMB_DOWNSAMPLE_DOP_STEP)

        moving_x_rng = []
        moving_y_dop = []
        for t in data.get("targets", []):
            if not is_moving_target(t):
                continue
            rb = safe_float(t.get("range_bin"), float("nan"))
            db = safe_float(t.get("doppler_bin"), float("nan"))
            if math.isnan(rb) or math.isnan(db):
                continue
            x_idx = rb / lag_step
            y_idx = db / dop_step
            if 0.0 <= x_idx < n_rng_ds and 0.0 <= y_idx < n_dop_ds:
                moving_x_rng.append(x_idx)
                moving_y_dop.append(y_idx)

        sig = (
            arr_reversed.shape,
            float(arr_reversed.min()),
            float(arr_reversed.max()),
            tuple(round(v, 2) for v in moving_x_rng),
            tuple(round(v, 2) for v in moving_y_dop),
        )
        if sig == self._last_rd_sig:
            return
        self._last_rd_sig = sig

        self.ax_rd.clear()
        self.ax_rd.set_facecolor("#0b0f1a")
        self.ax_rd.imshow(arr_reversed, aspect="auto", cmap="viridis",
                          origin="lower", interpolation="nearest")

        if moving_x_rng:
            self.ax_rd.scatter(moving_x_rng, moving_y_dop, c="#ff2a2a", s=36,
                               marker="o", edgecolors="#ffffff", linewidths=0.6,
                               zorder=5, label="moving targets")

        self.ax_rd.set_xlabel("Range bin (ds)", color="#38bdf8")
        self.ax_rd.set_ylabel("Doppler bin (ds)", color="#38bdf8")
        self.ax_rd.tick_params(colors="#9ca3af")
        self.canvas_rd.draw_idle()

    def _render_detections(self, data):
        self.tree_det.delete(*self.tree_det.get_children())
        targets = data.get("targets", [])
        if not targets:
            self.tree_det.insert("", tk.END, values=("—", "NO DATA", "—", "—", "—", "—"))
            return
        for t in targets:
            self.tree_det.insert("", tk.END, values=(
                t.get("id", "-"),
                t.get("range_bin", "-"),
                t.get("doppler_bin", "-"),
                f"{safe_float(t.get('bistatic_range_m')):.1f}" if "bistatic_range_m" in t else "-",
                f"{safe_float(t.get('doppler_hz')):.1f}" if "doppler_hz" in t else "-",
                f"{safe_float(t.get('confidence'), 0):.2f}",
            ))

    def _render_tracks(self, data):
        self.tree_trk.delete(*self.tree_trk.get_children())
        targets = data.get("targets", [])
        if not targets:
            self.tree_trk.insert("", tk.END, values=("—", "NO DATA", "—", "—", "—"))
            return
        for t in targets:
            uid = t.get("track_uid", 0)
            if not uid:
                continue
            self.tree_trk.insert("", tk.END, values=(
                uid,
                f"{safe_float(t.get('range_m')):.0f}" if "range_m" in t else "-",
                f"{safe_float(t.get('velocity')):.1f}" if "velocity" in t else "-",
                f"{safe_float(t.get('confidence'), 0):.2f}",
                "YES" if t.get("position_valid", False) else "no",
            ))
        if not self.tree_trk.get_children():
            self.tree_trk.insert("", tk.END, values=("—", "NO TRACKS", "—", "—", "—"))

    def _render_positions(self, data):
        targets = data.get("targets", [])
        valid = [t for t in targets if t.get("position_valid", False)
                 and not math.isnan(safe_float(t.get("latitude")))
                 and not math.isnan(safe_float(t.get("longitude")))]
        if not valid:
            sig = ("no_pos",)
            if sig != self._last_pos_sig:
                self._last_pos_sig = sig
                no_data(self.ax_pos,
                        "NO DATA — position_valid=false\n(MUSIC azimuth unreliable)")
                self.canvas_pos.draw_idle()
            return

        lats = [safe_float(t["latitude"]) for t in valid]
        lons = [safe_float(t["longitude"]) for t in valid]
        sig = (tuple(round(x, 6) for x in lons), tuple(round(y, 6) for y in lats))
        if sig == self._last_pos_sig:
            return
        self._last_pos_sig = sig

        self.ax_pos.clear()
        self.ax_pos.set_facecolor("#0b0f1a")
        self.ax_pos.scatter(lons, lats, c="#22d3ee", s=60, marker="o", label="targets")
        self.ax_pos.scatter([RX_LON], [RX_LAT], c="#f43f5e", s=120, marker="*",
                            label="receiver")
        self.ax_pos.set_xlabel("Longitude", color="#38bdf8")
        self.ax_pos.set_ylabel("Latitude", color="#38bdf8")
        self.ax_pos.tick_params(colors="#9ca3af")
        self.ax_pos.grid(True, color="#1f2937")
        self.ax_pos.legend(loc="upper right", fontsize=8,
                           facecolor="#0b0f1a", edgecolor="#38bdf8",
                           labelcolor="#e5e7eb")
        self.canvas_pos.draw_idle()

    def _render_azimuth(self, data):
        spectrum = data.get("azimuth_spectrum")
        if not spectrum or len(spectrum) < 10:
            sig = ("no_az",)
            if sig != self._last_az_sig:
                self._last_az_sig = sig
                no_data(self.ax_az, "NO DATA — no MUSIC spectrum\n(Mode 0/3)")
                self.canvas_az.draw_idle()
            return
        try:
            vals = np.array(spectrum, dtype=np.float64)
        except Exception:
            sig = ("invalid_az",)
            if sig != self._last_az_sig:
                self._last_az_sig = sig
                no_data(self.ax_az, "Invalid spectrum")
                self.canvas_az.draw_idle()
            return
        vmax = vals.max()
        if vmax <= 0:
            sig = ("flat_az",)
            if sig != self._last_az_sig:
                self._last_az_sig = sig
                no_data(self.ax_az, "Spectrum flat — no peak")
                self.canvas_az.draw_idle()
            return
        vals = vals / vmax
        sig = (len(vals), tuple(np.round(vals[::5], 3)))
        if sig == self._last_az_sig:
            return
        self._last_az_sig = sig

        theta = np.deg2rad(np.arange(len(vals)))
        self.ax_az.clear()
        self.ax_az.set_facecolor("#0b0f1a")
        self.ax_az.plot(theta, vals, color="#22d3ee", lw=1.2)
        self.ax_az.fill(theta, vals, color="#22d3ee", alpha=0.25)
        self.ax_az.set_theta_zero_location("N")
        self.ax_az.set_theta_direction(-1)
        self.ax_az.tick_params(colors="#9ca3af")
        self.canvas_az.draw_idle()

    def _render_metrics(self, data, snap, receiving_fresh, age_s):
        self.metrics_txt.delete("1.0", tk.END)

        def line(k, v, ok=True):
            self.metrics_txt.insert(tk.END, f"{k:<20}", ("k",))
            self.metrics_txt.insert(tk.END, f"{v}\n", (("ok" if ok else "bad"),))

        self.metrics_txt.tag_config("k", foreground="#9ca3af")
        self.metrics_txt.tag_config("ok", foreground="#4ade80")
        self.metrics_txt.tag_config("bad", foreground="#f87171")

        line("socket_state",
             "CONNECTED" if snap["connected"] else "DISCONNECTED",
             ok=snap["connected"])
        line("data_stream",
             f"RECEIVING ({age_s:.1f}s)" if receiving_fresh else "NO RECENT DATA",
             ok=receiving_fresh)
        line("frames_received", str(snap["frames_received"]), ok=snap["frames_received"] > 0)
        line("bytes_received", str(snap["bytes_received"]), ok=snap["bytes_received"] > 0)
        if snap["parse_errors"] > 0:
            line("json_parse_errors", str(snap["parse_errors"]), ok=False)

        metrics = data.get("signal_metrics", [])
        if not metrics:
            line("signal_metrics", "NO DATA", ok=False)
        else:
            for i, m in enumerate(metrics[:6]):
                line(f"SDR{i+1} strength",
                     f"{m.get('signal_strength', 0):.2f} dB",
                     ok=True)
                line(f"SDR{i+1} SNR",
                     f"{m.get('snr', 0):.2f} dB",
                     ok=m.get('snr', 0) > 3.0)

        az = data.get("estimated_azimuth", None)
        if az is None:
            line("estimated_azimuth", "NO DATA", ok=False)
        else:
            line("estimated_azimuth", f"{az:.1f}°", ok=az > 0)

        targets = data.get("targets", [])
        line("targets", str(len(targets)), ok=len(targets) > 0)
        valid = sum(1 for t in targets if t.get("position_valid", False))
        line("position_valid", str(valid), ok=valid > 0)

        if "dpc_attenuation_db" in data:
            atten = safe_float(data["dpc_attenuation_db"])
            line("DPC attenuation", f"{atten:.2f} dB", ok=atten >= 3.0)
        else:
            line("DPC attenuation", "not in JSON", ok=False)


if __name__ == "__main__":
    receiver = SocketReceiver(HOST, PORT)
    receiver.start()
    root = tk.Tk()
    vis = Visualizer(root, receiver)
    try:
        root.mainloop()
    finally:
        receiver.stop()