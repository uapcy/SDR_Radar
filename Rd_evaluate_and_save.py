import os
import json
import math
import time
import threading
import numpy as np
import pandas as pd
import tkinter as tk
from tkinter import ttk


def find_file_in_paths(filename):
    script_dir = os.path.dirname(os.path.abspath(__file__))
    cwd = os.getcwd()
    candidates = []
    for base in dict.fromkeys([cwd, script_dir]):
        p = os.path.join(base, filename)
        if os.path.exists(p):
            candidates.append(p)
    if not candidates:
        return os.path.join(cwd, filename)
    return max(candidates, key=lambda p: os.path.getmtime(p))


def load_config(config_path="PRadar.json"):
    resolved_cfg = find_file_in_paths(config_path)
    if not os.path.exists(resolved_cfg):
        raise FileNotFoundError(f"{resolved_cfg} is required for real mode.")
    with open(resolved_cfg, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    sdr_pos = cfg["sdr_position"]
    rx_lat = float(sdr_pos["lat"])
    rx_lon = float(sdr_pos["lon"])
    rx_height = float(sdr_pos["height"])
    transmitters = []
    for tx in cfg.get("transmitters", []):
        transmitters.append({
            "lat": float(tx["lat"]),
            "lon": float(tx["lon"]),
            "height": float(tx["height"])
        })
    return rx_lat, rx_lon, rx_height, transmitters


RX_LAT, RX_LON, RX_HEIGHT, TRANSMITTERS = load_config()


def haversine_distance(lat1, lon1, lat2, lon2):
    R = 6371000.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    return 2.0 * R * math.asin(math.sqrt(a))


def calculate_azimuth(lat1, lon1, lat2, lon2):
    lat1_rad = math.radians(lat1)
    lat2_rad = math.radians(lat2)
    d_lon = math.radians(lon2 - lon1)
    x = math.sin(d_lon) * math.cos(lat2_rad)
    y = math.cos(lat1_rad) * math.sin(lat2_rad) - math.sin(lat1_rad) * math.cos(lat2_rad) * math.cos(d_lon)
    bearing = math.atan2(x, y)
    return (math.degrees(bearing) + 360.0) % 360.0


def angular_diff_deg(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def compute_true_ranges_m(ac_lat, ac_lon, ac_alt_m, tx_idx=0):
    d_rx_ac_2d = haversine_distance(RX_LAT, RX_LON, ac_lat, ac_lon)
    dz_rx = ac_alt_m - RX_HEIGHT
    r_rx = math.sqrt(d_rx_ac_2d ** 2 + dz_rx ** 2)

    if not TRANSMITTERS or tx_idx < 0 or tx_idx >= len(TRANSMITTERS):
        return r_rx, r_rx, 0.0

    tx = TRANSMITTERS[tx_idx]
    d_tx_ac_2d = haversine_distance(tx["lat"], tx["lon"], ac_lat, ac_lon)
    dz_tx = ac_alt_m - tx["height"]
    r_tx = math.sqrt(d_tx_ac_2d ** 2 + dz_tx ** 2)

    d_tx_rx_2d = haversine_distance(tx["lat"], tx["lon"], RX_LAT, RX_LON)
    dz_tx_rx = tx["height"] - RX_HEIGHT
    d_tx_rx = math.sqrt(d_tx_rx_2d ** 2 + dz_tx_rx ** 2)
    return (r_tx + r_rx), r_rx, d_tx_rx


def safe_float(val):
    if val is None:
        return np.nan
    try:
        f = float(val)
        return f if math.isfinite(f) else np.nan
    except Exception:
        return np.nan


def resolve_target_dim(t):
    raw_dim = t.get("target_dim")
    if raw_dim in ("2D", "3D", "1SDR"):
        return raw_dim
    raw_mode = t.get("dimension_mode")
    if raw_mode is not None:
        try:
            mode_int = int(raw_mode)
            if mode_int == 1:
                return "1SDR"
            return "2D" if mode_int == 2 else "3D"
        except Exception:
            pass
    return "3D"


def read_json_with_retry(json_path, retries=4, delay_s=0.05):
    last_err = None
    for _ in range(retries):
        try:
            with open(json_path, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception as e:
            last_err = e
            time.sleep(delay_s)
    raise last_err


class EvaluationApp:
    def __init__(self, root):
        self.root = root
        self.root.title("NEMESIS PRADAR - Live 2D/3D Evaluation & Comparison")
        self.root.geometry("1840x580")
        self.root.configure(bg="#070913")

        self.root.attributes("-topmost", True)
        self.root.after(1000, lambda: self.root.attributes("-topmost", False))

        title_lbl = tk.Label(
            root,
            text="NEMESIS PRADAR - LIVE 2D & 3D TARGET COMPARISON (ALTITUDE, DISTANCE, SPEED)",
            fg="#38bdf8",
            bg="#070913",
            font=("Courier", 12, "bold"),
        )
        title_lbl.pack(pady=8)

        columns = (
            "Timestamp", "ID", "Dim", "Callsign", "Az (°)",
            "Alt (m)", "ADS-B Alt (m)", "Alt Diff (m)", "Alt Err (%)",
            "Speed (km/h)", "ADS-B Spd (km/h)", "Spd Diff (km/h)", "Vel Err (%)",
            "Rng (km)", "ADS-B Rng (km)", "Rng Err (%)", "Pos Err (m)"
        )
        self.tree = ttk.Treeview(root, columns=columns, show="headings", height=15)

        col_widths = (125, 45, 45, 80, 65, 70, 80, 75, 70, 80, 90, 85, 70, 68, 82, 70, 78)
        for col, width in zip(columns, col_widths):
            self.tree.heading(col, text=col)
            self.tree.column(col, width=width, anchor="center")

        self.tree.pack(padx=12, pady=8, fill=tk.BOTH, expand=True)

        self.status_var = tk.StringVar()
        self.status_var.set("Status: Waiting for bridge frame...")
        status_lbl = tk.Label(
            root,
            textvariable=self.status_var,
            fg="#4ade80",
            bg="#111827",
            font=("Courier", 10),
            anchor="w",
            padx=10,
            pady=5,
        )
        status_lbl.pack(fill=tk.X, padx=12, pady=8)

        self.cumulative_records = []
        self.last_frame_timestamp = None
        self.running = True
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.thread = threading.Thread(target=self.evaluation_loop, daemon=False)
        self.thread.start()

    def on_close(self):
        self.running = False
        self.status_var.set("Status: Saving and closing...")
        self.root.after(100, self._finish_close)

    def _finish_close(self):
        if self.thread.is_alive():
            self.root.after(100, self._finish_close)
            return
        self.root.destroy()

    def evaluation_loop(self):
        script_dir = os.path.dirname(os.path.abspath(__file__))
        eval_dir = os.path.join(script_dir, "evaluation")
        os.makedirs(eval_dir, exist_ok=True)
        excel_path = os.path.join(eval_dir, "Radar_Evaluation_Results.xlsx")

        while self.running:
            json_file = find_file_in_paths("latest_radar_frame.json")
            if not os.path.exists(json_file):
                self.root.after(
                    0,
                    self.status_var.set,
                    f"Status: Waiting for {json_file} (CWD={os.getcwd()})...",
                )
                time.sleep(1.0)
                continue

            try:
                data = read_json_with_retry(json_file)
            except Exception as e:
                print(f"[EVAL-ERR] Failed reading {json_file}: {e}")
                self.root.after(0, self.status_var.set, f"Status: JSON read retry ({json_file}): {e}")
                time.sleep(0.5)
                continue

            frame_ts = data.get("timestamp")
            targets = list(data.get("targets") or [])
            if not targets:
                for item in (data.get("targets_3d") or []):
                    t_copy = dict(item)
                    t_copy.setdefault("target_dim", "3D")
                    targets.append(t_copy)
                for item in (data.get("targets_2d") or []):
                    t_copy = dict(item)
                    t_copy.setdefault("target_dim", "2D")
                    targets.append(t_copy)
            for item in (data.get("one_sdr_observations") or [])[:10]:
                o_copy = dict(item)
                o_copy["target_dim"] = "1SDR"
                o_copy["dimension_mode"] = 1
                targets.append(o_copy)
            targets = targets[:10]
            adsb_list = list(data.get("ads_b") or [])[:10]

            if frame_ts is None or frame_ts == self.last_frame_timestamp:
                time.sleep(0.5)
                continue

            if len(targets) == 0:
                self.last_frame_timestamp = frame_ts
                self.root.after(
                    0,
                    self.status_var.set,
                    f"Status: Connected ({os.path.basename(json_file)}) | 0 radar targets in frame | ADS-B={len(adsb_list)}",
                )
                time.sleep(1.0)
                continue

            self.last_frame_timestamp = frame_ts
            timestamp_str = pd.Timestamp.now().strftime("%Y-%m-%d %H:%M:%S")
            matched_in_frame = 0
            one_sdr_in_frame = 0
            print(f"[EVAL-EXTRA-DBG] frame_ts={frame_ts} targets={len(targets)} adsb={len(adsb_list)}")

            for idx, t in enumerate(targets):
                dim_label = resolve_target_dim(t)
                target_id = t.get("track_uid") or t.get("id") or idx

                t_lat = safe_float(t.get("latitude"))
                t_lon = safe_float(t.get("longitude"))
                t_alt_val = safe_float(t.get("altitude"))

                t_vel_val = safe_float(t.get("velocity"))
                t_vel_kmh = (t_vel_val * 3.6) if not np.isnan(t_vel_val) else np.nan

                t_bist_val = safe_float(t.get("bistatic_range_m"))
                if np.isnan(t_bist_val) or t_bist_val <= 0.0:
                    t_bist_val = safe_float(t.get("range_m"))
                t_range_km = (t_bist_val / 1000.0) if (not np.isnan(t_bist_val) and t_bist_val > 0.0) else np.nan

                raw_az = safe_float(t.get("azimuth"))
                if not np.isnan(raw_az):
                    azimuth_deg = raw_az % 360.0
                elif not np.isnan(t_lat) and not np.isnan(t_lon):
                    azimuth_deg = calculate_azimuth(RX_LAT, RX_LON, t_lat, t_lon)
                else:
                    azimuth_deg = np.nan

                match_callsign = str(t.get("matched_callsign") or "No Match").strip()
                ref_callsign = ""
                adsb_alt_raw = np.nan
                alt_diff_m = np.nan
                alt_pct_err = np.nan

                adsb_vel_kmh_raw = np.nan
                vel_diff_kmh = np.nan
                vel_pct_err = np.nan

                true_az_deg = np.nan
                az_diff_deg = np.nan
                az_pct_err = safe_float(t.get("azimuth_error_pct"))
                true_range_km = np.nan
                range_pct_err = np.nan
                pos_error_m = safe_float(t.get("position_error_m"))
                pos_pct_err = safe_float(t.get("position_error_pct"))

                if dim_label == "1SDR":
                    one_sdr_in_frame += 1
                    snr_db = safe_float(t.get("peak_snr_db"))
                    d_hz = safe_float(t.get("doppler_hz"))
                    r_bin = t.get("range_bin")
                    d_bin = t.get("doppler_bin")
                    sdr_i = t.get("detecting_sdr")
                    bist_ref = t.get("adsb_bistatic_reference") or {}
                    vel_ref = t.get("adsb_speed_reference") or {}
                    az_ref = t.get("adsb_azimuth_reference") or {}

                    ref_cs = str(bist_ref.get("candidate_callsign") or vel_ref.get("candidate_callsign") or az_ref.get("candidate_callsign") or "").strip()
                    ref_callsign = ref_cs

                    ref_bist_m = safe_float(bist_ref.get("true_bistatic_range_m"))
                    ref_bist_km = (ref_bist_m / 1000.0) if not np.isnan(ref_bist_m) else np.nan
                    if not np.isnan(ref_bist_km):
                        true_range_km = ref_bist_km

                    bist_pct_from_bridge = safe_float(t.get("bistatic_range_error_pct"))
                    if not np.isnan(bist_pct_from_bridge):
                        range_pct_err = bist_pct_from_bridge
                    elif not np.isnan(ref_bist_km) and ref_bist_km > 0.0 and not np.isnan(t_range_km):
                        range_pct_err = (abs(t_range_km - ref_bist_km) / ref_bist_km) * 100.0

                    ref_vel_ms = safe_float(vel_ref.get("adsb_velocity_mps"))
                    if np.isnan(ref_vel_ms):
                        ref_vel_ms = safe_float(bist_ref.get("adsb_velocity_mps"))
                    ref_vel_kmh = (ref_vel_ms * 3.6) if not np.isnan(ref_vel_ms) else np.nan
                    if not np.isnan(ref_vel_kmh):
                        adsb_vel_kmh_raw = ref_vel_kmh

                    spd_diff_ms = safe_float(vel_ref.get("speed_diff_mps"))
                    if np.isnan(spd_diff_ms):
                        spd_diff_ms = safe_float(bist_ref.get("speed_diff_mps"))
                    if not np.isnan(spd_diff_ms):
                        vel_diff_kmh = spd_diff_ms * 3.6
                    elif not np.isnan(ref_vel_kmh) and not np.isnan(t_vel_kmh):
                        vel_diff_kmh = abs(t_vel_kmh - ref_vel_kmh)

                    spd_pct_from_bridge = safe_float(t.get("speed_error_pct"))
                    if not np.isnan(spd_pct_from_bridge):
                        vel_pct_err = spd_pct_from_bridge
                    elif not np.isnan(ref_vel_kmh) and ref_vel_kmh > 1.0 and not np.isnan(vel_diff_kmh):
                        vel_pct_err = (vel_diff_kmh / ref_vel_kmh) * 100.0

                    ref_az = safe_float(az_ref.get("true_azimuth_deg"))
                    if not np.isnan(ref_az):
                        true_az_deg = ref_az
                    ref_az_diff = safe_float(az_ref.get("azimuth_diff_deg"))
                    if not np.isnan(ref_az_diff):
                        az_diff_deg = ref_az_diff
                    elif not np.isnan(true_az_deg) and not np.isnan(azimuth_deg):
                        az_diff_deg = angular_diff_deg(azimuth_deg, true_az_deg)

                    if ref_cs and adsb_list:
                        ref_ac = next(
                            (a for a in adsb_list if str(a.get("callsign", "")).strip() == ref_cs),
                            None,
                        )
                        if ref_ac is not None:
                            adsb_alt_raw = safe_float(ref_ac.get("alt"))

                    print(f"[EVAL-1SDR-DBG] idx={idx} sdr={sdr_i} r_bin={r_bin} d_bin={d_bin} d_hz={d_hz:.2f} "
                          f"bist_km={t_range_km:.2f} spd_kmh={t_vel_kmh:.1f} snr_db={snr_db:.1f} "
                          f"ref_cs={ref_cs} ref_bist_km={ref_bist_km:.2f} ref_spd_kmh={ref_vel_kmh:.1f} "
                          f"rng_err_pct={range_pct_err:.1f} spd_err_pct={vel_pct_err:.1f}")

                if adsb_list and match_callsign and match_callsign != "No Match":
                    best_adsb = next(
                        (a for a in adsb_list if str(a.get("callsign", "")).strip() == match_callsign),
                        None,
                    )
                    if best_adsb is not None:
                        matched_in_frame += 1
                        ref_callsign = match_callsign
                        adsb_alt_raw = safe_float(best_adsb.get("alt"))
                        if not np.isnan(t_alt_val) and not np.isnan(adsb_alt_raw):
                            alt_diff_m = abs(t_alt_val - adsb_alt_raw)
                            bridge_alt_pct = safe_float(t.get("altitude_error_pct"))
                            if not np.isnan(bridge_alt_pct):
                                alt_pct_err = bridge_alt_pct
                            elif abs(adsb_alt_raw) > 1.0:
                                alt_pct_err = (alt_diff_m / abs(adsb_alt_raw)) * 100.0

                        adsb_vel_ms = safe_float(best_adsb.get("velocity"))
                        if not np.isnan(adsb_vel_ms):
                            adsb_vel_kmh_raw = adsb_vel_ms * 3.6
                        if not np.isnan(t_vel_kmh) and not np.isnan(adsb_vel_kmh_raw):
                            vel_diff_kmh = abs(t_vel_kmh - adsb_vel_kmh_raw)
                            bridge_vel_pct = safe_float(t.get("velocity_error_pct"))
                            if not np.isnan(bridge_vel_pct):
                                vel_pct_err = bridge_vel_pct
                            elif adsb_vel_kmh_raw > 1.0:
                                vel_pct_err = (vel_diff_kmh / adsb_vel_kmh_raw) * 100.0
                        else:
                            bridge_vel_err = safe_float(t.get("velocity_error_m"))
                            if not np.isnan(bridge_vel_err):
                                vel_diff_kmh = bridge_vel_err * 3.6
                                bridge_vel_pct = safe_float(t.get("velocity_error_pct"))
                                if not np.isnan(bridge_vel_pct):
                                    vel_pct_err = bridge_vel_pct
                                elif not np.isnan(adsb_vel_kmh_raw) and adsb_vel_kmh_raw > 1.0:
                                    vel_pct_err = (vel_diff_kmh / adsb_vel_kmh_raw) * 100.0

                        a_lat = safe_float(best_adsb.get("latitude"))
                        a_lon = safe_float(best_adsb.get("longitude"))
                        if not np.isnan(a_lat) and not np.isnan(a_lon):
                            true_az_deg = calculate_azimuth(RX_LAT, RX_LON, a_lat, a_lon)
                            if not np.isnan(azimuth_deg):
                                az_diff_deg = angular_diff_deg(azimuth_deg, true_az_deg)
                                if np.isnan(az_pct_err) and abs(true_az_deg) > 1e-6:
                                    az_pct_err = (az_diff_deg / abs(true_az_deg)) * 100.0
                            if not np.isnan(t_lat) and not np.isnan(t_lon):
                                pos_error_m = haversine_distance(t_lat, t_lon, a_lat, a_lon)
                                rx_to_adsb_km = haversine_distance(RX_LAT, RX_LON, a_lat, a_lon) / 1000.0
                                if np.isnan(pos_pct_err) and rx_to_adsb_km > 1e-6:
                                    pos_pct_err = ((pos_error_m / 1000.0) / rx_to_adsb_km) * 100.0

                            tx_i_raw = t.get("detecting_sdr")
                            tx_i = int(tx_i_raw) if (tx_i_raw is not None and 0 <= int(tx_i_raw) < len(TRANSMITTERS)) else 0
                            alt_for_range = adsb_alt_raw if not np.isnan(adsb_alt_raw) else 0.0
                            true_bist_m, true_rx_m, _ = compute_true_ranges_m(a_lat, a_lon, alt_for_range, tx_idx=tx_i)

                            ref_range_m = true_bist_m if (TRANSMITTERS and true_bist_m > 0.0) else true_rx_m
                            if ref_range_m > 0.0:
                                true_range_km = ref_range_m / 1000.0
                                bridge_rng_pct = safe_float(t.get("range_error_pct"))
                                if not np.isnan(bridge_rng_pct):
                                    range_pct_err = bridge_rng_pct
                                elif not np.isnan(t_range_km) and t_range_km > 0.0:
                                    range_pct_err = (abs(t_range_km - true_range_km) / true_range_km) * 100.0

                        print(f"[EVAL-EXTRA-DBG] match_detail ID={target_id} cs={match_callsign} dim={dim_label} sdr={t.get('detecting_sdr')} pos_valid={t.get('position_valid')} lla=({t_lat},{t_lon},{t_alt_val}) adsb_lla=({a_lat},{a_lon},{adsb_alt_raw})")
                        print(
                            f"[EVAL-MATCH] ID={target_id} [{dim_label}] {match_callsign} | "
                            f"PosErr={pos_error_m:.0f}m ({pos_pct_err:.1f}%) | "
                            f"Rng={t_range_km:.1f}/{true_range_km:.1f}km ({range_pct_err:.1f}%) | "
                            f"Alt={t_alt_val:.0f}/{adsb_alt_raw:.0f}m (diff={alt_diff_m:.0f}m, {alt_pct_err:.1f}%) | "
                            f"Spd={t_vel_kmh:.1f}/{adsb_vel_kmh_raw:.1f}km/h (diff={vel_diff_kmh:.1f}km/h, {vel_pct_err:.1f}%)"
                        )

                record_dict = {
                    "Timestamp": timestamp_str,
                    "Target ID": target_id,
                    "Target Dim": dim_label,
                    "Detecting SDR": t.get("detecting_sdr"),
                    "TX Freq (MHz)": safe_float(t.get("tx_freq_mhz")) if not np.isnan(safe_float(t.get("tx_freq_mhz"))) else None,
                    "Range Bin": t.get("range_bin"),
                    "Doppler Bin": t.get("doppler_bin"),
                    "Doppler (Hz)": safe_float(t.get("doppler_hz")) if not np.isnan(safe_float(t.get("doppler_hz"))) else None,
                    "Peak SNR (dB)": safe_float(t.get("peak_snr_db")) if not np.isnan(safe_float(t.get("peak_snr_db"))) else None,
                    "Matched Callsign": match_callsign,
                    "Reference ADS-B Callsign": ref_callsign if ref_callsign else None,
                    "Azimuth (deg)": azimuth_deg if not np.isnan(azimuth_deg) else None,
                    "True Azimuth (deg)": true_az_deg if not np.isnan(true_az_deg) else None,
                    "Azimuth Diff (deg)": az_diff_deg if not np.isnan(az_diff_deg) else None,
                    "Azimuth Error (%)": az_pct_err if not np.isnan(az_pct_err) else None,
                    "Altitude (m)": t_alt_val if not np.isnan(t_alt_val) else None,
                    "ADS-B Alt (m)": adsb_alt_raw if not np.isnan(adsb_alt_raw) else None,
                    "Alt Diff (m)": alt_diff_m if not np.isnan(alt_diff_m) else None,
                    "Alt Error (%)": alt_pct_err if not np.isnan(alt_pct_err) else None,
                    "Speed (km/h)": t_vel_kmh if not np.isnan(t_vel_kmh) else None,
                    "ADS-B Spd (km/h)": adsb_vel_kmh_raw if not np.isnan(adsb_vel_kmh_raw) else None,
                    "Speed Diff (km/h)": vel_diff_kmh if not np.isnan(vel_diff_kmh) else None,
                    "Velocity Error (%)": vel_pct_err if not np.isnan(vel_pct_err) else None,
                    "Range (km)": t_range_km if not np.isnan(t_range_km) else None,
                    "ADS-B Range (km)": true_range_km if not np.isnan(true_range_km) else None,
                    "Range Error (%)": range_pct_err if not np.isnan(range_pct_err) else None,
                    "Position Error (m)": pos_error_m if not np.isnan(pos_error_m) else None,
                    "Position Error (%)": pos_pct_err if not np.isnan(pos_pct_err) else None,
                }
                self.cumulative_records.append(record_dict)

                table_row = (
                    timestamp_str,
                    target_id,
                    dim_label,
                    match_callsign if match_callsign != "No Match" else (f"~{ref_callsign}" if ref_callsign else "No Match"),
                    f"{azimuth_deg:.1f}°" if not np.isnan(azimuth_deg) else "N/A",
                    f"{t_alt_val:.0f}" if not np.isnan(t_alt_val) else "N/A",
                    f"{adsb_alt_raw:.0f}" if not np.isnan(adsb_alt_raw) else "N/A",
                    f"{alt_diff_m:.0f}" if not np.isnan(alt_diff_m) else "N/A",
                    f"{alt_pct_err:.1f}%" if not np.isnan(alt_pct_err) else "N/A",
                    f"{t_vel_kmh:.1f}" if not np.isnan(t_vel_kmh) else "N/A",
                    f"{adsb_vel_kmh_raw:.1f}" if not np.isnan(adsb_vel_kmh_raw) else "N/A",
                    f"{vel_diff_kmh:.1f}" if not np.isnan(vel_diff_kmh) else "N/A",
                    f"{vel_pct_err:.1f}%" if not np.isnan(vel_pct_err) else "N/A",
                    f"{t_range_km:.1f}" if not np.isnan(t_range_km) else "N/A",
                    f"{true_range_km:.1f}" if not np.isnan(true_range_km) else "N/A",
                    f"{range_pct_err:.1f}%" if not np.isnan(range_pct_err) else "N/A",
                    f"{pos_error_m:.0f}" if not np.isnan(pos_error_m) else "N/A",
                )
                self.root.after(0, self.add_row_to_ui, table_row, json_file, matched_in_frame, len(targets), one_sdr_in_frame)

            if self.cumulative_records:
                df_eval = pd.DataFrame(self.cumulative_records)
                tmp_excel_path = os.path.join(eval_dir, "Radar_Evaluation_Results.tmp.xlsx")
                try:
                    with pd.ExcelWriter(tmp_excel_path, engine="openpyxl") as writer:
                        df_eval.to_excel(writer, sheet_name="Evaluation with Errors", index=False)
                    os.replace(tmp_excel_path, excel_path)
                except Exception as e:
                    print(f"[EVAL-ERR] Excel save failed ({excel_path}): {e}")
                    if os.path.exists(tmp_excel_path):
                        try:
                            os.remove(tmp_excel_path)
                        except OSError:
                            pass

            time.sleep(1.0)

    def add_row_to_ui(self, row, json_path, matched_cnt, total_cnt, one_sdr_cnt=0):
        self.tree.insert("", tk.END, values=row)
        children = self.tree.get_children()
        if children:
            self.tree.see(children[-1])
        self.status_var.set(
            f"Status: Logged={len(children)} | Frame targets={total_cnt} (1SDR={one_sdr_cnt}, Matched={matched_cnt}) | "
            f"Source={json_path} | Updated={time.strftime('%H:%M:%S')}"
        )


if __name__ == "__main__":
    root = tk.Tk()
    app = EvaluationApp(root)
    root.mainloop()