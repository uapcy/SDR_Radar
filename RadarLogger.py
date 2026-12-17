# RadarLogger.py
# Logs the C backend's JSON stream to radar_log_3d_<timestamp>.csv
# All geometry from PRadar.json. No hard-coded azimuths or non-real fallbacks.

import socket
import json
import csv
import time
import os
import math
from datetime import datetime, timezone

from validation_common import (
    load_config, sdr_to_tx_index, lla_to_ecef, ecef_to_lla,
    enu_to_ecef_offset, haversine,
)

HOST = "127.0.0.1"
PORT = 5052


def safe_float(val, default=float("nan"), lo=-1e7, hi=1e7):
    """Safely convert to float, rejecting None, NaN, Inf, and out-of-range
    values."""
    if val is None:
        return default
    try:
        f = float(val)
        if math.isnan(f) or math.isinf(f) or f < lo or f > hi:
            return default
        return f
    except (ValueError, TypeError):
        return default


def invert_bistatic_geometry(range_bistatic_m, azimuth_deg, tx, rx):
    d_tx_rx = haversine(rx["lat"], rx["lon"], tx["lat"], tx["lon"])
    bearing_rx_tx = math.degrees(math.atan2(
        math.sin(math.radians(tx["lon"] - rx["lon"])) * math.cos(math.radians(tx["lat"])),
        math.cos(math.radians(rx["lat"])) * math.sin(math.radians(tx["lat"]))
        - math.sin(math.radians(rx["lat"])) * math.cos(math.radians(tx["lat"]))
        * math.cos(math.radians(tx["lon"] - rx["lon"]))
    ))
    bearing_rx_tx = (bearing_rx_tx + 360.0) % 360.0
    phi_rad = math.radians(abs(azimuth_deg - bearing_rx_tx))

    r_min, r_max = 100.0, 200000.0
    for _ in range(60):
        r_mid = 0.5 * (r_min + r_max)
        d_tx_ac = math.sqrt(r_mid * r_mid + d_tx_rx * d_tx_rx
                            - 2.0 * r_mid * d_tx_rx * math.cos(phi_rad))
        calc = d_tx_ac + r_mid - d_tx_rx
        if calc > range_bistatic_m:
            r_max = r_mid
        else:
            r_min = r_mid
    true_range = 0.5 * (r_min + r_max)

    e = true_range * math.sin(math.radians(azimuth_deg))
    n = true_range * math.cos(math.radians(azimuth_deg))
    lat, lon, _ = _enu_to_geodetic(e, n, 0.0, rx["lat"], rx["lon"], rx["height"])
    return true_range, lat, lon, d_tx_rx


def _enu_to_geodetic(e, n, u, ref_lat, ref_lon, ref_h):
    ref = lla_to_ecef(ref_lat, ref_lon, ref_h)
    tgt = ref + enu_to_ecef_offset(e, n, u, ref_lat, ref_lon)
    return ecef_to_lla(tgt[0], tgt[1], tgt[2])


def _utc_iso():
    return datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


def main():
    if not os.path.exists("PRadar.json"):
        raise FileNotFoundError("PRadar.json is required for real mode.")
    cfg = load_config("PRadar.json")
    rx = cfg["sdr_position"]
    tx_list = cfg["transmitters"]
    yagi_az = float(rx["yagi_azimuth_deg"])
    beamwidth = float(rx["yagi_beamwidth_deg"])

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_file = f"radar_log_3d_{timestamp}.csv"

    header = [
        "UTC_Time", "SDR", "Target_ID", "Radar_Lat", "Radar_Lon",
        "Radar_Alt_m", "Range_m", "Velocity_ms", "Azimuth_deg",
        "True_Range_m", "Logger_Bisection_Lat", "Logger_Bisection_Lon",
        "Altitude_m", "Search_Radius_m",
        "bistatic_range_m", "yagi_azimuth_deg", "ellipse_residual_m",
        "track_uid", "json_emit_time", "json_recv_time",
        "radial_velocity_mps", "ukf_speed_mps",
    ]
    with open(log_file, "w", newline="") as f:
        csv.writer(f).writerow(header)

    print(f"=== Multi-SDR 3D Radar Logger (new format) ===")
    print(f"Logging to '{log_file}'  (Yagi azimuth {yagi_az:.1f}°, beamwidth {beamwidth:.1f}°)")

    last_dbg_time = 0.0

    while True:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.connect((HOST, PORT))
                f = sock.makefile("r")
                print(f"[{_utc_iso()}] Connected to PCL Server on port {PORT}.")

                while True:
                    line = f.readline()
                    if not line:
                        break
                    try:
                        data = json.loads(line)
                    except json.JSONDecodeError:
                        continue

                    emit_time = data.get("json_emit_time", "")
                    recv_time = _utc_iso()
                    total_logged = 0
                    unpositioned_count = 0

                    with open(log_file, "a", newline="") as f_out:
                        writer = csv.writer(f_out)

                        for sdr_idx in range(1, 4):
                            sdr_key = f"sdr{sdr_idx}"
                            sdr_name = f"SDR {sdr_idx}"
                            tx_idx = sdr_to_tx_index(sdr_name)
                            if tx_idx < 0 or tx_idx >= len(tx_list):
                                continue
                            tx = tx_list[tx_idx]
                            targets = data.get(sdr_key, [])
                            if not isinstance(targets, list):
                                continue

                            for t in targets:
                                pos_valid = bool(t.get("position_valid", False))
                                radar_lat = safe_float(t.get("latitude"),     float("nan"))
                                radar_lon = safe_float(t.get("longitude"),    float("nan"))
                                radar_alt = safe_float(t.get("altitude"),     float("nan"))
                                rng       = safe_float(t.get("range_m"),      float("nan"))
                                vel       = safe_float(t.get("velocity"),     float("nan"))
                                az        = safe_float(t.get("azimuth"),      float("nan"))
                                bistatic  = safe_float(t.get("bistatic_range_m"), float("nan"))
                                ellipse_res = safe_float(t.get("ellipse_residual_m"), float("nan"))
                                raw_uid = t.get("track_uid", t.get("id"))
                                track_uid = int(raw_uid) if raw_uid is not None else float("nan")
                                yagi_from_backend = safe_float(t.get("yagi_azimuth_deg"), float("nan"))

                                radial_velocity_f = safe_float(t.get("radial_velocity_mps"), float("nan"))
                                ukf_speed_f       = safe_float(t.get("ukf_speed_mps"),       float("nan"))

                                if pos_valid and (not math.isnan(az)) and (not math.isnan(bistatic)) and bistatic > 0:
                                    true_range, est_lat, est_lon, _ = invert_bistatic_geometry(
                                        bistatic, az, tx, rx)
                                    search_radius = true_range * math.tan(
                                        math.radians(beamwidth / 2.0))
                                else:
                                    true_range = float("nan")
                                    est_lat = float("nan")
                                    est_lon = float("nan")
                                    search_radius = float("nan")
                                    unpositioned_count += 1

                                def _cell(v, digits=None):
                                    if v is None or (isinstance(v, float) and math.isnan(v)):
                                        return ""
                                    if digits is None:
                                        return v
                                    return round(v, digits)

                                writer.writerow([
                                    recv_time,
                                    sdr_name,
                                    _cell(track_uid),
                                    _cell(radar_lat, 6), _cell(radar_lon, 6), _cell(radar_alt, 2),
                                    _cell(rng, 1), _cell(vel, 2), _cell(az, 2),
                                    _cell(true_range, 1),
                                    _cell(est_lat, 6), _cell(est_lon, 6),
                                    _cell(radar_alt, 2),
                                    _cell(search_radius, 1),
                                    _cell(bistatic, 1),
                                    _cell(yagi_from_backend, 2),
                                    _cell(ellipse_res, 2),
                                    _cell(track_uid),
                                    emit_time, recv_time,
                                    _cell(radial_velocity_f, 2),
                                    _cell(ukf_speed_f, 2),
                                ])
                                total_logged += 1

                    now = time.time()
                    if total_logged > 0 and (now - last_dbg_time) >= 3.0:
                        print(f"[LOGGER-DBG] Logged={total_logged} (unpositioned={unpositioned_count})")
                        last_dbg_time = now

        except ConnectionRefusedError:
            time.sleep(2)
        except KeyboardInterrupt:
            print("\nLogger stopped by user.")
            break
        except Exception as e:
            print(f"\nError: {e}")
            time.sleep(2)


if __name__ == "__main__":
    main()