import os
import time
import json
import csv
import math
import socket
import threading
from datetime import datetime, timezone


def load_config(config_path="PRadar.json"):
    if not os.path.exists(config_path):
        raise FileNotFoundError(f"{config_path} is required for real mode.")
    with open(config_path, 'r', encoding='utf-8') as f:
        cfg = json.load(f)
    sdr_pos = cfg["sdr_position"]
    val = cfg.get("validation", {})
    max_age_s = float(val.get("time_window_s", 0.5)) * 120.0
    if max_age_s < 30.0:
        max_age_s = 60.0
    transmitters = cfg.get("transmitters", [])
    return (
        float(sdr_pos["lat"]),
        float(sdr_pos["lon"]),
        float(sdr_pos.get("height", 0.0)),
        max_age_s,
        transmitters,
    )


RX_LAT, RX_LON, RX_HEIGHT, ADSB_MAX_AGE_S, TRANSMITTERS = load_config()

latest_socket_targets = []
latest_socket_targets_3d = []
latest_socket_targets_2d = []
latest_one_sdr_observations = []
latest_signal_metrics = []
socket_lock = threading.Lock()
last_socket_rx_time = 0.0


def radar_socket_listener(host='127.0.0.1', port=5051):
    global latest_socket_targets, latest_socket_targets_3d, latest_socket_targets_2d, latest_one_sdr_observations, latest_signal_metrics, last_socket_rx_time
    print(f"[INFO] Radar socket listener connecting to {host}:{port}...")
    while True:
        s = None
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(60.0)
            s.connect((host, port))
            print(f"[INFO] Connected to C-Backend radar socket on port {port}")
            buffer = ""
            while True:
                data = s.recv(8192)
                if not data:
                    break
                buffer += data.decode('utf-8', errors='ignore')
                while '\n' in buffer:
                    line, buffer = buffer.split('\n', 1)
                    line = line.strip()
                    if line:
                        try:
                            pkt = json.loads(line)
                            with socket_lock:
                                last_socket_rx_time = time.time()
                                if "targets" in pkt and isinstance(pkt["targets"], list):
                                    latest_socket_targets = pkt["targets"]
                                if "targets_3d" in pkt and isinstance(pkt["targets_3d"], list):
                                    latest_socket_targets_3d = pkt["targets_3d"]
                                if "targets_2d" in pkt and isinstance(pkt["targets_2d"], list):
                                    latest_socket_targets_2d = pkt["targets_2d"]
                                if "one_sdr_observations" in pkt and isinstance(pkt["one_sdr_observations"], list):
                                    latest_one_sdr_observations = pkt["one_sdr_observations"]
                                if "signal_metrics" in pkt and isinstance(pkt["signal_metrics"], list):
                                    latest_signal_metrics = pkt["signal_metrics"]
                        except json.JSONDecodeError:
                            pass
        except Exception as e:
            print(f"[WARN] Socket connection lost/retry: {e}")
            time.sleep(2.0)
        finally:
            if s is not None:
                try:
                    s.close()
                except Exception:
                    pass


def haversine_distance(lat1, lon1, lat2, lon2):
    R = 6371000.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi/2)**2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda/2)**2
    return 2 * R * math.asin(math.sqrt(a))


def calculate_azimuth(lat1, lon1, lat2, lon2):
    lat1_rad = math.radians(lat1)
    lat2_rad = math.radians(lat2)
    d_lon = math.radians(lon2 - lon1)
    x = math.sin(d_lon) * math.cos(lat2_rad)
    y = math.cos(lat1_rad) * math.sin(lat2_rad) - math.sin(lat1_rad) * math.cos(lat2_rad) * math.cos(d_lon)
    bearing = math.atan2(x, y)
    return (math.degrees(bearing) + 360.0) % 360.0


def angular_diff_deg(a, b):
    diff = abs((a - b + 180.0) % 360.0 - 180.0)
    return diff


def compute_true_bistatic_range_m(ac_lat, ac_lon, ac_alt_m, tx):
    d_rx_2d = haversine_distance(RX_LAT, RX_LON, ac_lat, ac_lon)
    dz_rx = ac_alt_m - RX_HEIGHT
    r_rx = math.sqrt(d_rx_2d ** 2 + dz_rx ** 2)

    d_tx_2d = haversine_distance(float(tx["lat"]), float(tx["lon"]), ac_lat, ac_lon)
    dz_tx = ac_alt_m - float(tx["height"])
    r_tx = math.sqrt(d_tx_2d ** 2 + dz_tx ** 2)
    return r_tx + r_rx


def parse_utc_age_s(time_str, now_utc_ts):
    if not time_str:
        return None
    try:
        dt = datetime.strptime(time_str.strip(), "%Y-%m-%d %H:%M:%S").replace(tzinfo=timezone.utc)
        return now_utc_ts - dt.timestamp()
    except Exception:
        return None


def parse_optional_float(val):
    if val is None:
        return None
    s = str(val).strip()
    if s == "" or s.lower() == "none" or s.lower() == "nan":
        return None
    try:
        f = float(s)
        return f if math.isfinite(f) else None
    except Exception:
        return None


def normalize_target_dim(t_item, default_dim="3D"):
    raw_dim = t_item.get("target_dim")
    if raw_dim in ("2D", "3D"):
        return raw_dim
    raw_mode = t_item.get("dimension_mode")
    if raw_mode is not None:
        try:
            return "2D" if int(raw_mode) == 2 else "3D"
        except Exception:
            pass
    return default_dim


def build_one_sdr_validation_entries(raw_1sdr_obs, adsb_list):
    validated_entries = []
    for idx, obs in enumerate(raw_1sdr_obs[:10]):
        s_idx = int(obs.get("sdr_index", obs.get("detecting_sdr", 0)))
        bist_m = parse_optional_float(obs.get("bistatic_range_m"))
        vel_mps = parse_optional_float(obs.get("velocity"))
        dop_hz = parse_optional_float(obs.get("doppler_hz"))
        snr_db = parse_optional_float(obs.get("peak_snr_db"))
        az_deg = parse_optional_float(obs.get("azimuth"))

        tx = TRANSMITTERS[s_idx] if (0 <= s_idx < len(TRANSMITTERS)) else None
        freq_mhz = parse_optional_float(obs.get("tx_freq_mhz"))
        if freq_mhz is None and tx is not None:
            freq_hz_val = parse_optional_float(tx.get("freq_hz"))
            if freq_hz_val is not None:
                freq_mhz = freq_hz_val / 1e6

        best_bist_ref = None
        best_vel_ref = None
        best_az_ref = None
        bist_err_pct = None
        vel_err_pct = None
        az_err_pct = None

        if bist_m is not None and bist_m > 0.0 and tx is not None:
            min_bist_diff = float('inf')
            for a in adsb_list:
                a_lat = parse_optional_float(a.get("latitude"))
                a_lon = parse_optional_float(a.get("longitude"))
                a_alt = parse_optional_float(a.get("alt"))
                if a_lat is None or a_lon is None or a_alt is None:
                    continue
                true_bist_m = compute_true_bistatic_range_m(a_lat, a_lon, a_alt, tx)
                diff_m = abs(bist_m - true_bist_m)
                if diff_m < min_bist_diff:
                    min_bist_diff = diff_m
                    a_vel = parse_optional_float(a.get("velocity"))
                    s_diff = abs(vel_mps - a_vel) if (vel_mps is not None and a_vel is not None) else None
                    s_pct = ((s_diff / abs(a_vel)) * 100.0) if (s_diff is not None and a_vel is not None and abs(a_vel) > 1e-6) else None
                    r_pct = ((diff_m / abs(true_bist_m)) * 100.0) if abs(true_bist_m) > 1e-6 else None
                    best_bist_ref = {
                        "candidate_callsign": a.get("callsign"),
                        "true_bistatic_range_m": true_bist_m,
                        "bistatic_diff_m": diff_m,
                        "bistatic_range_error_pct": r_pct,
                        "adsb_velocity_mps": a_vel,
                        "speed_diff_mps": s_diff,
                        "speed_error_pct": s_pct,
                    }

        if best_bist_ref is not None:
            bist_err_pct = best_bist_ref.get("bistatic_range_error_pct")

        if vel_mps is not None and adsb_list:
            min_vel_diff = float('inf')
            for a in adsb_list:
                a_vel = parse_optional_float(a.get("velocity"))
                if a_vel is None:
                    continue
                v_diff = abs(vel_mps - a_vel)
                if v_diff < min_vel_diff:
                    min_vel_diff = v_diff
                    v_pct = ((v_diff / abs(a_vel)) * 100.0) if abs(a_vel) > 1e-6 else None
                    best_vel_ref = {
                        "candidate_callsign": a.get("callsign"),
                        "adsb_velocity_mps": a_vel,
                        "speed_diff_mps": v_diff,
                        "speed_error_pct": v_pct,
                    }

        if best_vel_ref is not None:
            vel_err_pct = best_vel_ref.get("speed_error_pct")
        elif best_bist_ref is not None:
            vel_err_pct = best_bist_ref.get("speed_error_pct")

        if az_deg is not None and adsb_list:
            min_az_diff = float('inf')
            for a in adsb_list:
                a_lat = parse_optional_float(a.get("latitude"))
                a_lon = parse_optional_float(a.get("longitude"))
                if a_lat is None or a_lon is None:
                    continue
                true_az = calculate_azimuth(RX_LAT, RX_LON, a_lat, a_lon)
                a_diff = angular_diff_deg(az_deg % 360.0, true_az)
                if a_diff < min_az_diff:
                    min_az_diff = a_diff
                    a_pct = ((a_diff / abs(true_az)) * 100.0) if abs(true_az) > 1e-6 else None
                    best_az_ref = {
                        "candidate_callsign": a.get("callsign"),
                        "true_azimuth_deg": true_az,
                        "azimuth_diff_deg": a_diff,
                        "azimuth_error_pct": a_pct,
                    }
            if best_az_ref is not None:
                az_err_pct = best_az_ref.get("azimuth_error_pct")

        entry = dict(obs)
        entry["target_dim"] = "1SDR"
        entry["dimension_mode"] = 1
        entry["sdr_index"] = s_idx
        entry["detecting_sdr"] = s_idx
        entry["tx_freq_mhz"] = freq_mhz
        entry["position_valid"] = False
        entry["matched_callsign"] = "No Match"
        entry["adsb_bistatic_reference"] = best_bist_ref
        entry["adsb_speed_reference"] = best_vel_ref
        entry["adsb_azimuth_reference"] = best_az_ref
        entry["bistatic_range_error_pct"] = bist_err_pct
        entry["speed_error_pct"] = vel_err_pct
        entry["azimuth_error_pct"] = az_err_pct
        validated_entries.append(entry)

        print(f"[BRIDGE-1SDR-VAL] idx={idx} sdr={s_idx} freq={freq_mhz}MHz r_bin={obs.get('range_bin')} "
              f"d_bin={obs.get('doppler_bin')} d_hz={dop_hz} bist_m={bist_m} vel_mps={vel_mps} snr_db={snr_db} "
              f"bist_err_pct={bist_err_pct} spd_err_pct={vel_err_pct} az_err_pct={az_err_pct} "
              f"bist_ref={best_bist_ref} vel_ref={best_vel_ref}")

    return validated_entries


def run_bridge():
    print(f"[INFO] Starting NEMESIS Radar Bridge (RX Lat: {RX_LAT}, Lon: {RX_LON}, max_age={ADSB_MAX_AGE_S:.1f}s)...")
    csv_file = "adsb_local_reference.csv"
    json_output = "latest_radar_frame.json"

    t = threading.Thread(target=radar_socket_listener, daemon=True)
    t.start()

    last_diag_print = 0.0

    while True:
        try:
            now = time.time()
            now_utc_ts = datetime.now(timezone.utc).timestamp()
            with socket_lock:
                if (now - last_socket_rx_time) < 15.0:
                    radar_targets = list(latest_socket_targets)
                    raw_3d = list(latest_socket_targets_3d)
                    raw_2d = list(latest_socket_targets_2d)
                    raw_1sdr = list(latest_one_sdr_observations)
                else:
                    radar_targets = []
                    raw_3d = []
                    raw_2d = []
                    raw_1sdr = []
                metrics_snapshot = list(latest_signal_metrics)

            adsb_list = []
            skipped_stale_adsb = 0
            skipped_parse_adsb = 0
            if os.path.exists(csv_file):
                with open(csv_file, mode='r', encoding='utf-8') as f:
                    reader = csv.DictReader(f)
                    rows = list(reader)
                    recent_rows = rows[-200:] if len(rows) > 200 else rows
                    latest_by_icao = {}
                    for r in recent_rows:
                        icao = r.get('icao24')
                        if not icao:
                            continue
                        age_s = parse_utc_age_s(r.get('time'), now_utc_ts)
                        if age_s is not None and age_s > ADSB_MAX_AGE_S:
                            skipped_stale_adsb += 1
                            if (now - last_diag_print) >= 2.0:
                                print(f"[BRIDGE-EXTRA-DBG] stale_adsb icao={icao.strip()} cs={str(r.get('callsign') or '').strip()} age_s={age_s:.1f} max_age={ADSB_MAX_AGE_S:.1f}")
                            continue
                        latest_by_icao[icao] = r

                    candidates = []
                    for r in latest_by_icao.values():
                        try:
                            lat_val = parse_optional_float(r.get('latitude'))
                            lon_val = parse_optional_float(r.get('longitude'))
                            if lat_val is None or lon_val is None:
                                skipped_parse_adsb += 1
                                print(f"[BRIDGE-EXTRA-DBG] adsb_missing_coords icao={str(r.get('icao24') or '').strip()} cs={str(r.get('callsign') or '').strip()}")
                                continue

                            alt = parse_optional_float(r.get('baro_altitude'))
                            vel = parse_optional_float(r.get('velocity'))

                            dist_m = haversine_distance(RX_LAT, RX_LON, lat_val, lon_val)
                            range_km = dist_m / 1000.0

                            if range_km <= 120.0:
                                cs_clean = str(r.get('callsign') or '').strip()
                                icao_clean = str(r.get('icao24') or '').strip()
                                candidates.append((range_km, {
                                    "callsign": cs_clean if cs_clean else icao_clean,
                                    "icao24": icao_clean,
                                    "latitude": lat_val,
                                    "longitude": lon_val,
                                    "alt": alt,
                                    "velocity": vel,
                                    "range_km": range_km
                                }))
                        except Exception as adsb_err:
                            skipped_parse_adsb += 1
                            print(f"[BRIDGE-EXTRA-DBG] adsb_row_err icao={r.get('icao24')} err={adsb_err}")
                            continue

                    candidates.sort(key=lambda item: item[0])
                    adsb_list = [item[1] for item in candidates[:10]]
                    if (now - last_diag_print) >= 2.0:
                        print(f"[BRIDGE-EXTRA-DBG] adsb_summary total_rows={len(rows)} recent={len(recent_rows)} unique_icao={len(latest_by_icao)} in_120km={len(candidates)} emitted={len(adsb_list)} stale={skipped_stale_adsb} err={skipped_parse_adsb}")
            else:
                if (now - last_diag_print) >= 2.0:
                    print(f"[BRIDGE-EXTRA-DBG] csv_missing path={os.path.abspath(csv_file)}")

            combined_items = []
            for item in radar_targets[:10]:
                combined_items.append((item, normalize_target_dim(item, "3D")))
            if not radar_targets:
                for item in raw_3d[:10]:
                    combined_items.append((item, "3D"))
                for item in raw_2d[:10]:
                    combined_items.append((item, "2D"))

            processed_targets = []
            processed_3d = []
            processed_2d = []
            matched_count = 0
            match_debug_items = []
            used_icaos = set()

            for t_item, dim_label in combined_items[:10]:
                t_lat = t_item.get("latitude")
                t_lon = t_item.get("longitude")
                t_alt = t_item.get("altitude")
                t_vel = t_item.get("velocity")
                t_bist = parse_optional_float(t_item.get("bistatic_range_m"))
                if t_bist is None:
                    t_bist = parse_optional_float(t_item.get("range_m"))
                t_az = parse_optional_float(t_item.get("azimuth"))
                pos_ok = t_item.get("position_valid", True)

                match_callsign = "No Match"
                pos_error_m = None
                pos_error_pct = None
                vel_error = None
                vel_error_pct = None
                alt_error_m = None
                alt_error_pct = None
                range_error_m = None
                range_error_pct = None
                az_error_deg = None
                az_error_pct = None

                if (pos_ok is not False and t_lat is not None and t_lon is not None
                        and not math.isnan(float(t_lat)) and not math.isnan(float(t_lon))):
                    best_match = None
                    min_score = float('inf')

                    for a in adsb_list:
                        icao_key = a.get('icao24') or a.get('callsign')
                        if icao_key in used_icaos:
                            continue
                        dist = haversine_distance(float(t_lat), float(t_lon), a['latitude'], a['longitude'])
                        alt_valid = (t_alt is not None and not math.isnan(float(t_alt)) and a['alt'] is not None and not math.isnan(float(a['alt'])))
                        alt_diff = abs(float(t_alt) - float(a['alt'])) if alt_valid else 0.0
                        if dist <= 15000.0 and (not alt_valid or alt_diff <= 3000.0):
                            score = dist + (alt_diff * 0.8)
                            if score < min_score:
                                min_score = score
                                best_match = a
                        else:
                            print(f"[BRIDGE-EXTRA-DBG] cand_reject uid={t_item.get('track_uid')} cs={a.get('callsign')} dist={dist:.0f}m alt_diff={alt_diff:.0f}m")

                    if best_match:
                        icao_key = best_match.get('icao24') or best_match.get('callsign')
                        if icao_key:
                            used_icaos.add(icao_key)
                        match_callsign = best_match['callsign']
                        pos_error_m = haversine_distance(float(t_lat), float(t_lon), best_match['latitude'], best_match['longitude'])
                        rx_to_adsb_m = haversine_distance(RX_LAT, RX_LON, best_match['latitude'], best_match['longitude'])
                        if rx_to_adsb_m > 1e-6:
                            pos_error_pct = (pos_error_m / rx_to_adsb_m) * 100.0

                        if t_alt is not None and not math.isnan(float(t_alt)) and best_match['alt'] is not None and not math.isnan(float(best_match['alt'])):
                            alt_error_m = abs(float(t_alt) - float(best_match['alt']))
                            if abs(float(best_match['alt'])) > 1e-6:
                                alt_error_pct = (alt_error_m / abs(float(best_match['alt']))) * 100.0

                        if t_vel is not None and not math.isnan(float(t_vel)) and best_match['velocity'] is not None:
                            vel_error = abs(float(t_vel) - best_match['velocity'])
                            if abs(float(best_match['velocity'])) > 1e-6:
                                vel_error_pct = (vel_error / abs(float(best_match['velocity']))) * 100.0

                        sdr_i_raw = t_item.get("detecting_sdr")
                        tx_i = int(sdr_i_raw) if (sdr_i_raw is not None and 0 <= int(sdr_i_raw) < len(TRANSMITTERS)) else 0
                        if t_bist is not None and TRANSMITTERS and best_match['alt'] is not None:
                            true_bist_m = compute_true_bistatic_range_m(
                                best_match['latitude'], best_match['longitude'], float(best_match['alt']), TRANSMITTERS[tx_i]
                            )
                            range_error_m = abs(t_bist - true_bist_m)
                            if abs(true_bist_m) > 1e-6:
                                range_error_pct = (range_error_m / abs(true_bist_m)) * 100.0

                        if t_az is not None:
                            true_az = calculate_azimuth(RX_LAT, RX_LON, best_match['latitude'], best_match['longitude'])
                            az_error_deg = angular_diff_deg(t_az % 360.0, true_az)
                            if abs(true_az) > 1e-6:
                                az_error_pct = (az_error_deg / abs(true_az)) * 100.0

                        matched_count += 1
                        alt_str = f"{float(t_alt):.0f}" if (t_alt is not None and not math.isnan(float(t_alt))) else "N/A"
                        vel_str = f"{float(t_vel):.1f}" if (t_vel is not None and not math.isnan(float(t_vel))) else "N/A"
                        adsb_alt_str = f"{best_match['alt']:.0f}" if best_match['alt'] is not None else "N/A"
                        adsb_vel_str = f"{best_match['velocity']:.1f}" if best_match['velocity'] is not None else "N/A"
                        match_debug_items.append(
                            f"{match_callsign}[{dim_label}](posErr={pos_error_m:.0f}m, alt={alt_str}/{adsb_alt_str}m, "
                            f"vel={vel_str}/{adsb_vel_str}m/s)"
                        )
                        print(f"[BRIDGE-MATCH-PCT] uid={t_item.get('track_uid')} cs={match_callsign} dim={dim_label} "
                              f"pos_err_pct={pos_error_pct} alt_err_pct={alt_error_pct} vel_err_pct={vel_error_pct} "
                              f"rng_err_pct={range_error_pct} az_err_pct={az_error_pct}")
                else:
                    print(f"[BRIDGE-EXTRA-DBG] skip_match uid={t_item.get('track_uid')} dim={dim_label} pos_ok={pos_ok} lla=({t_lat},{t_lon})")

                t_copy = dict(t_item)
                t_copy["target_dim"] = dim_label
                t_copy["dimension_mode"] = 2 if dim_label == "2D" else 3
                t_copy["matched_callsign"] = match_callsign
                t_copy["position_error_m"] = pos_error_m
                t_copy["position_error_pct"] = pos_error_pct
                t_copy["altitude_error_m"] = alt_error_m
                t_copy["altitude_error_pct"] = alt_error_pct
                t_copy["velocity_error_m"] = vel_error
                t_copy["velocity_error_pct"] = vel_error_pct
                t_copy["range_error_m"] = range_error_m
                t_copy["range_error_pct"] = range_error_pct
                t_copy["azimuth_error_deg"] = az_error_deg
                t_copy["azimuth_error_pct"] = az_error_pct
                processed_targets.append(t_copy)
                if dim_label == "2D":
                    processed_2d.append(t_copy)
                else:
                    processed_3d.append(t_copy)

            one_sdr_validated = build_one_sdr_validation_entries(raw_1sdr, adsb_list)

            if (now - last_diag_print) >= 2.0:
                snr_str = ""
                if metrics_snapshot:
                    snrs = [f"{float(m.get('snr', 0.0)):.1f}dB" for m in metrics_snapshot[:6]]
                    snr_str = f" | Ch_SNRs=[{', '.join(snrs)}]"
                match_detail = f" | Matches=[{'; '.join(match_debug_items)}]" if match_debug_items else ""
                print(f"[BRIDGE-DBG] Verified_Targets={len(processed_targets)} (3D={len(processed_3d)}, 2D={len(processed_2d)}, 1SDR={len(one_sdr_validated)}) | "
                      f"ADSB_max10={len(adsb_list)} (stale_skip={skipped_stale_adsb}) | Matched={matched_count}{snr_str}{match_detail}")
                last_diag_print = now

            frame_data = {
                "timestamp": now,
                "targets": processed_targets,
                "targets_3d": processed_3d,
                "targets_2d": processed_2d,
                "one_sdr_observations": one_sdr_validated,
                "ads_b": adsb_list
            }

            tmp_output = json_output + ".tmp"
            with open(tmp_output, "w", encoding="utf-8") as jf:
                json.dump(frame_data, jf, indent=2)
            os.replace(tmp_output, json_output)

        except Exception as e:
            print(f"[ERROR] Bridge sync error: {e}")

        time.sleep(1.0)


if __name__ == "__main__":
    run_bridge()