import os
import sys
import time
import math
import json
from datetime import datetime, timezone


def load_config(config_path="PRadar.json"):
    if not os.path.exists(config_path):
        raise FileNotFoundError(f"{config_path} is required for real mode.")
    with open(config_path, 'r', encoding='utf-8') as f:
        cfg = json.load(f)
    sdr_pos = cfg["sdr_position"]
    rx_lat = float(sdr_pos["lat"])
    rx_lon = float(sdr_pos["lon"])
    rx_height = float(sdr_pos["height"])
    transmitters = cfg["transmitters"]
    return rx_lat, rx_lon, rx_height, transmitters


RX_LAT, RX_LON, RX_HEIGHT, TRANSMITTERS = load_config()


def haversine_distance(lat1, lon1, lat2, lon2):
    R = 6371000.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi/2)**2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda/2)**2
    return 2 * R * math.asin(math.sqrt(a))


def compute_true_bistatic_range_m(ac_lat, ac_lon, ac_alt_m, tx):
    d_rx_2d = haversine_distance(RX_LAT, RX_LON, ac_lat, ac_lon)
    dz_rx = ac_alt_m - RX_HEIGHT
    r_rx = math.sqrt(d_rx_2d ** 2 + dz_rx ** 2)

    d_tx_2d = haversine_distance(float(tx["lat"]), float(tx["lon"]), ac_lat, ac_lon)
    dz_tx = ac_alt_m - float(tx["height"])
    r_tx = math.sqrt(d_tx_2d ** 2 + dz_tx ** 2)
    return r_tx + r_rx


def update_radar_biases(apply_to_pradar=False):
    frame_file = "latest_radar_frame.json"
    config_path = "PRadar.json"
    suggestion_path = "adsb_calibration_suggestions.json"

    mode_label = "LIVE-APPLY (--apply)" if apply_to_pradar else "READ-ONLY SUGGESTION MODE"
    print(f"[INFO] ADS-B Calibrator started [{mode_label}] (RX Lat: {RX_LAT}, Lon: {RX_LON})...")

    smooth_biases = [float(tx.get("range_bias_m", 0.0)) for tx in TRANSMITTERS[:3]]
    while len(smooth_biases) < 3:
        smooth_biases.append(0.0)

    alpha = 0.15
    last_print = 0.0
    sample_counts = [0, 0, 0]

    while True:
        try:
            if os.path.exists(frame_file):
                with open(frame_file, mode='r', encoding='utf-8') as f:
                    frame = json.load(f)

                targets = frame.get("targets", []) or []
                one_sdr_obs = frame.get("one_sdr_observations", []) or []
                adsb_list = frame.get("ads_b", []) or []
                adsb_by_callsign = {a.get("callsign"): a for a in adsb_list if a.get("callsign")}

                if one_sdr_obs:
                    print(f"[CALIB-1SDR-DBG] observed {len(one_sdr_obs)} 1-SDR entries (no 2D/3D position; excluded from range_bias update)")

                updated_any = False
                for t in targets:
                    cs = t.get("matched_callsign", "No Match")
                    if cs == "No Match" or cs not in adsb_by_callsign:
                        print(f"[CALIB-EXTRA-DBG] skip callsign={cs} uid={t.get('track_uid')} in_adsb={cs in adsb_by_callsign}")
                        continue

                    pos_valid = t.get("position_valid", True)
                    if pos_valid is False:
                        print(f"[CALIB-EXTRA-DBG] skip callsign={cs} uid={t.get('track_uid')} position_valid=False")
                        continue

                    meas_bist_m = t.get("bistatic_range_m")
                    if meas_bist_m is None or math.isnan(float(meas_bist_m)) or float(meas_bist_m) <= 0.0:
                        print(f"[CALIB-EXTRA-DBG] skip callsign={cs} invalid bistatic_range_m={meas_bist_m}")
                        continue
                    meas_bist_m = float(meas_bist_m)

                    ac = adsb_by_callsign[cs]
                    ac_lat = ac.get("latitude")
                    ac_lon = ac.get("longitude")
                    ac_alt = ac.get("alt")
                    if ac_lat is None or ac_lon is None or ac_alt is None:
                        print(f"[CALIB-EXTRA-DBG] skip callsign={cs} missing ADS-B lla/alt")
                        continue

                    sdr_idx = int(t.get("detecting_sdr", -1))
                    if sdr_idx < 0 or sdr_idx >= len(TRANSMITTERS):
                        print(f"[CALIB-EXTRA-DBG] skip callsign={cs} invalid sdr_idx={sdr_idx}")
                        continue

                    tx = TRANSMITTERS[sdr_idx]
                    d_tx_rx = haversine_distance(float(tx["lat"]), float(tx["lon"]), RX_LAT, RX_LON)
                    if meas_bist_m < d_tx_rx:
                        print(f"[CALIB-EXTRA-DBG] skip callsign={cs} sdr={sdr_idx} meas_bist={meas_bist_m:.1f} < d_tx_rx={d_tx_rx:.1f}")
                        continue

                    true_bist_m = compute_true_bistatic_range_m(float(ac_lat), float(ac_lon), float(ac_alt), tx)
                    current_bias = float(tx.get("range_bias_m", 0.0))
                    residual_bias_m = (meas_bist_m + current_bias) - true_bist_m
                    dim_mode = t.get("dimension_mode", 3)
                    pos_err_m = t.get("position_error_m")
                    print(f"[CALIB-EXTRA-DBG] eval callsign={cs} sdr={sdr_idx} dim={dim_mode} pos_err={pos_err_m} meas_bist={meas_bist_m:.1f} true_bist={true_bist_m:.1f} res_bias={residual_bias_m:.1f}")

                    if abs(residual_bias_m) <= 15000.0:
                        smooth_biases[sdr_idx] += alpha * (residual_bias_m - smooth_biases[sdr_idx])
                        smooth_biases[sdr_idx] = max(-15000.0, min(15000.0, smooth_biases[sdr_idx]))
                        sample_counts[sdr_idx] += 1
                        updated_any = True
                        print(f"[CALIB-EXTRA-DBG] accepted sdr={sdr_idx} n={sample_counts[sdr_idx]} smooth_bias={smooth_biases[sdr_idx]:.1f}")
                    else:
                        print(f"[CALIB-EXTRA-DBG] rejected res_bias={residual_bias_m:.1f} (>15000m) for callsign={cs}")

                if updated_any:
                    payload = {
                        "updated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
                        "suggested_range_bias_m": [round(b, 1) for b in smooth_biases],
                        "matched_sample_counts": sample_counts
                    }
                    with open(suggestion_path, 'w', encoding='utf-8') as sf:
                        json.dump(payload, sf, indent=2)

                    if apply_to_pradar and os.path.exists(config_path):
                        with open(config_path, 'r', encoding='utf-8') as cf:
                            pradar_cfg = json.load(cf)
                        for idx, tx in enumerate(pradar_cfg.get("transmitters", [])):
                            if idx < len(smooth_biases):
                                tx["range_bias_m"] = round(smooth_biases[idx], 1)
                        with open(config_path, 'w', encoding='utf-8') as cf:
                            json.dump(pradar_cfg, cf, indent=2)

                now = time.time()
                if (now - last_print) >= 15.0:
                    b_str = (f"TX1={smooth_biases[0]:.1f}m(n={sample_counts[0]}) "
                             f"TX2={smooth_biases[1]:.1f}m(n={sample_counts[1]}) "
                             f"TX3={smooth_biases[2]:.1f}m(n={sample_counts[2]})")
                    dest = config_path if apply_to_pradar else suggestion_path
                    print(f"[CALIB-DBG] Saved {dest} -> {b_str}")
                    last_print = now

        except Exception as e:
            print(f"[ERROR] Calibrator error: {e}")

        time.sleep(5)


if __name__ == "__main__":
    apply_flag = "--apply" in sys.argv
    update_radar_biases(apply_to_pradar=apply_flag)