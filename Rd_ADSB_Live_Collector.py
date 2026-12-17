import os
import time
import csv
import json
import math
from datetime import datetime, timezone
import requests

print(f"[FILE] Running: {os.path.basename(__file__)}")

KNOTS_TO_MPS = 0.514444
FEET_TO_METERS = 0.3048


def set_console_title(title):
    if os.name == 'nt':
        os.system(f"title {title}")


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
    with open(resolved_cfg, 'r', encoding='utf-8') as f:
        cfg = json.load(f)
    sdr_pos = cfg["sdr_position"]
    rx_lat = float(sdr_pos["lat"])
    rx_lon = float(sdr_pos["lon"])
    val = cfg.get("validation", {})
    centre = val.get("adsb_api_centre", {})
    radius_nm = centre.get("radius_nm", 65.0)
    return rx_lat, rx_lon, radius_nm


RX_LAT, RX_LON, CYPRUS_RADIUS_NM = load_config()


def haversine_distance(lat1, lon1, lat2, lon2):
    R = 6371000.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi/2)**2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda/2)**2
    return 2 * R * math.asin(math.sqrt(a))


def run_live_collector(output_file="adsb_local_reference.csv", interval_seconds=10):
    set_console_title("Rd_ADSB_Live_Collector_3.py - NEMESIS Live ADS-B Collector")
    print("===================================================")
    print("  Rd_ADSB_Live_Collector_3.py - LIVE ADS-B COLLECTOR")
    print("===================================================\n")

    script_dir = os.path.dirname(os.path.abspath(__file__))
    resolved_output = output_file if os.path.isabs(output_file) else os.path.join(script_dir, output_file)

    url = f"https://api.adsb.lol/v2/point/{RX_LAT}/{RX_LON}/{CYPRUS_RADIUS_NM}"
    print(f"[INFO] SDR Station Position: Lat {RX_LAT}, Lon {RX_LON}")
    print(f"[INFO] Endpoint: {url}")
    print(f"[INFO] Writing SI-converted data (alt=m, vel=m/s) to '{resolved_output}'. Press Ctrl+C to stop.\n")

    file_exists = os.path.exists(resolved_output)
    with open(resolved_output, mode='a', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        if not file_exists:
            writer.writerow(['time', 'icao24', 'callsign', 'latitude', 'longitude', 'baro_altitude', 'velocity', 'true_track'])

    try:
        while True:
            current_time_str = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S")
            try:
                response = requests.get(url, timeout=15)
                if response.status_code == 200:
                    data = response.json()
                    aircraft_list = data.get('ac', [])
                    count = 0
                    skipped_distance = 0
                    skipped_missing_fields = 0
                    candidates = []
                    if aircraft_list:
                        for s in aircraft_list:
                            lat = s.get('lat')
                            lon = s.get('lon')
                            if lat is not None and lon is not None:
                                dist_to_rx_m = haversine_distance(RX_LAT, RX_LON, float(lat), float(lon))
                                if dist_to_rx_m <= 120000.0:
                                    candidates.append((dist_to_rx_m, s))
                                else:
                                    skipped_distance += 1
                            else:
                                skipped_missing_fields += 1

                        candidates.sort(key=lambda item: item[0])
                        selected_candidates = candidates[:10]
                        sample_dbg = ""

                        if selected_candidates:
                            with open(resolved_output, mode='a', newline='', encoding='utf-8') as f:
                                writer = csv.writer(f)
                                for dist_m, s in selected_candidates:
                                    lat = s.get('lat')
                                    lon = s.get('lon')
                                    icao24 = s.get('hex')
                                    callsign = s.get('flight')
                                    callsign = callsign.strip() if callsign else ""

                                    alt_raw = s.get('alt_baro')
                                    if alt_raw is None:
                                        alt_raw = s.get('alt_geom')
                                    if alt_raw is None or alt_raw == 'ground':
                                        alt_m = ""
                                    else:
                                        try:
                                            alt_m = round(float(alt_raw) * FEET_TO_METERS, 2)
                                        except Exception as alt_err:
                                            print(f"[COLLECT-EXTRA-DBG] alt_parse_err icao={icao24} cs={callsign} raw={alt_raw} err={alt_err}")
                                            alt_m = ""

                                    vel_raw_kts = s.get('gs')
                                    if vel_raw_kts is not None:
                                        try:
                                            vel_mps = round(float(vel_raw_kts) * KNOTS_TO_MPS, 2)
                                        except Exception as vel_err:
                                            print(f"[COLLECT-EXTRA-DBG] vel_parse_err icao={icao24} cs={callsign} raw={vel_raw_kts} err={vel_err}")
                                            vel_mps = ""
                                    else:
                                        vel_mps = ""
                                    track = s.get('track')

                                    missing_desc = []
                                    if not icao24:
                                        missing_desc.append("icao24")
                                    if not callsign:
                                        missing_desc.append("callsign")
                                    if alt_m == "":
                                        missing_desc.append("alt")
                                    if vel_mps == "":
                                        missing_desc.append("vel")
                                    if track is None:
                                        missing_desc.append("track")
                                    missing_str = ",".join(missing_desc) if missing_desc else "none"

                                    print(f"[COLLECT-EXTRA-DBG] time={current_time_str} icao={icao24} cs={callsign} dist_km={dist_m/1000.0:.1f} alt_m={alt_m} vel_mps={vel_mps} missing=[{missing_str}]")

                                    if count == 0:
                                        alt_dbg = f"{alt_m:.1f}m" if alt_m != "" else "N/A"
                                        vel_dbg = f"{vel_mps:.1f}m/s" if vel_mps != "" else "N/A"
                                        sample_dbg = (f" | Sample[{callsign}]: raw_alt={alt_raw}ft->{alt_dbg}, "
                                                      f"raw_gs={vel_raw_kts}kt->{vel_dbg}")

                                    writer.writerow([
                                        current_time_str, icao24, callsign,
                                        lat, lon, alt_m, vel_mps, track
                                    ])
                                    count += 1
                        print(f"[{current_time_str}] Captured {count} targets near SDR (max 10, skipped {skipped_distance} far targets, skipped_missing={skipped_missing_fields}){sample_dbg}")
                    else:
                        print(f"[{current_time_str}] No flights currently in range.")
                elif response.status_code == 429:
                    print(f"[{current_time_str}] Rate limited (429). Backing off for 60 seconds...")
                    time.sleep(60)
                else:
                    print(f"[{current_time_str}] API request failed with status code: {response.status_code}")
            except requests.exceptions.RequestException as re:
                print(f"[WARN] Network connection error during API query: {re}")
            except Exception as e:
                print(f"[WARN] Unexpected API query error: {e}")

            time.sleep(interval_seconds)

    except KeyboardInterrupt:
        print("\n[INFO] Live ADS-B Collector stopped by user.")


if __name__ == "__main__":
    run_live_collector()