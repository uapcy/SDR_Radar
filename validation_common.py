# validation_common.py
# Shared geometry, matching and deduplication for the PRadar validation pipeline.

import json
import math
import os
from datetime import datetime, timezone
from typing import Optional, Tuple, List, Dict, Any

import numpy as np
import pandas as pd

KNOTS_TO_MPS = 0.514444
MPS_TO_KMH   = 3.6


def load_config(path: str = "PRadar.json") -> Dict[str, Any]:
    if not os.path.exists(path):
        raise FileNotFoundError(f"Config file '{path}' not found.")
    with open(path, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    sdr = cfg.setdefault("sdr_position", {})
    sdr.setdefault("lat", 35.066052)
    sdr.setdefault("lon", 33.541771)
    sdr.setdefault("height", 144.0)
    sdr.setdefault("yagi_azimuth_deg", 140.0)
    sdr.setdefault("yagi_beamwidth_deg", 30.0)
    sdr.setdefault("pole_separation_m", 11.40)
    sdr.setdefault("pole2_bearing_deg", 0.0)
    sdr.setdefault("roof_height_m", 7.0)
    val = cfg.setdefault("validation", {})
    val.setdefault("adsb_api_centre", {"lat": 35.1, "lon": 33.4, "radius_nm": 150})
    val.setdefault("bounding_box", {"lat_min": 34.5, "lat_max": 35.7,
                                    "lon_min": 32.2, "lon_max": 34.6})
    val.setdefault("time_window_s", 2.0)
    val.setdefault("range_outlier_m", 25000.0)
    val.setdefault("min_range_m", 3000.0)
    val.setdefault("min_abs_velocity_ms", 10.0)
    val.setdefault("include_sdr", ["SDR 1", "SDR 2", "SDR 3"])
    val.setdefault("ellipse_residual_max_m", 5000.0)
    val.setdefault("adsb_speed_unit", "knots")
    tx = cfg.setdefault("transmitters", [])
    while len(tx) < 3:
        tx.append({"serial": "", "freq": 0.0, "lat": 0.0, "lon": 0.0,
                   "height": 0.0, "pointing_azimuth_deg": 140.0})
    return cfg


def sdr_to_tx_index(sdr_name: str) -> int:
    mapping = {"SDR 1": 0, "SDR 2": 1, "SDR 3": 2}
    return mapping.get(sdr_name.strip(), -1)


R_EARTH = 6371000.0
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def haversine(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlam = math.radians(lon2 - lon1)
    a = (math.sin(dphi / 2.0) ** 2
         + math.cos(phi1) * math.cos(phi2) * math.sin(dlam / 2.0) ** 2)
    return 2.0 * R_EARTH * math.asin(math.sqrt(a))


def lla_to_ecef(lat: float, lon: float, h: float) -> np.ndarray:
    phi = math.radians(lat)
    lam = math.radians(lon)
    sin_phi = math.sin(phi)
    cos_phi = math.cos(phi)
    N = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_phi * sin_phi)
    x = (N + h) * cos_phi * math.cos(lam)
    y = (N + h) * cos_phi * math.sin(lam)
    z = ((1.0 - WGS84_E2) * N + h) * sin_phi
    return np.array([x, y, z], dtype=float)


def ecef_to_lla(x: float, y: float, z: float) -> Tuple[float, float, float]:
    lon = math.atan2(y, x)
    p = math.sqrt(x * x + y * y)
    if p < 1e-9:
        return (0.0, math.degrees(lon), z - WGS84_A)
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    for _ in range(8):
        sin_lat = math.sin(lat)
        N = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        h = p / math.cos(lat) - N
        lat = math.atan2(z, p * (1.0 - WGS84_E2 * N / (N + h)))
    sin_lat = math.sin(lat)
    N = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    h = p / math.cos(lat) - N
    return (math.degrees(lat), math.degrees(lon), h)


def enu_to_ecef_offset(e: float, n: float, u: float,
                       ref_lat: float, ref_lon: float) -> np.ndarray:
    phi = math.radians(ref_lat)
    lam = math.radians(ref_lon)
    sin_phi, cos_phi = math.sin(phi), math.cos(phi)
    sin_lam, cos_lam = math.sin(lam), math.cos(lam)
    dx = -sin_lam * e - sin_phi * cos_lam * n + cos_phi * cos_lam * u
    dy = cos_lam * e - sin_phi * sin_lam * n + cos_phi * sin_lam * u
    dz = cos_phi * n + sin_phi * u
    return np.array([dx, dy, dz], dtype=float)


def az_hint_to_ecef_unit(az_deg: float, ref_lat: float, ref_lon: float) -> np.ndarray:
    e = math.sin(math.radians(az_deg))
    n = math.cos(math.radians(az_deg))
    u = 0.0
    v = enu_to_ecef_offset(e, n, u, ref_lat, ref_lon)
    m = np.linalg.norm(v)
    return v / m if m > 1e-12 else v


def enu_to_geodetic(e: float, n: float, u: float,
                    ref_lat: float, ref_lon: float, ref_h: float) -> Tuple[float, float, float]:
    ref = lla_to_ecef(ref_lat, ref_lon, ref_h)
    tgt = ref + enu_to_ecef_offset(e, n, u, ref_lat, ref_lon)
    return ecef_to_lla(tgt[0], tgt[1], tgt[2])


def bistatic_range_sum_adsb(adsb_lat: float, adsb_lon: float, adsb_alt: float,
                            tx: Dict[str, Any], rx: Dict[str, Any]) -> float:
    p = lla_to_ecef(adsb_lat, adsb_lon, adsb_alt)
    t = lla_to_ecef(tx["lat"], tx["lon"], tx["height"])
    r = lla_to_ecef(rx["lat"], rx["lon"], rx["height"])
    return float(np.linalg.norm(p - t) + np.linalg.norm(p - r))


def monostatic_range_adsb(adsb_lat: float, adsb_lon: float, adsb_alt: float,
                          rx: Dict[str, Any]) -> float:
    r = lla_to_ecef(rx["lat"], rx["lon"], rx["height"])
    p = lla_to_ecef(adsb_lat, adsb_lon, adsb_alt)
    return float(np.linalg.norm(p - r))


def trilaterate_adsb(adsb_lat: float, adsb_lon: float, adsb_alt: float,
                     R_bistatic: List[float], tx_list: List[Dict[str, Any]],
                     rx: Dict[str, Any]) -> Tuple[float, float, float, float]:
    if len(R_bistatic) < 3 or len(tx_list) < 3:
        return (float("nan"), float("nan"), float("nan"), float("inf"))
    T = [lla_to_ecef(t["lat"], t["lon"], t["height"]) for t in tx_list[:3]]
    R = lla_to_ecef(rx["lat"], rx["lon"], rx["height"])
    P = lla_to_ecef(adsb_lat, adsb_lon, adsb_alt).copy()

    def residual(Pv):
        f = np.zeros(3)
        for i in range(3):
            f[i] = np.linalg.norm(Pv - T[i]) + np.linalg.norm(Pv - R) - R_bistatic[i]
        return f

    lam = 1e-3
    for _ in range(50):
        f = residual(P)
        nf = np.linalg.norm(f)
        if nf < 50.0:
            break
        J = np.zeros((3, 3))
        for i in range(3):
            r_tx = np.linalg.norm(P - T[i])
            r_rx = np.linalg.norm(P - R)
            if r_tx < 1e-6 or r_rx < 1e-6:
                continue
            J[i, :] = (P - T[i]) / r_tx + (P - R) / r_rx
        JTJ = J.T @ J + lam * np.eye(3)
        try:
            delta = np.linalg.solve(JTJ, -J.T @ f)
        except np.linalg.LinAlgError:
            lam *= 10.0
            continue
        P_new = P + delta
        if np.linalg.norm(residual(P_new)) < nf:
            P = P_new
            lam *= 0.1
        else:
            lam *= 10.0
    f = residual(P)
    nf = float(np.linalg.norm(f))
    lat, lon, alt = ecef_to_lla(P[0], P[1], P[2])
    return (lat, lon, alt, nf)


def load_radar_log(path: str) -> pd.DataFrame:
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        first = f.readline()
    if first.startswith("UTC_Time") or "SDR" in first.split(",")[:3]:
        df = pd.read_csv(path)
    else:
        df = pd.read_csv(path, header=None)
        if df.shape[1] >= 14:
            df.columns = [
                "UTC_Time", "SDR", "Target_ID", "Radar_Lat", "Radar_Lon",
                "Radar_Alt_m", "Range_m", "Velocity_ms", "Azimuth_deg",
                "True_Range_m", "Logger_Bisection_Lat", "Logger_Bisection_Lon",
                "Altitude_m", "Search_Radius_m",
            ] + [f"extra_{i}" for i in range(df.shape[1] - 14)]
        else:
            raise ValueError(f"Unrecognised radar log layout: {df.shape[1]} columns")
    df["UTC_Time"] = pd.to_datetime(df["UTC_Time"], errors="coerce", utc=True)
    for col in ["Radar_Lat", "Radar_Lon", "Est_Lat", "Est_Lon",
                "Logger_Bisection_Lat", "Logger_Bisection_Lon",
                "Altitude_m", "Range_m", "Velocity_ms", "Radar_Alt_m",
                "True_Range_m", "Search_Radius_m",
                "radial_velocity_mps", "ukf_speed_mps",
                "bistatic_range_m", "yagi_azimuth_deg", "ellipse_residual_m"]:
        if col in df.columns:
            df[col] = pd.to_numeric(df[col], errors="coerce")
    if "track_uid" in df.columns:
        df["track_uid"] = pd.to_numeric(df["track_uid"], errors="coerce")
    for col in ["json_emit_time", "json_recv_time"]:
        if col in df.columns:
            df[col] = pd.to_datetime(df[col], errors="coerce", utc=True)
    if "bistatic_range_m" not in df.columns and "Range_m" in df.columns:
        df["bistatic_range_m"] = df["Range_m"]
    return df


def load_adsb_reference(path: str) -> pd.DataFrame:
    df = pd.read_csv(path)
    df["time"] = pd.to_datetime(df["time"], errors="coerce", utc=True)
    for col in ["latitude", "longitude", "baro_altitude",
                "ground_speed", "track",
                "velocity", "true_track"]:
        if col in df.columns:
            df[col] = pd.to_numeric(df[col], errors="coerce")
    if "callsign" in df.columns:
        df["callsign"] = df["callsign"].astype(str).str.strip()
    return df


def _adsb_speed_track(adsb_row: pd.Series, speed_unit: str = "knots") -> Tuple[float, float]:
    gs = adsb_row.get("ground_speed")
    gs_is_spec = gs is not None and not (isinstance(gs, float) and math.isnan(gs))
    if not gs_is_spec:
        gs = adsb_row.get("velocity", float("nan"))
    trk = adsb_row.get("track")
    trk_is_spec = trk is not None and not (isinstance(trk, float) and math.isnan(trk))
    if not trk_is_spec:
        trk = adsb_row.get("true_track", float("nan"))
    try:
        gs_f = float(gs)
    except (TypeError, ValueError):
        gs_f = float("nan")
    try:
        trk_f = float(trk)
    except (TypeError, ValueError):
        trk_f = float("nan")
    if not gs_is_spec and not math.isnan(gs_f) and speed_unit == "knots":
        gs_f = gs_f * KNOTS_TO_MPS
    return gs_f, trk_f


def _adsb_radial_velocity(adsb_row: pd.Series,
                          rx_lat: float, rx_lon: float,
                          tx_lat: float, tx_lon: float,
                          speed_unit: str = "knots") -> float:
    gs, trk = _adsb_speed_track(adsb_row, speed_unit)
    if math.isnan(gs) or math.isnan(trk):
        return float("nan")
    trk_rad = math.radians(trk)
    ve = gs * math.sin(trk_rad)
    vn = gs * math.cos(trk_rad)
    dx = tx_lon - rx_lon
    dy = tx_lat - rx_lat
    norm = math.hypot(dx, dy)
    if norm < 1e-12:
        return float("nan")
    ue = dx / norm
    un = dy / norm
    return float(ve * ue + vn * un)


def filter_radar(df: pd.DataFrame, cfg: Dict[str, Any]) -> pd.DataFrame:
    val = cfg["validation"]
    df = df.copy()
    df = df[df["SDR"].isin(val["include_sdr"])]
    if "bistatic_range_m" in df.columns:
        # FIX (real-radar): use a hard lower bound and upper bound.
        # Previously only `> min_range_m` (3000). Now also `< 300,000`
        # so a NAN sentinel that slipped past safe_float cannot pass.
        df = df[df["bistatic_range_m"].notna()]
        df = df[(df["bistatic_range_m"] > val["min_range_m"]) &
                (df["bistatic_range_m"] < 300000.0)]
    if "Velocity_ms" in df.columns:
        df = df[df["Velocity_ms"].notna()]
        df = df[df["Velocity_ms"].abs() > val["min_abs_velocity_ms"]]
    return df


def filter_adsb(df: pd.DataFrame, cfg: Dict[str, Any]) -> pd.DataFrame:
    bb = cfg["validation"]["bounding_box"]
    df = df.copy()
    df = df[df["latitude"].between(bb["lat_min"], bb["lat_max"])]
    df = df[df["longitude"].between(bb["lon_min"], bb["lon_max"])]
    return df


def deduplicate(df: pd.DataFrame) -> pd.DataFrame:
    """FIX (real-radar): deduplicate by (SDR, track_uid) within a 500 ms
    bucket, not by (SDR, track_uid, bistatic_range_m) within 100 ms.
    The previous key never deduplicated anything because track_uid
    was unique per target per frame. The 500 ms bucket keeps one
    detection per track per 500 ms, which is coarser than the frame
    rate but finer than the ADS-B correlation window (2 s)."""
    if df.empty:
        return df
    keys = ["SDR"]
    if "track_uid" in df.columns:
        keys.append("track_uid")
    elif "Target_ID" in df.columns:
        keys.append("Target_ID")
    df = df.copy()
    df["_t_round"] = df["UTC_Time"].dt.round("500ms")
    return (df.sort_values("UTC_Time")
              .drop_duplicates(subset=["_t_round"] + keys, keep="last")
              .drop(columns=["_t_round"]))


def _nearest_in_time(adsb_window: pd.DataFrame, t: pd.Timestamp) -> Optional[pd.Series]:
    if adsb_window.empty:
        return None
    deltas = (adsb_window["time"] - t).abs()
    return adsb_window.loc[deltas.idxmin()]


def _get_radar_position(r: pd.Series) -> Tuple[float, float]:
    for lat_col, lon_col in [
        ("Radar_Lat", "Radar_Lon"),
        ("Logger_Bisection_Lat", "Logger_Bisection_Lon"),
        ("Est_Lat", "Est_Lon"),
    ]:
        if lat_col in r.index and lon_col in r.index:
            lat = r[lat_col]
            lon = r[lon_col]
            if not pd.isna(lat) and not pd.isna(lon):
                return float(lat), float(lon)
    return float("nan"), float("nan")


def match_by_time_then_callsign(df_radar: pd.DataFrame,
                                df_adsb: pd.DataFrame,
                                cfg: Dict[str, Any]) -> pd.DataFrame:
    val = cfg["validation"]
    tx_list = cfg["transmitters"]
    rx = cfg["sdr_position"]
    win = pd.Timedelta(seconds=val["time_window_s"])
    gate = val["range_outlier_m"]
    speed_unit = val.get("adsb_speed_unit", "knots")

    rows = []
    for _, r in df_radar.iterrows():
        t = r["UTC_Time"]
        if pd.isna(t):
            continue
        sdr_idx = sdr_to_tx_index(r["SDR"])
        if sdr_idx < 0:
            continue
        tx = tx_list[sdr_idx]
        window = df_adsb[(df_adsb["time"] >= t - win) &
                         (df_adsb["time"] <= t + win)]
        if window.empty:
            continue

        R_adsb = window.apply(
            lambda a: bistatic_range_sum_adsb(a["latitude"], a["longitude"],
                                              a["baro_altitude"] if not pd.isna(a["baro_altitude"]) else 0.0,
                                              tx, rx),
            axis=1,
        )
        radar_R = float(r.get("bistatic_range_m", np.nan))
        if np.isnan(radar_R):
            continue
        diffs = (R_adsb - radar_R).abs()
        best_idx = diffs.idxmin()
        if diffs.loc[best_idx] > gate:
            continue
        adsb_row = window.loc[best_idx]

        radar_lat, radar_lon = _get_radar_position(r)

        adsb_gs_mps, _adsb_trk_deg = _adsb_speed_track(adsb_row, speed_unit)

        ukf_speed_mps = (float(r["ukf_speed_mps"])
                         if "ukf_speed_mps" in r and not pd.isna(r["ukf_speed_mps"])
                         else np.nan)
        speed_err_mps = (abs(ukf_speed_mps - adsb_gs_mps)
                         if (not np.isnan(ukf_speed_mps) and not np.isnan(adsb_gs_mps))
                         else np.nan)

        radar_rv_mps = (float(r["radial_velocity_mps"])
                        if "radial_velocity_mps" in r and not pd.isna(r["radial_velocity_mps"])
                        else np.nan)
        adsb_rv_mps = _adsb_radial_velocity(
            adsb_row,
            float(rx["lat"]), float(rx["lon"]),
            float(tx["lat"]), float(tx["lon"]),
            speed_unit,
        )
        rv_err_mps = (abs(radar_rv_mps - adsb_rv_mps)
                      if (not np.isnan(radar_rv_mps) and not np.isnan(adsb_rv_mps))
                      else np.nan)

        rows.append({
            "UTC_Time": t,
            "SDR": r["SDR"],
            "sdr_idx": sdr_idx,
            "track_uid": int(r["track_uid"]) if "track_uid" in r and not pd.isna(r["track_uid"]) else -1,
            "Callsign": adsb_row.get("callsign", ""),
            "adsb_lat": float(adsb_row["latitude"]),
            "adsb_lon": float(adsb_row["longitude"]),
            "adsb_alt_m": float(adsb_row["baro_altitude"]) if not pd.isna(adsb_row["baro_altitude"]) else 0.0,
            "adsb_time": adsb_row["time"],
            "radar_lat": radar_lat,
            "radar_lon": radar_lon,
            "radar_alt_m": float(r["Altitude_m"]) if not pd.isna(r.get("Altitude_m")) else np.nan,
            "radar_bistatic_m": radar_R,
            "adsb_bistatic_m": float(R_adsb.loc[best_idx]),
            "ellipse_residual_m": float(r["ellipse_residual_m"]) if "ellipse_residual_m" in r and not pd.isna(r["ellipse_residual_m"]) else np.nan,
            "radar_yagi_az_deg": float(r["yagi_azimuth_deg"]) if "yagi_azimuth_deg" in r and not pd.isna(r["yagi_azimuth_deg"]) else float(cfg["sdr_position"]["yagi_azimuth_deg"]),
            "latency_ms": ((r["json_recv_time"] - r["json_emit_time"]).total_seconds() * 1000.0)
                          if ("json_recv_time" in r and "json_emit_time" in r
                              and not pd.isna(r["json_recv_time"]) and not pd.isna(r["json_emit_time"]))
                          else np.nan,
            "ukf_speed_mps": ukf_speed_mps,
            "adsb_ground_speed_ms": adsb_gs_mps,
            "speed_error_ms": speed_err_mps,
            "radar_radial_velocity_ms": radar_rv_mps,
            "adsb_radial_velocity_ms": adsb_rv_mps,
            "radial_velocity_error_ms": rv_err_mps,
            "ukf_speed_kmh": ukf_speed_mps * MPS_TO_KMH if not math.isnan(ukf_speed_mps) else np.nan,
            "adsb_ground_speed_kmh": adsb_gs_mps * MPS_TO_KMH if not math.isnan(adsb_gs_mps) else np.nan,
            "speed_error_kmh": speed_err_mps * MPS_TO_KMH if not math.isnan(speed_err_mps) else np.nan,
            "radar_radial_velocity_kmh": radar_rv_mps * MPS_TO_KMH if not math.isnan(radar_rv_mps) else np.nan,
            "adsb_radial_velocity_kmh": adsb_rv_mps * MPS_TO_KMH if not math.isnan(adsb_rv_mps) else np.nan,
            "radial_velocity_error_kmh": rv_err_mps * MPS_TO_KMH if not math.isnan(rv_err_mps) else np.nan,
        })

    return pd.DataFrame(rows)


def enrich_with_reference_positions(df_matched: pd.DataFrame,
                                    cfg: Dict[str, Any]) -> pd.DataFrame:
    if df_matched.empty:
        return df_matched
    tx_list = cfg["transmitters"]
    rx = cfg["sdr_position"]
    val = cfg["validation"]
    bb = val["bounding_box"]

    def ref_and_error(row):
        R_adsb_all = [
            bistatic_range_sum_adsb(row["adsb_lat"], row["adsb_lon"],
                                    row["adsb_alt_m"], tx_list[i], rx)
            for i in range(3)
        ]
        lat_r, lon_r, alt_r, resid_r = trilaterate_adsb(
            row["adsb_lat"], row["adsb_lon"], row["adsb_alt_m"],
            R_adsb_all, tx_list, rx,
        )
        if np.isnan(alt_r) or alt_r < -500.0 or alt_r > 20000.0:
            lat_r, lon_r, alt_r, resid_r = (np.nan, np.nan, np.nan, np.nan)

        if not (np.isnan(row["radar_lat"]) or np.isnan(row["radar_lon"])
                or np.isnan(lat_r) or np.isnan(lon_r)):
            err_m = haversine(row["radar_lat"], row["radar_lon"], lat_r, lon_r)
        else:
            err_m = np.nan
        inside = (not np.isnan(row["radar_lat"])
                  and bb["lat_min"] <= row["radar_lat"] <= bb["lat_max"]
                  and bb["lon_min"] <= row["radar_lon"] <= bb["lon_max"])

        if not (np.isnan(row["radar_lat"]) or np.isnan(row["radar_lon"])
                or np.isnan(row["adsb_lat"]) or np.isnan(row["adsb_lon"])):
            direct_pos_err_m = haversine(row["radar_lat"], row["radar_lon"],
                                         row["adsb_lat"], row["adsb_lon"])
            mono_r_adsb = monostatic_range_adsb(row["adsb_lat"], row["adsb_lon"],
                                                row["adsb_alt_m"], rx)
            direct_pos_err_pct = (100.0 * direct_pos_err_m / mono_r_adsb
                                  if mono_r_adsb > 0 else np.nan)
        else:
            direct_pos_err_m = np.nan
            direct_pos_err_pct = np.nan

        radar_alt = row.get("radar_alt_m", np.nan)
        adsb_alt = row.get("adsb_alt_m", np.nan)
        if (not np.isnan(direct_pos_err_m)
                and not pd.isna(radar_alt) and not pd.isna(adsb_alt)):
            dalt_m = float(radar_alt) - float(adsb_alt)
            direct_pos_err_3d_m = math.sqrt(direct_pos_err_m ** 2 + dalt_m ** 2)
            direct_pos_err_3d_pct = (100.0 * direct_pos_err_3d_m / mono_r_adsb
                                     if mono_r_adsb > 0 else np.nan)
        else:
            direct_pos_err_3d_m = np.nan
            direct_pos_err_3d_pct = np.nan

        return pd.Series({
            "ref_lat": lat_r,
            "ref_lon": lon_r,
            "ref_alt_m": alt_r,
            "ref_residual_m": resid_r,
            "position_error_m": err_m,
            "radar_inside_bbox": inside,
            "direct_position_error_m": direct_pos_err_m,
            "direct_position_error_pct": direct_pos_err_pct,
            "direct_position_error_3d_m": direct_pos_err_3d_m,
            "direct_position_error_3d_pct": direct_pos_err_3d_pct,
        })

    extra = df_matched.apply(ref_and_error, axis=1)
    return pd.concat([df_matched.reset_index(drop=True),
                      extra.reset_index(drop=True)], axis=1)


def range_error_columns(df: pd.DataFrame) -> pd.DataFrame:
    df = df.copy()
    df["range_error_m"] = (df["radar_bistatic_m"] - df["adsb_bistatic_m"]).abs()
    df["range_error_pct"] = 100.0 * df["range_error_m"] / df["adsb_bistatic_m"].replace(0, np.nan)
    return df


def altitude_error_columns(df: pd.DataFrame) -> pd.DataFrame:
    df = df.copy()
    df["altitude_error_m"] = (df["radar_alt_m"] - df["adsb_alt_m"]).abs()
    df["altitude_error_pct"] = 100.0 * df["altitude_error_m"] / df["adsb_alt_m"].replace(0, np.nan)
    return df


def range_error_per_sdr(df_matched: pd.DataFrame) -> pd.DataFrame:
    if df_matched.empty:
        return pd.DataFrame()
    df = df_matched.copy()
    df = df[pd.notna(df["radar_bistatic_m"]) & (df["radar_bistatic_m"] > 0)]
    if df.empty:
        return pd.DataFrame()
    rows = []
    for sdr, g in df.groupby("SDR"):
        rows.append({
            "SDR": sdr,
            "matched": len(g),
            "range_err_median_m": float(g["range_error_m"].median()),
            "range_err_best_m": float(g["range_error_m"].min()),
            "range_err_p25_m": float(g["range_error_m"].quantile(0.25)),
            "range_err_p75_m": float(g["range_error_m"].quantile(0.75)),
            "with_position": int(g["position_error_m"].notna().sum()),
            "without_position": int(g["position_error_m"].isna().sum()),
        })
    return pd.DataFrame(rows)


def detection_probability(df_radar: pd.DataFrame, df_adsb: pd.DataFrame,
                          cfg: Dict[str, Any], bin_width_m: float = 5000.0,
                          max_range_m: float = 60000.0) -> pd.DataFrame:
    val = cfg["validation"]
    tx_list = cfg["transmitters"]
    rx = cfg["sdr_position"]
    win = pd.Timedelta(seconds=val["time_window_s"])
    gate = bin_width_m
    rows = []
    for sdr_name in val["include_sdr"]:
        sdr_idx = sdr_to_tx_index(sdr_name)
        if sdr_idx < 0:
            continue
        tx = tx_list[sdr_idx]
        rad = df_radar[df_radar["SDR"] == sdr_name]
        for _, a in df_adsb.iterrows():
            R_adsb = bistatic_range_sum_adsb(a["latitude"], a["longitude"],
                                             a["baro_altitude"] if not pd.isna(a["baro_altitude"]) else 0.0,
                                             tx, rx)
            if R_adsb < val["min_range_m"] or R_adsb > max_range_m:
                continue
            window = rad[(rad["UTC_Time"] >= a["time"] - win) &
                         (rad["UTC_Time"] <= a["time"] + win)]
            detected = any(abs(r["bistatic_range_m"] - R_adsb) <= gate
                           for _, r in window.iterrows())
            rows.append({"SDR": sdr_name,
                         "range_bin_m": int(R_adsb // bin_width_m) * int(bin_width_m),
                         "R_adsb_m": R_adsb, "detected": detected})
    df_pd = pd.DataFrame(rows)
    if df_pd.empty:
        return df_pd
    grouped = df_pd.groupby(["SDR", "range_bin_m"])["detected"].agg(
        ["sum", "count"]).reset_index()
    grouped.rename(columns={"sum": "detections", "count": "opportunities"}, inplace=True)
    grouped["Pd"] = grouped["detections"] / grouped["opportunities"].replace(0, np.nan)
    return grouped


def false_alarm_rate(df_radar: pd.DataFrame, df_adsb: pd.DataFrame,
                     cfg: Dict[str, Any], bin_width_m: float = 5000.0,
                     max_range_m: float = 60000.0) -> pd.DataFrame:
    val = cfg["validation"]
    tx_list = cfg["transmitters"]
    rx = cfg["sdr_position"]
    win = pd.Timedelta(seconds=val["time_window_s"])
    gate = bin_width_m
    rows = []
    for sdr_name in val["include_sdr"]:
        sdr_idx = sdr_to_tx_index(sdr_name)
        if sdr_idx < 0:
            continue
        tx = tx_list[sdr_idx]
        rad = df_radar[df_radar["SDR"] == sdr_name]
        adsb_R = []
        for _, a in df_adsb.iterrows():
            R_adsb = bistatic_range_sum_adsb(a["latitude"], a["longitude"],
                                             a["baro_altitude"] if not pd.isna(a["baro_altitude"]) else 0.0,
                                             tx, rx)
            adsb_R.append((a["time"], R_adsb))
        for _, r in rad.iterrows():
            t = r["UTC_Time"]
            if pd.isna(t):
                continue
            candidates = [R for (at, R) in adsb_R
                          if abs((at - t).total_seconds()) <= win.total_seconds()]
            if not candidates:
                continue
            ghost = all(abs(r["bistatic_range_m"] - R) > gate for R in candidates)
            rows.append({"SDR": sdr_name,
                         "range_bin_m": int(r["bistatic_range_m"] // bin_width_m) * int(bin_width_m),
                         "ghost": ghost})
    df_fa = pd.DataFrame(rows)
    if df_fa.empty:
        return df_fa
    grouped = df_fa.groupby(["SDR", "range_bin_m"])["ghost"].agg(
        ["sum", "count"]).reset_index()
    grouped.rename(columns={"sum": "ghosts", "count": "detections"}, inplace=True)
    grouped["Pfa"] = grouped["ghosts"] / grouped["detections"].replace(0, np.nan)
    return grouped


def speed_error(df_matched: pd.DataFrame) -> pd.DataFrame:
    if df_matched.empty or "speed_error_ms" not in df_matched.columns:
        return pd.DataFrame()
    df = df_matched.dropna(subset=["speed_error_ms"]).copy()
    if df.empty:
        return pd.DataFrame()
    rows = []
    for sdr, g in df.groupby("SDR"):
        rows.append({
            "SDR": sdr,
            "samples": len(g),
            "speed_error_median_ms": float(g["speed_error_ms"].median()),
            "speed_error_best_ms": float(g["speed_error_ms"].min()),
            "speed_error_p95_ms": float(g["speed_error_ms"].quantile(0.95)),
            "speed_error_median_kmh": float(g["speed_error_ms"].median()) * MPS_TO_KMH,
            "speed_error_best_kmh": float(g["speed_error_ms"].min()) * MPS_TO_KMH,
            "speed_error_p95_kmh": float(g["speed_error_ms"].quantile(0.95)) * MPS_TO_KMH,
        })
    return pd.DataFrame(rows)


def radial_velocity_error(df_matched: pd.DataFrame) -> pd.DataFrame:
    if df_matched.empty or "radial_velocity_error_ms" not in df_matched.columns:
        return pd.DataFrame()
    df = df_matched.dropna(subset=["radial_velocity_error_ms"]).copy()
    if df.empty:
        return pd.DataFrame()
    rows = []
    for sdr, g in df.groupby("SDR"):
        rows.append({
            "SDR": sdr,
            "samples": len(g),
            "radial_velocity_error_median_ms": float(g["radial_velocity_error_ms"].median()),
            "radial_velocity_error_p95_ms": float(g["radial_velocity_error_ms"].quantile(0.95)),
            "radial_velocity_error_median_kmh": float(g["radial_velocity_error_ms"].median()) * MPS_TO_KMH,
            "radial_velocity_error_p95_kmh": float(g["radial_velocity_error_ms"].quantile(0.95)) * MPS_TO_KMH,
        })
    return pd.DataFrame(rows)


def track_rmse(df_matched: pd.DataFrame) -> pd.DataFrame:
    if df_matched.empty:
        return pd.DataFrame()
    df = df_matched.dropna(subset=["position_error_m"]).copy()
    if df.empty:
        return df
    has_uid = False
    if "track_uid" in df.columns:
        uids = df["track_uid"][df["track_uid"] >= 0]
        if len(uids.unique()) > 1:
            has_uid = True
    group_keys = ["track_uid"] if has_uid else ["SDR", "Callsign"]
    rows = []
    for keys, g in df.groupby(group_keys):
        if len(g) < 5:
            continue
        rmse = float(np.sqrt((g["position_error_m"] ** 2).mean()))
        key_dict = dict(zip(group_keys, keys if isinstance(keys, tuple) else (keys,)))
        rows.append({
            "group": " | ".join(f"{k}={v}" for k, v in key_dict.items()),
            "samples": len(g),
            "rmse_m": rmse,
            "median_err_m": float(g["position_error_m"].median()),
            "max_err_m": float(g["position_error_m"].max()),
        })
    return pd.DataFrame(rows)


def latency_summary(df_radar: pd.DataFrame) -> pd.DataFrame:
    if "latency_ms" not in df_radar.columns:
        return pd.DataFrame()
    vals = df_radar["latency_ms"].dropna()
    if vals.empty:
        return pd.DataFrame()
    return pd.DataFrame([{
        "samples": len(vals),
        "median_ms": float(vals.median()),
        "p95_ms": float(vals.quantile(0.95)),
        "max_ms": float(vals.max()),
    }])


def latest_radar_log(directory: str = ".") -> Optional[str]:
    candidates = [os.path.join(directory, f) for f in os.listdir(directory)
                  if f.startswith("radar_log_3d") and f.endswith(".csv")]
    if not candidates:
        return None
    return max(candidates, key=os.path.getmtime)