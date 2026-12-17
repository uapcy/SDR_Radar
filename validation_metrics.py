import numpy as np
import pandas as pd

from validation_common import (
    load_config, load_radar_log, load_adsb_reference,
    filter_radar, filter_adsb, deduplicate, match_by_time_then_callsign,
    enrich_with_reference_positions, range_error_columns, altitude_error_columns,
    detection_probability, false_alarm_rate, track_rmse, latency_summary,
    range_error_per_sdr, speed_error, radial_velocity_error,
    latest_radar_log, MPS_TO_KMH,
)


# Explicit unit registry for every column we emit. The `units` sheet makes
# the paper's §6.3.2 claims auditable line by line.
UNITS_REGISTRY = {
    # positions / altitudes / ranges -> metres
    "adsb_lat": "deg", "adsb_lon": "deg", "adsb_alt_m": "m",
    "radar_lat": "deg", "radar_lon": "deg", "radar_alt_m": "m",
    "radar_bistatic_m": "m", "adsb_bistatic_m": "m",
    "ref_lat": "deg", "ref_lon": "deg", "ref_alt_m": "m",
    "ref_residual_m": "m",
    "ellipse_residual_m": "m",
    "range_error_m": "m", "range_error_pct": "%",
    "altitude_error_m": "m", "altitude_error_pct": "%",
    "position_error_m": "m",
    "direct_position_error_m": "m", "direct_position_error_pct": "%",
    "direct_position_error_3d_m": "m", "direct_position_error_3d_pct": "%",
    "R_adsb_m": "m",
    # velocities -> m/s (internal) and km/h (paper-facing)
    "ukf_speed_mps": "m/s", "adsb_ground_speed_ms": "m/s",
    "speed_error_ms": "m/s",
    "radar_radial_velocity_ms": "m/s", "adsb_radial_velocity_ms": "m/s",
    "radial_velocity_error_ms": "m/s",
    "ukf_speed_kmh": "km/h", "adsb_ground_speed_kmh": "km/h",
    "speed_error_kmh": "km/h",
    "radar_radial_velocity_kmh": "km/h", "adsb_radial_velocity_kmh": "km/h",
    "radial_velocity_error_kmh": "km/h",
    "speed_error_median_ms": "m/s", "speed_error_best_ms": "m/s",
    "speed_error_p95_ms": "m/s",
    "speed_error_median_kmh": "km/h", "speed_error_best_kmh": "km/h",
    "speed_error_p95_kmh": "km/h",
    "radial_velocity_error_median_ms": "m/s",
    "radial_velocity_error_p95_ms": "m/s",
    "radial_velocity_error_median_kmh": "km/h",
    "radial_velocity_error_p95_kmh": "km/h",
    # timing -> milliseconds
    "latency_ms": "ms", "median_ms": "ms", "p95_ms": "ms", "max_ms": "ms",
    # angles
    "radar_yagi_az_deg": "deg", "Azimuth_deg": "deg",
    # dimensionless
    "Pd": "ratio", "Pfa": "ratio", "samples": "count", "matched": "count",
    "detections": "count", "opportunities": "count", "ghosts": "count",
    "with_position": "count", "without_position": "count",
    "rmse_m": "m", "median_err_m": "m", "max_err_m": "m",
    "range_bin_m": "m", "bin_width_m": "m",
}


def _units_series(cols):
    return pd.Series({c: UNITS_REGISTRY.get(c, "n/a") for c in cols})


def main():
    cfg = load_config("PRadar.json")
    radar_file = latest_radar_log(".")
    if not radar_file:
        print("[ERROR] No radar_log_3d_*.csv found.")
        return
    df_radar = filter_radar(load_radar_log(radar_file), cfg)
    df_adsb = filter_adsb(load_adsb_reference("adsb_local_reference.csv"), cfg)
    df_radar = deduplicate(df_radar)

    df_matched = match_by_time_then_callsign(df_radar, df_adsb, cfg)
    if df_matched.empty:
        print("[WARNING] No matches; aborting.")
        return
    df_matched = enrich_with_reference_positions(df_matched, cfg)
    df_matched = range_error_columns(df_matched)
    df_matched = altitude_error_columns(df_matched)

    df_pd = detection_probability(df_radar, df_adsb, cfg)
    df_pfa = false_alarm_rate(df_radar, df_adsb, cfg)
    df_rmse = track_rmse(df_matched)
    df_lat = latency_summary(df_matched)
    df_rng_sdr = range_error_per_sdr(df_matched)
    df_speed_err = speed_error(df_matched)
    df_rv_err = radial_velocity_error(df_matched)

    rows = []
    for sdr in cfg["validation"]["include_sdr"]:
        g = df_matched[df_matched["SDR"] == sdr]
        alt_valid = g[g["adsb_alt_m"] > 100.0]
        pd_sdr = df_pd[df_pd["SDR"] == sdr] if not df_pd.empty else pd.DataFrame()
        pfa_sdr = df_pfa[df_pfa["SDR"] == sdr] if not df_pfa.empty else pd.DataFrame()
        rmse_m = (float(df_rmse["rmse_m"].median())
                  if not df_rmse.empty else np.nan)
        sp_sdr = df_speed_err[df_speed_err["SDR"] == sdr] if not df_speed_err.empty else pd.DataFrame()
        rng_sdr = df_rng_sdr[df_rng_sdr["SDR"] == sdr] if not df_rng_sdr.empty else pd.DataFrame()
        rv_sdr = df_rv_err[df_rv_err["SDR"] == sdr] if not df_rv_err.empty else pd.DataFrame()

        direct_valid = g.dropna(subset=["direct_position_error_m"]) if "direct_position_error_m" in g.columns else pd.DataFrame()
        direct_med = float(direct_valid["direct_position_error_m"].median()) if len(direct_valid) else np.nan
        direct_pct_med = float(direct_valid["direct_position_error_pct"].median()) if len(direct_valid) else np.nan

        direct3d_valid = g.dropna(subset=["direct_position_error_3d_m"]) if "direct_position_error_3d_m" in g.columns else pd.DataFrame()
        direct3d_med = float(direct3d_valid["direct_position_error_3d_m"].median()) if len(direct3d_valid) else np.nan
        direct3d_pct_med = float(direct3d_valid["direct_position_error_3d_pct"].median()) if len(direct3d_valid) else np.nan

        # Paper-facing speed-error stats in BOTH units.
        speed_med_ms = float(sp_sdr["speed_error_median_ms"].iloc[0]) if len(sp_sdr) else np.nan
        speed_p95_ms = float(sp_sdr["speed_error_p95_ms"].iloc[0]) if len(sp_sdr) else np.nan
        rv_med_ms = float(rv_sdr["radial_velocity_error_median_ms"].iloc[0]) if len(rv_sdr) else np.nan
        rv_p95_ms = float(rv_sdr["radial_velocity_error_p95_ms"].iloc[0]) if len(rv_sdr) else np.nan

        rows.append({
            "SDR": sdr,
            "matched": len(g),
            # distances -> m
            "range_err_median_m": float(g["range_error_m"].median()) if len(g) else np.nan,
            "range_err_best_m": float(g["range_error_m"].min()) if len(g) else np.nan,
            "range_err_median_m_per_sdr": float(rng_sdr["range_err_median_m"].iloc[0]) if len(rng_sdr) else np.nan,
            "alt_err_median_m": float(alt_valid["altitude_error_m"].median()) if len(alt_valid) else np.nan,
            "position_err_median_m": float(g["position_error_m"].median()) if len(g) else np.nan,
            "direct_position_err_median_m": direct_med,
            "direct_position_err_pct_median": direct_pct_med,
            "direct_position_err_3d_median_m": direct3d_med,
            "direct_position_err_3d_pct_median": direct3d_pct_med,
            # speeds -> m/s AND km/h
            "speed_error_median_ms": speed_med_ms,
            "speed_error_median_kmh": speed_med_ms * MPS_TO_KMH if not np.isnan(speed_med_ms) else np.nan,
            "speed_error_p95_ms": speed_p95_ms,
            "speed_error_p95_kmh": speed_p95_ms * MPS_TO_KMH if not np.isnan(speed_p95_ms) else np.nan,
            "radial_velocity_error_median_ms": rv_med_ms,
            "radial_velocity_error_median_kmh": rv_med_ms * MPS_TO_KMH if not np.isnan(rv_med_ms) else np.nan,
            "radial_velocity_error_p95_ms": rv_p95_ms,
            "radial_velocity_error_p95_kmh": rv_p95_ms * MPS_TO_KMH if not np.isnan(rv_p95_ms) else np.nan,
            # detection / false alarm
            "Pd_mean": float(pd_sdr["Pd"].mean()) if not pd_sdr.empty else np.nan,
            "Pfa_mean": float(pfa_sdr["Pfa"].mean()) if not pfa_sdr.empty else np.nan,
            "track_rmse_m": rmse_m,
        })
    df_summary = pd.DataFrame(rows)

    negative_alt = int((df_matched["radar_alt_m"] < 0).sum())
    if negative_alt > 0:
        print(f"[WARN] {negative_alt} detections still have negative radar altitude; excluded from altitude sheet.")
    nan_pos = int(df_matched["position_error_m"].isna().sum())
    if nan_pos > 0:
        print(f"[INFO] {nan_pos} detections are single-SDR (no trilaterated position); "
              f"included in range/Pd/Pfa/latency and range_error_per_sdr, "
              f"excluded from localisation/track_rmse.")

    df_excel = df_matched.copy()
    if "UTC_Time" in df_excel.columns:
        df_excel["UTC_Time"] = df_excel["UTC_Time"].dt.tz_localize(None)

    loc = df_excel.dropna(subset=["radar_lat", "radar_lon", "position_error_m"])

    with pd.ExcelWriter("validation_metrics.xlsx", engine="openpyxl") as xw:
        # Paper-facing summary, with both m/s and km/h for speeds.
        df_summary.to_excel(xw, sheet_name="summary", index=False)

        # Explicit unit registry — every column in this sheet tells the
        # reader what physical unit it is in. This is the sheet §6.3.2 cites.
        units_df = pd.DataFrame(
            {"column": list(UNITS_REGISTRY.keys()),
             "unit": list(UNITS_REGISTRY.values())}
        )
        units_df.to_excel(xw, sheet_name="units", index=False)

        # Detailed sheets (all SI, names self-documenting).
        df_excel[["UTC_Time", "SDR", "track_uid", "Callsign",
                  "adsb_bistatic_m", "radar_bistatic_m",
                  "range_error_m", "range_error_pct"]
                ].to_excel(xw, sheet_name="range_error", index=False)
        if not df_rng_sdr.empty:
            df_rng_sdr.to_excel(xw, sheet_name="range_error_per_sdr", index=False)
        df_excel[df_excel["adsb_alt_m"] > 100.0][
            ["UTC_Time", "SDR", "track_uid", "Callsign",
             "adsb_alt_m", "radar_alt_m", "altitude_error_m", "altitude_error_pct"]
        ].to_excel(xw, sheet_name="altitude_error", index=False)
        loc_cols = ["UTC_Time", "SDR", "track_uid", "Callsign",
                    "radar_lat", "radar_lon",
                    "adsb_lat", "adsb_lon",
                    "ref_lat", "ref_lon",
                    "position_error_m",
                    "direct_position_error_m", "direct_position_error_pct",
                    "direct_position_error_3d_m", "direct_position_error_3d_pct",
                    "ellipse_residual_m"]
        loc_cols = [c for c in loc_cols if c in loc.columns]
        loc[loc_cols].to_excel(xw, sheet_name="localisation_error", index=False)
        if not df_speed_err.empty:
            df_speed_err.to_excel(xw, sheet_name="speed_error", index=False)
        # Per-row radial-velocity sheet with both m/s and km/h.
        rv_cols = ["UTC_Time", "SDR", "track_uid", "Callsign",
                   "radar_radial_velocity_ms", "adsb_radial_velocity_ms",
                   "radial_velocity_error_ms",
                   "radar_radial_velocity_kmh", "adsb_radial_velocity_kmh",
                   "radial_velocity_error_kmh"]
        rv_cols = [c for c in rv_cols if c in df_excel.columns]
        if rv_cols and df_excel[rv_cols].dropna(subset=["radial_velocity_error_ms"]).shape[0] > 0:
            df_excel[rv_cols].dropna(subset=["radial_velocity_error_ms"]).to_excel(
                xw, sheet_name="radial_velocity_error", index=False)
        if not df_rv_err.empty:
            df_rv_err.to_excel(xw, sheet_name="radial_velocity_summary", index=False)
        if not df_pd.empty:
            df_pd.to_excel(xw, sheet_name="pd_vs_range", index=False)
        if not df_pfa.empty:
            df_pfa.to_excel(xw, sheet_name="pf_vs_range", index=False)
        if not df_lat.empty:
            df_lat.to_excel(xw, sheet_name="latency", index=False)
        if not df_rmse.empty:
            df_rmse.to_excel(xw, sheet_name="track_rmse", index=False)

    print("[SUCCESS] validation_metrics.xlsx written.")
    print(df_summary.to_string(index=False))


if __name__ == "__main__":
    main()