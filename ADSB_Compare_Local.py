import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

from validation_common import (
    load_config, load_radar_log, load_adsb_reference,
    filter_radar, filter_adsb, deduplicate, match_by_time_then_callsign,
    enrich_with_reference_positions, range_error_columns, latest_radar_log,
)

def main():
    print("--- Multi-SDR Radar vs. ADS-B Comparison ---")
    cfg = load_config("PRadar.json")
    radar_file = latest_radar_log(".")
    if not radar_file:
        print("[ERROR] No radar_log_3d_*.csv found.")
        return
    print(f"[INFO] Using radar log: {radar_file}")

    df_radar = load_radar_log(radar_file)
    df_adsb = load_adsb_reference("adsb_local_reference.csv")

    df_radar = filter_radar(df_radar, cfg)
    df_adsb = filter_adsb(df_adsb, cfg)
    print(f"[INFO] Radar detections after filter: {len(df_radar)}")
    print(f"[INFO] ADS-B samples after filter:    {len(df_adsb)}")

    df_radar = deduplicate(df_radar)
    print(f"[INFO] Radar detections after dedup:  {len(df_radar)}")

    df_matched = match_by_time_then_callsign(df_radar, df_adsb, cfg)
    print(f"[INFO] Time-matched detections:       {len(df_matched)}")

    if df_matched.empty:
        print("[WARNING] No matches survived the gate.")
        return

    df_matched = enrich_with_reference_positions(df_matched, cfg)
    df_matched = range_error_columns(df_matched)

    print("\n--- Per-SDR range error ---")
    for sdr in cfg["validation"]["include_sdr"]:
        g = df_matched[df_matched["SDR"] == sdr]
        if g.empty:
            print(f"  {sdr}: no matches")
            continue
        print(f"  {sdr}: n={len(g):3d} | median={g['range_error_m'].median():9.1f} m "
              f"| best={g['range_error_m'].min():8.1f} m "
              f"| median%={g['range_error_pct'].median():6.2f}%")

    # FIX: Remove timezone before saving to Excel
    df_excel = df_matched.copy()
    if "UTC_Time" in df_excel.columns:
        df_excel["UTC_Time"] = df_excel["UTC_Time"].dt.tz_localize(None)
    if "adsb_time" in df_excel.columns:
        df_excel["adsb_time"] = df_excel["adsb_time"].dt.tz_localize(None)

    out_xlsx = "radar_adsb_matched_report.xlsx"
    df_excel.to_excel(out_xlsx, index=False)
    print(f"[INFO] Matched report saved to '{out_xlsx}'")

    # ---- Figures ----
    fig, axes = plt.subplots(1, 3, figsize=(18, 6))
    ax = axes[0]
    for sdr in cfg["validation"]["include_sdr"]:
        g = df_matched[df_matched["SDR"] == sdr]
        if not g.empty:
            ax.scatter(g["adsb_bistatic_m"] / 1000.0, g["radar_bistatic_m"] / 1000.0, s=40, alpha=0.8, label=sdr)
    lim = max(60, float(df_matched[["adsb_bistatic_m", "radar_bistatic_m"]].max().max()) / 1000.0 + 5)
    ax.plot([0, lim], [0, lim], "k--", linewidth=1, label="1:1")
    ax.set_xlabel("ADS-B bistatic range sum (km)")
    ax.set_ylabel("Radar bistatic range sum (km)")
    ax.set_title("Range agreement")
    ax.legend(fontsize="small"); ax.grid(True, linestyle=":", alpha=0.6)

    ax = axes[1]
    sc = ax.scatter(df_matched["adsb_lon"], df_matched["adsb_lat"], c=df_matched["position_error_m"] / 1000.0, cmap="RdYlGn_r", s=60, edgecolors="k", alpha=0.9)
    ax.set_xlabel("Longitude (°E)"); ax.set_ylabel("Latitude (°N)"); ax.set_title("Localisation error (km)")
    plt.colorbar(sc, ax=ax, label="Position error (km)"); ax.grid(True, linestyle=":", alpha=0.6)

    ax = axes[2]
    ax.hist(df_matched["range_error_m"] / 1000.0, bins=20, color="steelblue", edgecolor="k")
    ax.set_xlabel("Bistatic range error (km)"); ax.set_ylabel("Count"); ax.set_title("Range error distribution")
    ax.grid(True, linestyle=":", alpha=0.6)

    plt.tight_layout()
    plt.savefig("sdr_vs_adsb_comparison.png", dpi=300)
    print("[INFO] Figure saved to 'sdr_vs_adsb_comparison.png'")
    plt.show()

if __name__ == "__main__":
    main()