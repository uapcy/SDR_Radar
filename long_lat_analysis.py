# long_lat_analysis.py
# Honest visualisations only.  No synthetic azimuths.
#   Figure A: range agreement (radar vs. ADS-B bistatic sum), one panel per SDR.
#   Figure B: localisation error vs. true ADS-B position on a Cyprus map.

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import seaborn as sns

from validation_common import (
    load_config, load_radar_log, load_adsb_reference,
    filter_radar, filter_adsb, deduplicate, match_by_time_then_callsign,
    enrich_with_reference_positions, range_error_columns, latest_radar_log,
)


def main():
    cfg = load_config("PRadar.json")
    radar_file = latest_radar_log(".")
    if not radar_file:
        print("[ERROR] No radar_log_3d_*.csv found.")
        return
    df_radar = deduplicate(filter_radar(load_radar_log(radar_file), cfg))
    df_adsb = filter_adsb(load_adsb_reference("adsb_local_reference.csv"), cfg)

    df = match_by_time_then_callsign(df_radar, df_adsb, cfg)
    if df.empty:
        print("[WARNING] No matches.")
        return
    df = enrich_with_reference_positions(df, cfg)
    df = range_error_columns(df)

    sns.set_theme(style="whitegrid")
    rx = cfg["sdr_position"]
    yagi = float(rx["yagi_azimuth_deg"])

    # ---- Figure A: range agreement per SDR ----
    sdrs = cfg["validation"]["include_sdr"]
    n = len(sdrs)
    fig, axes = plt.subplots(1, n, figsize=(6 * n, 5), squeeze=False)
    for i, sdr in enumerate(sdrs):
        ax = axes[0][i]
        g = df[df["SDR"] == sdr]
        if g.empty:
            ax.set_title(f"{sdr}: no matches")
            continue
        sc = ax.scatter(g["adsb_bistatic_m"] / 1000.0,
                        g["radar_bistatic_m"] / 1000.0,
                        c=g["range_error_m"] / 1000.0,
                        cmap="RdYlGn_r", s=50, edgecolors="k", alpha=0.85)
        lim = max(60, float(g[["adsb_bistatic_m", "radar_bistatic_m"]].max().max()) / 1000.0 + 5)
        ax.plot([0, lim], [0, lim], "k--", lw=1, label="1:1")
        ax.set_xlim(0, lim); ax.set_ylim(0, lim)
        ax.set_xlabel("ADS-B bistatic range (km)")
        ax.set_ylabel("Radar bistatic range (km)")
        ax.set_title(f"{sdr} (Yagi {yagi:.0f}°)")
        ax.grid(True, ls=":", alpha=0.6)
        plt.colorbar(sc, ax=ax, label="Error (km)")
    plt.tight_layout()
    plt.savefig("figureA_range_agreement.png", dpi=300)
    plt.close()
    print("[INFO] Saved figureA_range_agreement.png")

    # ---- Figure B: localisation error on map ----
    fig, ax = plt.subplots(figsize=(11, 9))
    ax.scatter(rx["lon"], rx["lat"], marker="^", s=250, color="black",
               zorder=10, label=f"SDR receiver (Yagi {yagi:.0f}°)")
    for tx in cfg["transmitters"]:
        if tx.get("lat", 0.0) != 0.0:
            ax.scatter(tx["lon"], tx["lat"], marker="*", s=180,
                       color="blue", zorder=9,
                       label=f"TX {tx.get('freq', 0):.0f} MHz" if tx is cfg["transmitters"][0] else None)
    sc = ax.scatter(df["adsb_lon"], df["adsb_lat"],
                    c=df["position_error_m"] / 1000.0,
                    cmap="RdYlGn_r", s=70, edgecolors="k",
                    alpha=0.9, zorder=5)
    plt.colorbar(sc, ax=ax, label="Position error (km)")
    ax.set_xlabel("Longitude (°E)")
    ax.set_ylabel("Latitude (°N)")
    ax.set_title("Localisation error vs. true ADS-B position")
    ax.grid(True, ls=":", alpha=0.6)
    ax.legend(loc="upper left", fontsize=9)
    plt.tight_layout()
    plt.savefig("figureB_position_error_map.png", dpi=300)
    plt.close()
    print("[INFO] Saved figureB_position_error_map.png")


if __name__ == "__main__":
    main()