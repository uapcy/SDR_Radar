import os
import numpy as np
import pandas as pd
import openpyxl
from openpyxl.styles import Font, PatternFill, Alignment, Border, Side
from openpyxl.utils import get_column_letter

from validation_common import (
    load_config, load_radar_log, load_adsb_reference,
    filter_radar, filter_adsb, deduplicate, match_by_time_then_callsign,
    enrich_with_reference_positions, range_error_columns, altitude_error_columns,
    latency_summary, latest_radar_log,
)

def _style_sheet(ws, n_cols):
    header_fill = PatternFill("solid", fgColor="1F4E78")
    header_font = Font(name="Calibri", size=11, bold=True, color="FFFFFF")
    zebra_fill = PatternFill("solid", fgColor="F2F5F8")
    thin = Side(style="thin", color="D9D9D9")
    border = Border(left=thin, right=thin, top=thin, bottom=thin)
    for c in range(1, n_cols + 1):
        cell = ws.cell(row=1, column=c)
        cell.fill = header_fill
        cell.font = header_font
        cell.alignment = Alignment(horizontal="center", vertical="center", wrap_text=True)
    ws.row_dimensions[1].height = 28
    for r in range(2, ws.max_row + 1):
        for c in range(1, n_cols + 1):
            cell = ws.cell(row=r, column=c)
            cell.border = border
            if r % 2 == 0:
                cell.fill = zebra_fill
            cell.alignment = Alignment(horizontal="right" if c > 3 else "center", vertical="center")
    ws.freeze_panes = "A2"
    ws.auto_filter.ref = ws.dimensions
    for c in range(1, n_cols + 1):
        col_letter = get_column_letter(c)
        max_len = max(len(str(ws.cell(row=1, column=c).value or "")),
                      *(len(str(ws.cell(row=r, column=c).value or "")) for r in range(2, ws.max_row + 1)))
        ws.column_dimensions[col_letter].width = min(max(max_len + 4, 14), 40)

def main():
    cfg = load_config("PRadar.json")
    radar_file = latest_radar_log(".")
    if not radar_file:
        print("[ERROR] No radar_log_3d_*.csv found.")
        return

    df_radar = load_radar_log(radar_file)
    df_adsb = load_adsb_reference("adsb_local_reference.csv")
    df_radar = filter_radar(df_radar, cfg)
    df_adsb = filter_adsb(df_adsb, cfg)
    df_radar = deduplicate(df_radar)

    df_matched = match_by_time_then_callsign(df_radar, df_adsb, cfg)
    if df_matched.empty:
        print("[WARNING] No matches survived the gate.")
        return
    df_matched = enrich_with_reference_positions(df_matched, cfg)
    df_matched = range_error_columns(df_matched)
    df_matched = altitude_error_columns(df_matched)

    summary_rows = []
    for sdr in cfg["validation"]["include_sdr"]:
        g = df_matched[df_matched["SDR"] == sdr]
        if g.empty: continue
        alt_valid = g[g["adsb_alt_m"] > 100.0]
        summary_rows.append({
            "SDR": sdr,
            "matched_detections": len(g),
            "range_err_median_m": float(g["range_error_m"].median()),
            "range_err_best_m": float(g["range_error_m"].min()),
            "range_err_median_pct": float(g["range_error_pct"].median()),
            "alt_err_median_m": float(alt_valid["altitude_error_m"].median()) if len(alt_valid) else np.nan,
            "position_err_median_m": float(g["position_error_m"].median()),
            "ellipse_residual_median_m": float(g["ellipse_residual_m"].median()),
            "latency_median_ms": float(g["latency_ms"].median()) if "latency_ms" in g else np.nan,
        })
    df_summary = pd.DataFrame(summary_rows)

    df_excel = df_matched.copy()
    if "UTC_Time" in df_excel.columns:
        df_excel["UTC_Time"] = df_excel["UTC_Time"].dt.tz_localize(None)

    with pd.ExcelWriter("radar_adsb_filtered_error_table.xlsx", engine="openpyxl") as xw:
        df_summary.to_excel(xw, sheet_name="summary", index=False)
        df_excel[["UTC_Time", "SDR", "Callsign", "track_uid", "radar_bistatic_m", "adsb_bistatic_m",
                  "range_error_m", "range_error_pct", "radar_alt_m", "adsb_alt_m",
                  "altitude_error_m", "altitude_error_pct", "radar_lat", "radar_lon", "ref_lat", "ref_lon",
                  "position_error_m", "ellipse_residual_m", "latency_ms"]].to_excel(xw, sheet_name="detections", index=False)

    wb = openpyxl.load_workbook("radar_adsb_filtered_error_table.xlsx")
    for ws in wb.worksheets:
        _style_sheet(ws, ws.max_column)
    wb.save("radar_adsb_filtered_error_table.xlsx")
    print("[SUCCESS] radar_adsb_filtered_error_table.xlsx written.")
    print(df_summary.to_string(index=False))

if __name__ == "__main__":
    main()