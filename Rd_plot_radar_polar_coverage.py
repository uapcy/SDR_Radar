import os
import json
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt


def get_script_dir():
    return os.path.dirname(os.path.abspath(__file__))


def get_eval_excel_path():
    return os.path.join(get_script_dir(), "evaluation", "Radar_Evaluation_Results.xlsx")


def load_config(config_path="PRadar.json"):
    resolved_cfg = os.path.join(get_script_dir(), config_path)
    if not os.path.exists(resolved_cfg):
        raise FileNotFoundError(f"{resolved_cfg} is required for real mode.")
    with open(resolved_cfg, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    sdr_pos = cfg["sdr_position"]
    return float(sdr_pos["yagi_azimuth_deg"])


YAGI_AZIMUTH_DEG = load_config()


def plot_true_adsb_overlay(ax, df_subset):
    az_col = next((col for col in ["True Azimuth (deg)", "True Azimuth"] if col in df_subset.columns), None)
    rng_col = next((col for col in ["ADS-B Range (km)", "True Range (km)"] if col in df_subset.columns), None)
    if az_col and rng_col:
        valid_true = df_subset.dropna(subset=[az_col, rng_col])
        if len(valid_true) > 0:
            ax.scatter(
                np.deg2rad(pd.to_numeric(valid_true[az_col], errors="coerce")),
                pd.to_numeric(valid_true[rng_col], errors="coerce"),
                color="#ef4444",
                marker="+",
                s=110,
                linewidth=2.0,
                zorder=5,
                label="Actual ADS-B Target (+)"
            )


def generate_all_six_scientific_plots():
    excel_path = get_eval_excel_path()
    eval_dir = os.path.dirname(excel_path)
    os.makedirs(eval_dir, exist_ok=True)

    if not os.path.exists(excel_path):
        print(f"[ERROR] Δεν βρέθηκε το αρχείο δεδομένων στο: {excel_path}")
        return

    print(f"[INFO] Φόρτωση πραγματικών δεδομένων από: {excel_path}")
    df = pd.read_excel(excel_path)
    print(f"[INFO] Διαθέσιμες στήλες στο Excel: {list(df.columns)}")

    range_col = next((col for col in ["Range (km)", "Bistatic Range (km)", "Range"] if col in df.columns), None)
    azimuth_col = next((col for col in ["Azimuth (deg)", "Azimuth", "Bearing", "Angle", "Azimuth (°)"] if col in df.columns), None)
    pos_error_col = next((col for col in ["Position Error (m)", "Absolute Pos Error (m)"] if col in df.columns), None)
    range_err_col = next((col for col in ["Range Error (%)", "Range Err (%)"] if col in df.columns), None)
    alt_err_col = next((col for col in ["Alt Error (%)", "Altitude Error (%)"] if col in df.columns), None)

    if range_col is None or azimuth_col is None:
        print("[ERROR] Λείπουν βασικές στήλες απόστασης ή αζιμουθίου στο Excel.")
        return

    df_clean = df.dropna(subset=[range_col, azimuth_col]).copy()
    if len(df_clean) == 0:
        print("[WARN] Δεν βρέθηκαν έγκυρες γραμμές με πραγματικά δεδομένα.")
        return

    r = pd.to_numeric(df_clean[range_col], errors="coerce")
    antenna_dir_rad = np.deg2rad(YAGI_AZIMUTH_DEG)

    max_candidates = list(r.dropna())
    for true_r_col in ["ADS-B Range (km)", "True Range (km)"]:
        if true_r_col in df_clean.columns:
            max_candidates.extend(list(pd.to_numeric(df_clean[true_r_col], errors="coerce").dropna()))
    if not max_candidates or max(max_candidates) <= 0:
        print("[WARN] Δεν βρέθηκαν θετικές τιμές εμβέλειας.")
        return
    max_r = max(max_candidates)

    if pos_error_col:
        valid_pos = df_clean.dropna(subset=[pos_error_col])
        if len(valid_pos) > 0:
            fig, ax = plt.subplots(figsize=(8.5, 8.5), subplot_kw={"projection": "polar"}, dpi=300)
            ax.plot([antenna_dir_rad, antenna_dir_rad], [0, max_r], color="#ef4444", linewidth=2.5, linestyle="--", label=f"Antenna Main Beam ({YAGI_AZIMUTH_DEG:.1f}°)")
            sc1 = ax.scatter(np.deg2rad(valid_pos[azimuth_col]), valid_pos[range_col], c=valid_pos[pos_error_col], cmap="viridis", s=60, alpha=0.85, edgecolors="k", linewidth=0.5, label="Radar Detection")
            plot_true_adsb_overlay(ax, valid_pos)
            ax.set_theta_zero_location("N")
            ax.set_theta_direction(-1)
            ax.set_rlabel_position(45)
            ax.set_title("1. NEMESIS PRADAR - Polar Coverage: Absolute Position Error", va="bottom", fontsize=11, fontweight="bold", pad=42)
            cbar1 = plt.colorbar(sc1, ax=ax, pad=0.12, shrink=0.7)
            cbar1.set_label("Absolute Position Error [m]", fontsize=9)
            ax.legend(loc="upper left", bbox_to_anchor=(1.18, 0.92), borderaxespad=0.0)
            plt.savefig(os.path.join(eval_dir, "Radar_360_Polar_Position_Error_Pure.png"), bbox_inches="tight")
            plt.close()
            print("[INFO] 1/6 Αποθηκεύτηκε.")

    if range_err_col:
        valid_rng = df_clean.dropna(subset=[range_err_col])
        if len(valid_rng) > 0:
            fig, ax = plt.subplots(figsize=(8.5, 8.5), subplot_kw={"projection": "polar"}, dpi=300)
            ax.plot([antenna_dir_rad, antenna_dir_rad], [0, max_r], color="#ef4444", linewidth=2.5, linestyle="--", label=f"Antenna Main Beam ({YAGI_AZIMUTH_DEG:.1f}°)")
            sc2 = ax.scatter(np.deg2rad(valid_rng[azimuth_col]), valid_rng[range_col], c=valid_rng[range_err_col], cmap="plasma", s=60, alpha=0.85, edgecolors="k", linewidth=0.5, label="Radar Detection")
            plot_true_adsb_overlay(ax, valid_rng)
            ax.set_theta_zero_location("N")
            ax.set_theta_direction(-1)
            ax.set_rlabel_position(45)
            ax.set_title("2. NEMESIS PRADAR - Polar Coverage: Range Error (%)", va="bottom", fontsize=11, fontweight="bold", pad=42)
            cbar2 = plt.colorbar(sc2, ax=ax, pad=0.12, shrink=0.7)
            cbar2.set_label("Range Error [%]", fontsize=9)
            ax.legend(loc="upper left", bbox_to_anchor=(1.18, 0.92), borderaxespad=0.0)
            plt.savefig(os.path.join(eval_dir, "Radar_360_Polar_Range_Error_Pct_Pure.png"), bbox_inches="tight")
            plt.close()
            print("[INFO] 2/6 Αποθηκεύτηκε.")

    if alt_err_col:
        valid_alt = df_clean.dropna(subset=[alt_err_col])
        if len(valid_alt) > 0:
            fig, ax = plt.subplots(figsize=(8.5, 8.5), subplot_kw={"projection": "polar"}, dpi=300)
            ax.plot([antenna_dir_rad, antenna_dir_rad], [0, max_r], color="#ef4444", linewidth=2.5, linestyle="--", label=f"Antenna Main Beam ({YAGI_AZIMUTH_DEG:.1f}°)")
            sc3 = ax.scatter(np.deg2rad(valid_alt[azimuth_col]), valid_alt[range_col], c=valid_alt[alt_err_col], cmap="magma", s=60, alpha=0.85, edgecolors="k", linewidth=0.5, label="Radar Detection")
            plot_true_adsb_overlay(ax, valid_alt)
            ax.set_theta_zero_location("N")
            ax.set_theta_direction(-1)
            ax.set_rlabel_position(45)
            ax.set_title("3. NEMESIS PRADAR - Polar Coverage: Altitude Error (%)", va="bottom", fontsize=11, fontweight="bold", pad=42)
            cbar3 = plt.colorbar(sc3, ax=ax, pad=0.12, shrink=0.7)
            cbar3.set_label("Altitude Error [%]", fontsize=9)
            ax.legend(loc="upper left", bbox_to_anchor=(1.18, 0.92), borderaxespad=0.0)
            plt.savefig(os.path.join(eval_dir, "Radar_360_Polar_Altitude_Error_Pct_Pure.png"), bbox_inches="tight")
            plt.close()
            print("[INFO] 3/6 Αποθηκεύτηκε.")

    if range_err_col:
        valid_rng = df_clean.dropna(subset=[range_err_col])
        if len(valid_rng) > 0:
            fig, ax = plt.subplots(figsize=(9, 5), dpi=300)
            ax.scatter(valid_rng[range_col], valid_rng[range_err_col], color="#0284c7", alpha=0.8, edgecolors="k", s=45, linewidth=0.5, label="Radar Detection")
            adsb_r_col = next((col for col in ["ADS-B Range (km)", "True Range (km)"] if col in valid_rng.columns), None)
            if adsb_r_col:
                valid_t_rng = valid_rng.dropna(subset=[adsb_r_col])
                if len(valid_t_rng) > 0:
                    ax.scatter(valid_t_rng[adsb_r_col], valid_t_rng[range_err_col], color="#ef4444", marker="+", s=90, linewidth=1.8, label="Actual ADS-B Range (+)")
            ax.set_title("4. NEMESIS PRADAR - Range Error (%) vs Bistatic Range", fontsize=11, fontweight="bold", pad=15)
            ax.set_xlabel("Bistatic Range [km]", fontsize=10)
            ax.set_ylabel("Range Error [%]", fontsize=10)
            ax.grid(True, linestyle="--", alpha=0.6)
            ax.legend(loc="upper right")
            plt.savefig(os.path.join(eval_dir, "Linear_Range_Error_vs_Distance_Pure.png"), bbox_inches="tight")
            plt.close()
            print("[INFO] 4/6 Αποθηκεύτηκε.")

    if alt_err_col:
        valid_alt = df_clean.dropna(subset=[alt_err_col])
        if len(valid_alt) > 0:
            fig, ax = plt.subplots(figsize=(9, 5), dpi=300)
            ax.scatter(valid_alt[range_col], valid_alt[alt_err_col], color="#7c3aed", alpha=0.8, edgecolors="k", s=45, linewidth=0.5, label="Radar Detection")
            adsb_a_r_col = next((col for col in ["ADS-B Range (km)", "True Range (km)"] if col in valid_alt.columns), None)
            if adsb_a_r_col:
                valid_t_alt = valid_alt.dropna(subset=[adsb_a_r_col])
                if len(valid_t_alt) > 0:
                    ax.scatter(valid_t_alt[adsb_a_r_col], valid_t_alt[alt_err_col], color="#ef4444", marker="+", s=90, linewidth=1.8, label="Actual ADS-B Range (+)")
            ax.set_title("5. NEMESIS PRADAR - Altitude Error (%) vs Bistatic Range (Scale up to 200%)", fontsize=11, fontweight="bold", pad=15)
            ax.set_xlabel("Bistatic Range [km]", fontsize=10)
            ax.set_ylabel("Altitude Error [%]", fontsize=10)
            ax.set_ylim(0, 200)
            ax.grid(True, linestyle="--", alpha=0.6)
            ax.legend(loc="upper right")
            plt.savefig(os.path.join(eval_dir, "Linear_Altitude_Error_vs_Distance_Pure.png"), bbox_inches="tight")
            plt.close()
            print("[INFO] 5/6 Αποθηκεύτηκε.")

    if pos_error_col:
        valid_time = df_clean.dropna(subset=[pos_error_col]).copy()
        if len(valid_time) > 0:
            fig, ax = plt.subplots(figsize=(10, 5), dpi=300)
            pos_errs = pd.to_numeric(valid_time[pos_error_col], errors="coerce")
            ax.plot(range(len(valid_time)), pos_errs, marker="o", linestyle="-", color="#0284c7", linewidth=1.5, markersize=4)
            ax.set_title("6. NEMESIS PRADAR - Time Drift & Error Stability Analysis over Execution", fontsize=11, fontweight="bold", pad=15)
            ax.set_xlabel("Evaluation Sequence Index (Time Progression)", fontsize=10)
            ax.set_ylabel("Absolute Position Error [m]", fontsize=10)
            ax.grid(True, linestyle="--", alpha=0.6)
            if len(valid_time) > 2:
                z = np.polyfit(range(len(valid_time)), pos_errs, 1)
                p = np.poly1d(z)
                ax.plot(range(len(valid_time)), p(range(len(valid_time))), color="#ef4444", linestyle="--", linewidth=2, label=f"Trend Slope: {z[0]:.2f} m/step")
                ax.legend(loc="upper left")
            plt.savefig(os.path.join(eval_dir, "Time_Drift_Error_Stability_Pure.png"), bbox_inches="tight")
            plt.close()
            print("[INFO] 6/6 Αποθηκεύτηκε.")

    print("[SUCCESS] Και τα 6 επιστημονικά διαγράμματα δημιουργήθηκαν επιτυχώς με επικάλυψη ADS-B (+)!")


if __name__ == "__main__":
    generate_all_six_scientific_plots()