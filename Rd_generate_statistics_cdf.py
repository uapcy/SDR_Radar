import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt


def get_script_dir():
    return os.path.dirname(os.path.abspath(__file__))


def get_eval_excel_path():
    return os.path.join(get_script_dir(), "evaluation", "Radar_Evaluation_Results.xlsx")


def analyze_and_plot_results():
    excel_path = get_eval_excel_path()
    eval_dir = os.path.dirname(excel_path)
    os.makedirs(eval_dir, exist_ok=True)

    if not os.path.exists(excel_path):
        print(f"[ERROR] Δεν βρέθηκε το αρχείο δεδομένων στο: {excel_path}")
        print("Βεβαιωθείτε ότι ο Evaluator έχει τρέξει και έχει αποθηκεύσει δεδομένα.")
        return

    print(f"[INFO] Φόρτωση δεδομένων από: {excel_path}")
    df = pd.read_excel(excel_path)
    print(f"[INFO] Διαθέσιμες στήλες στο Excel: {list(df.columns)}")

    pos_col = None
    for col in ["Position Error (m)", "Absolute Pos Error (m)"]:
        if col in df.columns:
            pos_col = col
            break

    if pos_col is None:
        print("[ERROR] Δεν βρέθηκε κατάλληλη στήλη σφάλματος θέσης στο αρχείο Excel.")
        return

    df_filtered = df.dropna(subset=[pos_col])

    if len(df_filtered) == 0:
        print("[WARN] Δεν βρέθηκαν επαρκή δεδομένα με επιτυχημένα matches για στατιστική ανάλυση.")
        return

    print("\n=======================================================")
    print("      NEMESIS PRADAR - STATISTICAL SUMMARY REPORT      ")
    print("=======================================================")

    skip_cols = {
        "Time (UTC/Local)", "Timestamp", "Radar Track ID",
        "Target ID", "Target Dim", "Matched ADS-B Callsign", "Matched Callsign", "Callsign"
    }

    for col in df_filtered.columns:
        if col in skip_cols:
            continue

        data = pd.to_numeric(df_filtered[col], errors="coerce").dropna()
        if len(data) > 0:
            mean_val = np.mean(data)
            median_val = np.median(data)
            std_val = np.std(data)

            print(f"\n[*] {col}:")
            print(f"    - Mean (Μέσος Όρος):   {mean_val:.2f}")
            print(f"    - Median (Διάμεσος):   {median_val:.2f}")
            print(f"    - Std Dev (Τυπ. Απόκλ): {std_val:.2f}")

    print("\n=======================================================")

    plt.figure(figsize=(8, 6), dpi=300)

    data_sorted = np.sort(pd.to_numeric(df_filtered[pos_col], errors="coerce").dropna())
    if len(data_sorted) > 1:
        p = 1.0 * np.arange(len(data_sorted)) / (len(data_sorted) - 1)

        plt.plot(data_sorted, p, marker=".", linestyle="-", color="#0284c7", linewidth=2, label="Empirical CDF")
        plt.title(f"CDF of {pos_col} (Radar vs ADS-B Truth)", fontsize=12, fontweight="bold", pad=15)
        plt.xlabel(pos_col, fontsize=11)
        plt.ylabel("Cumulative Probability", fontsize=11)
        plt.grid(True, linestyle="--", alpha=0.6)
        plt.legend(loc="lower right")

        output_img = os.path.join(eval_dir, "Position_Error_CDF.png")
        plt.savefig(output_img)
        print(f"[INFO] Το γράφημα CDF αποθηκεύτηκε επιτυχώς στο: {output_img}")

        plt.close()


if __name__ == "__main__":
    analyze_and_plot_results()