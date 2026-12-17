import socket
import json
import numpy as np

HOST = '127.0.0.1'
PORT = 5051

def safe_num(v, fmt=".2f"):
    """Safely format a numeric value, handling None/NaN/Inf."""
    if v is None:
        return "null"
    try:
        f = float(v)
    except (TypeError, ValueError):
        return f"invalid({v!r})"
    if not np.isfinite(f):
        return "inf" if f > 0 else ("-inf" if f < 0 else "nan")
    return format(f, fmt)

def main():
    print(f"=== Connecting to {HOST}:{PORT} ===")
    
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(10.0)
        sock.connect((HOST, PORT))
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 * 1024 * 1024)
        print("[OK] Connected")
    except Exception as e:
        print(f"[FATAL] Cannot connect to {HOST}:{PORT} — {e}")
        print("Make sure Radar_2026.exe is running in real mode, Mode 1.")
        return

    # Read one full JSON frame (which may take multiple recv calls)
    buf = ""
    frame = None
    deadline = 15  # seconds
    import time
    start = time.time()

    try:
        while time.time() - start < deadline:
            data = sock.recv(65536)
            if not data:
                print("[WARN] Server closed connection")
                break
            buf += data.decode('utf-8', errors='ignore')
            if '\n' in buf:
                line, buf = buf.split('\n', 1)
                if line.strip():
                    try:
                        frame = json.loads(line)
                        print(f"[OK] Parsed frame: {len(line)} bytes")
                        break
                    except json.JSONDecodeError as e:
                        print(f"[WARN] JSON parse error: {e}")
    except socket.timeout:
        print("[FATAL] Timeout waiting for frame — C program is not sending data on port 5051")
        sock.close()
        return
    finally:
        sock.close()

    if frame is None:
        print("[FATAL] No valid frame received")
        return

    # --- Inspect the frame ---
    print("\n" + "=" * 60)
    print("FRAME TOP-LEVEL KEYS")
    print("=" * 60)
    for k in frame.keys():
        v = frame[k]
        if isinstance(v, list):
            print(f"  {k}: list[{len(v)}]")
        elif isinstance(v, dict):
            print(f"  {k}: dict({list(v.keys())[:5]}...)")
        else:
            print(f"  {k}: {type(v).__name__} = {v!r}")

    # --- Signal metrics ---
    print("\n" + "=" * 60)
    print("SIGNAL METRICS (6 channels expected)")
    print("=" * 60)
    metrics = frame.get('signal_metrics', [])
    if not metrics:
        print("  [ERROR] 'signal_metrics' key is missing or empty!")
    else:
        print(f"  Received {len(metrics)} channel(s)")
        for i, m in enumerate(metrics):
            strength = m.get('signal_strength')
            snr = m.get('snr')
            spectrum = m.get('spectrum')
            spec_len = len(spectrum) if isinstance(spectrum, list) else 0
            print(f"  Ch{i}: strength={safe_num(strength):>10}, snr={safe_num(snr):>10}, spectrum_len={spec_len}")

    # --- Ambiguity matrix ---
    print("\n" + "=" * 60)
    print("AMBIGUITY MATRIX")
    print("=" * 60)
    amb = frame.get('ambiguity_matrix', [])
    if not amb:
        print("  [ERROR] 'ambiguity_matrix' key is missing or empty!")
    else:
        try:
            a = np.array(amb, dtype=float)
            print(f"  Shape: {a.shape}")
            print(f"  Min:   {a.min():.6e}")
            print(f"  Max:   {a.max():.6e}")
            print(f"  Mean:  {a.mean():.6e}")
            print(f"  Std:   {a.std():.6e}")
            print(f"  Nonzero cells: {np.count_nonzero(a)} / {a.size} ({100*np.count_nonzero(a)/a.size:.1f}%)")
            
            if a.max() < 1e-12:
                print("  [DIAGNOSIS] ❌ Matrix is ALL ZEROS — CAF is producing no correlation.")
                print("             → Check antennas, AGC, and SDR initialization.")
            elif a.max() < 1e-3:
                print("  [DIAGNOSIS] ⚠️  Matrix has very small values (<1e-3).")
                print("             → Signal may be weak, or normalisation needed.")
            else:
                print("  [DIAGNOSIS] ✅ Matrix has non-trivial values — CAF is working!")
        except Exception as e:
            print(f"  [ERROR] Could not parse ambiguity matrix: {e}")
            print(f"  First row sample: {amb[0][:5] if amb and amb[0] else 'N/A'}")

    # --- Azimuth/elevation spectra ---
    print("\n" + "=" * 60)
    print("MUSIC SPECTRA")
    print("=" * 60)
    az = frame.get('azimuth_spectrum', [])
    el = frame.get('elevation_spectrum', [])
    
    if not az:
        print("  azimuth_spectrum: MISSING")
    else:
        az_arr = np.array(az, dtype=float)
        print(f"  azimuth_spectrum: len={len(az)}, max={az_arr.max():.6e}, mean={az_arr.mean():.6e}")
        if az_arr.max() < 1e-6:
            print("    [NOTE] All zeros → MUSIC is disabled (use_music=false)")
    
    if not el:
        print("  elevation_spectrum: MISSING")
    else:
        el_arr = np.array(el, dtype=float)
        print(f"  elevation_spectrum: len={len(el)}, max={el_arr.max():.6e}, mean={el_arr.mean():.6e}")

    # --- Targets ---
    print("\n" + "=" * 60)
    print("DETECTED TARGETS")
    print("=" * 60)
    targets = frame.get('targets', [])
    if not targets:
        print("  No targets in this frame (normal if nothing in beam)")
    else:
        print(f"  {len(targets)} target(s):")
        for i, t in enumerate(targets[:10]):
            print(f"  T{i}: lat={safe_num(t.get('latitude'))}, lon={safe_num(t.get('longitude'))}, "
                  f"vel={safe_num(t.get('velocity'))}, range={safe_num(t.get('range_m'))}")

    # --- Per-SDR arrays ---
    print("\n" + "=" * 60)
    print("PER-SDR TARGET ARRAYS")
    print("=" * 60)
    for sdr_key in ['sdr1', 'sdr2', 'sdr3']:
        arr = frame.get(sdr_key, [])
        print(f"  {sdr_key}: {len(arr)} target(s)")

    # --- Final verdict ---
    print("\n" + "=" * 60)
    print("FINAL VERDICT")
    print("=" * 60)
    
    has_valid_metrics = (
        metrics 
        and all(
            m.get('signal_strength') is not None 
            and np.isfinite(float(m.get('signal_strength', 0)))
            for m in metrics
        )
    )
    has_nonzero_amb = amb and np.array(amb, dtype=float).max() > 1e-6

    if not has_valid_metrics:
        print("  ❌ signal_metrics contains null/NaN → FIX data_validator.c + json_outputDS.c")
    elif not has_nonzero_amb:
        print("  ❌ ambiguity_matrix is all zeros → FIX antennas/AGC")
    else:
        print("  ✅ Pipeline is producing valid data — the plots should work!")


if __name__ == '__main__':
    main()