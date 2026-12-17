import argparse
import json
import math
import re
import socket
import sys
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple


DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 5051
DEFAULT_REPORT_INTERVAL_SEC = 2.0
NUM_SDRS = 3

EXPECTED_MATRIX_ROWS = 64     # LAGS / 4 (256 / 4)
EXPECTED_MATRIX_COLS = 512    # DOPPLERS / 32 (16384 / 32)
MAX_REASONABLE_ABS_SPEED_MPS = 1500.0
MAX_REASONABLE_BISTATIC_RANGE_M = 500_000.0
MAX_REASONABLE_RESIDUAL_M = 50_000.0
MIN_ALTITUDE_M = -1_000.0
MAX_ALTITUDE_M = 100_000.0

CHECK_META: List[Tuple[str, str, str, str]] = [
    ("T-01", "Device Config & sr_eff", "sdr_manager3.c / ambiguity3.c", "FAIL"),
    ("T-02", "IQ Callbacks & Ring Buffer", "sdr_manager3.c", "WARN"),
    ("T-03", "Readiness & Sync Gating", "sdr_manager3.c / main1.c", "WARN"),
    ("T-04", "Spectrum & SNR Sanity", "data_validator.c", "WARN"),
    ("T-05", "Direct Lag & DPC", "ambiguity3.c", "WARN"),
    ("T-06", "RD Map & Doppler Notch", "ambiguity3.c", "FAIL"),
    ("T-07", "Doppler, Speed & Bistatic", "ambiguity3.c / modules2DS2.c", "WARN"),
    ("T-08", "2D CFAR & Peaks", "detection_2.c / modules2DS2.c", "WARN"),
    ("T-09", "MUSIC & Angles", "MUSIC_algorithm.c / modules2DS2.c", "WARN"),
    ("T-10", "Multilateration, UKF & JSON", "modules2DS2.c / UKF_tracking_2.c", "WARN"),
]


@dataclass
class CheckStat:
    check_id: str
    name: str
    stage: str
    severity_on_fail: str = "FAIL"
    pass_count: int = 0
    fail_count: int = 0
    no_target_frames: int = 0
    last_issue: str = "-"
    last_updated: float = field(default_factory=time.time)

    @property
    def status(self) -> str:
        if self.fail_count > 0:
            return self.severity_on_fail
        if self.pass_count > 0:
            return "PASS"
        if self.no_target_frames > 0:
            return "NO_TGT"
        return "IDLE"

    def record_pass(self) -> None:
        self.pass_count += 1
        self.last_updated = time.time()

    def record_fail(self, detail: str) -> None:
        self.fail_count += 1
        self.last_issue = detail[:95]
        self.last_updated = time.time()

    def record_no_target(self) -> None:
        self.no_target_frames += 1
        self.last_updated = time.time()


@dataclass
class SdrFlowSnapshot:
    sdr_id: int
    channels_seen: int = 0
    last_sig_db: Optional[float] = None
    last_snr_db: Optional[float] = None
    frame_target_count: int = 0
    total_targets_seen: int = 0
    last_r_bin: Optional[int] = None
    last_d_bin: Optional[int] = None
    last_dop_hz: Optional[float] = None
    last_bist_m: Optional[float] = None
    last_vel_mps: Optional[float] = None
    last_res_m: Optional[float] = None
    last_pos_valid: Optional[bool] = None


def is_finite_number(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(val)


def fmt_num(val: Optional[float], fmt: str = ".1f", suffix: str = "") -> str:
    if val is None or not math.isfinite(val):
        return "-"
    return f"{val:{fmt}}{suffix}"


def find_non_finite_paths(obj: Any, prefix: str = "") -> List[str]:
    bad_paths: List[str] = []
    if isinstance(obj, dict):
        for k, v in obj.items():
            path = f"{prefix}.{k}" if prefix else str(k)
            bad_paths.extend(find_non_finite_paths(v, path))
    elif isinstance(obj, list):
        for idx, item in enumerate(obj):
            path = f"{prefix}[{idx}]"
            bad_paths.extend(find_non_finite_paths(item, path))
    elif isinstance(obj, float) and not math.isfinite(obj):
        bad_paths.append(f"{prefix}={obj}")
    return bad_paths


def create_check_dict() -> Dict[str, CheckStat]:
    return {
        cid: CheckStat(cid, name, stage, sev)
        for cid, name, stage, sev in CHECK_META
    }


class StreamValidator:
    def __init__(self, num_sdrs: int = NUM_SDRS) -> None:
        self.num_sdrs = num_sdrs
        self.frames_received: int = 0
        self.json_parse_errors: int = 0
        self.global_checks: Dict[str, CheckStat] = create_check_dict()
        self.per_sdr_checks: Dict[int, Dict[str, CheckStat]] = {
            sdr: create_check_dict() for sdr in range(num_sdrs)
        }
        self.sdr_flow: Dict[int, SdrFlowSnapshot] = {
            sdr: SdrFlowSnapshot(sdr_id=sdr) for sdr in range(num_sdrs)
        }

    def _record_pass(self, check_id: str, sdr: Optional[int] = None) -> None:
        self.global_checks[check_id].record_pass()
        if sdr is not None and 0 <= sdr < self.num_sdrs:
            self.per_sdr_checks[sdr][check_id].record_pass()

    def _record_fail(self, check_id: str, detail: str, sdr: Optional[int] = None) -> None:
        self.global_checks[check_id].record_fail(detail)
        if sdr is not None and 0 <= sdr < self.num_sdrs:
            self.per_sdr_checks[sdr][check_id].record_fail(detail)

    def _record_no_target(self, sdr: int) -> None:
        if 0 <= sdr < self.num_sdrs:
            for cid in ("T-05", "T-07", "T-08", "T-09", "T-10"):
                self.per_sdr_checks[sdr][cid].record_no_target()

    def record_json_error(self, detail: str) -> None:
        self.json_parse_errors += 1
        self._record_fail("T-01", detail, sdr=None)

    @staticmethod
    def _extract_target_sdr(target: Dict[str, Any], default_sdr: Optional[int] = None) -> int:
        for key in ("sdr_index", "detecting_sdr"):
            if key in target and isinstance(target[key], int) and not isinstance(target[key], bool):
                if 0 <= target[key] < NUM_SDRS:
                    return target[key]
        return default_sdr if (default_sdr is not None and 0 <= default_sdr < NUM_SDRS) else 0

    def _collect_targets_by_sdr(self, payload: Dict[str, Any]) -> Dict[int, List[Dict[str, Any]]]:
        grouped: Dict[int, List[Dict[str, Any]]] = {s: [] for s in range(self.num_sdrs)}
        seen_ids = set()

        for sdr in range(self.num_sdrs):
            sdr_key = f"sdr{sdr + 1}"
            arr = payload.get(sdr_key)
            if isinstance(arr, list):
                for item in arr:
                    if isinstance(item, dict):
                        grouped[sdr].append(item)
                        seen_ids.add(id(item))

        targets = payload.get("targets")
        if isinstance(targets, list):
            for item in targets:
                if isinstance(item, dict) and id(item) not in seen_ids:
                    sdr = self._extract_target_sdr(item, default_sdr=0)
                    grouped[sdr].append(item)

        return grouped

    def _update_sdr_flow_metrics(self, sig: Any) -> None:
        for sdr in range(self.num_sdrs):
            self.sdr_flow[sdr].channels_seen = 0

        if not isinstance(sig, list):
            return

        for ch_idx, entry in enumerate(sig):
            sdr = ch_idx // 2
            if not (0 <= sdr < self.num_sdrs) or not isinstance(entry, dict):
                continue
            snap = self.sdr_flow[sdr]
            snap.channels_seen += 1
            if is_finite_number(entry.get("signal_strength")):
                snap.last_sig_db = float(entry["signal_strength"])
            if is_finite_number(entry.get("snr")):
                snap.last_snr_db = float(entry["snr"])

    def _update_sdr_flow_targets(self, grouped_targets: Dict[int, List[Dict[str, Any]]]) -> None:
        for sdr in range(self.num_sdrs):
            items = grouped_targets[sdr]
            snap = self.sdr_flow[sdr]
            snap.frame_target_count = len(items)
            snap.total_targets_seen += len(items)
            if not items:
                continue

            last_t = items[-1]
            if is_finite_number(last_t.get("range_bin")):
                snap.last_r_bin = int(last_t["range_bin"])
            if is_finite_number(last_t.get("doppler_bin")):
                snap.last_d_bin = int(last_t["doppler_bin"])
            if is_finite_number(last_t.get("doppler_hz")):
                snap.last_dop_hz = float(last_t["doppler_hz"])
            if is_finite_number(last_t.get("bistatic_range_m")):
                snap.last_bist_m = float(last_t["bistatic_range_m"])
            elif is_finite_number(last_t.get("range_m")):
                snap.last_bist_m = float(last_t["range_m"])

            for v_key in ("velocity", "radial_velocity_mps", "ukf_speed_mps"):
                if is_finite_number(last_t.get(v_key)):
                    snap.last_vel_mps = float(last_t[v_key])
                    break

            if is_finite_number(last_t.get("ellipse_residual_m")):
                snap.last_res_m = float(last_t["ellipse_residual_m"])
            if "position_valid" in last_t:
                snap.last_pos_valid = bool(last_t["position_valid"])

    def validate_payload(self, payload: Any) -> None:
        self.frames_received += 1

        if not isinstance(payload, dict):
            self._record_fail("T-01", f"Root JSON is {type(payload).__name__}, expected dict")
            return

        non_finite = find_non_finite_paths(payload)
        if non_finite:
            self._record_fail("T-01", f"Non-finite in JSON: {', '.join(non_finite[:3])}")
        else:
            self._record_pass("T-01")

        # T-02 & T-03: Frame mode & channel metrics
        sig = payload.get("signal_metrics")
        self._update_sdr_flow_metrics(sig)

        mode_val = payload.get("mode")
        if is_finite_number(mode_val) and int(mode_val) in (0, 1, 2, 3):
            self._record_pass("T-03")
        else:
            self._record_fail("T-03", f"Unexpected mode={mode_val}")

        if sig is None:
            self._record_fail("T-02", "Missing signal_metrics")
            self._record_fail("T-04", "Missing signal_metrics")
        elif isinstance(sig, list):
            if len(sig) == 0:
                self._record_fail("T-02", "Empty signal_metrics list")
                self._record_fail("T-04", "Empty signal_metrics list")
            else:
                for ch_idx, entry in enumerate(sig):
                    sdr = ch_idx // 2
                    target_sdr = sdr if 0 <= sdr < self.num_sdrs else None
                    if not isinstance(entry, dict):
                        self._record_fail("T-02", f"ch[{ch_idx}] not object", sdr=target_sdr)
                        self._record_fail("T-04", f"ch[{ch_idx}] not object", sdr=target_sdr)
                        continue

                    ss = entry.get("signal_strength")
                    snr = entry.get("snr")
                    spec = entry.get("spectrum")

                    ch_ok = True
                    if ss is not None and not is_finite_number(ss):
                        self._record_fail("T-02", f"ch[{ch_idx}].signal_strength={ss}", sdr=target_sdr)
                        ch_ok = False
                    elif is_finite_number(ss) and (float(ss) < -160.0 or float(ss) > 60.0):
                        self._record_fail("T-02", f"ch[{ch_idx}].signal_strength={ss} dB", sdr=target_sdr)
                        ch_ok = False
                    if ch_ok:
                        self._record_pass("T-02", sdr=target_sdr)

                    snr_ok = True
                    if snr is not None and not is_finite_number(snr):
                        self._record_fail("T-04", f"ch[{ch_idx}].snr={snr}", sdr=target_sdr)
                        snr_ok = False
                    elif is_finite_number(snr) and abs(float(snr)) > 200.0:
                        self._record_fail("T-04", f"ch[{ch_idx}].snr={snr} out of [-200,200]", sdr=target_sdr)
                        snr_ok = False
                    if isinstance(spec, list) and any(
                        isinstance(v, float) and not math.isfinite(v) for v in spec
                    ):
                        self._record_fail("T-04", f"ch[{ch_idx}].spectrum non-finite", sdr=target_sdr)
                        snr_ok = False
                    if snr_ok:
                        self._record_pass("T-04", sdr=target_sdr)
        elif isinstance(sig, dict):
            if not any(is_finite_number(v) for v in sig.values()):
                self._record_fail("T-04", "No finite values in signal_metrics dict")
            else:
                self._record_pass("T-04")
            self._record_pass("T-02")
        else:
            self._record_fail("T-02", f"signal_metrics invalid type {type(sig).__name__}")
            self._record_fail("T-04", f"signal_metrics invalid type {type(sig).__name__}")

        # T-06: Ambiguity matrix shape & non-negative finite entries
        matrix = payload.get("ambiguity_matrix")
        if matrix is None:
            self._record_fail("T-06", "Missing ambiguity_matrix")
        elif not isinstance(matrix, list) or len(matrix) != EXPECTED_MATRIX_ROWS:
            rows_len = len(matrix) if isinstance(matrix, list) else -1
            self._record_fail("T-06", f"Rows={rows_len}, expected {EXPECTED_MATRIX_ROWS}")
        else:
            bad_row = None
            bad_cell = None
            for r_idx, row in enumerate(matrix):
                if not isinstance(row, list) or len(row) != EXPECTED_MATRIX_COLS:
                    bad_row = r_idx
                    break
                for c_idx, val in enumerate(row):
                    if not is_finite_number(val) or float(val) < 0.0:
                        bad_cell = (r_idx, c_idx, val)
                        break
                if bad_cell is not None:
                    break

            if bad_row is not None:
                cols_len = len(matrix[bad_row]) if isinstance(matrix[bad_row], list) else -1
                self._record_fail("T-06", f"Row {bad_row} cols={cols_len}, expected {EXPECTED_MATRIX_COLS}")
            elif bad_cell is not None:
                self._record_fail("T-06", f"Bad cell ({bad_cell[0]},{bad_cell[1]})={bad_cell[2]}")
            else:
                self._record_pass("T-06")

        # T-05, T-07, T-08, T-09, T-10 per SDR and globally
        grouped_targets = self._collect_targets_by_sdr(payload)
        self._update_sdr_flow_targets(grouped_targets)

        for sdr in range(self.num_sdrs):
            sdr_targets = grouped_targets[sdr]
            if not sdr_targets:
                self._record_no_target(sdr)
                continue

            for idx, t in enumerate(sdr_targets):
                r_bin = t.get("range_bin")
                d_bin = t.get("doppler_bin")
                d_hz = t.get("doppler_hz")
                t05_issues: List[str] = []
                if r_bin is not None and (not is_finite_number(r_bin) or int(r_bin) < 0):
                    t05_issues.append(f"t[{idx}].range_bin={r_bin}")
                if d_bin is not None and (not is_finite_number(d_bin) or int(d_bin) < 0):
                    t05_issues.append(f"t[{idx}].doppler_bin={d_bin}")
                if d_hz is not None and (not is_finite_number(d_hz) or abs(float(d_hz)) > 5_000_000.0):
                    t05_issues.append(f"t[{idx}].doppler_hz={d_hz}")
                if t05_issues:
                    self._record_fail("T-05", ", ".join(t05_issues), sdr=sdr)
                else:
                    self._record_pass("T-05", sdr=sdr)

                t07_issues: List[str] = []
                for r_key in ("bistatic_range_m", "range_m"):
                    if r_key in t and t[r_key] is not None:
                        val = t[r_key]
                        if not is_finite_number(val) or float(val) < 0.0 or float(val) > MAX_REASONABLE_BISTATIC_RANGE_M:
                            t07_issues.append(f"t[{idx}].{r_key}={val}")
                for v_key in ("velocity", "radial_velocity_mps", "ukf_speed_mps"):
                    if v_key in t and t[v_key] is not None:
                        val = t[v_key]
                        if not is_finite_number(val) or abs(float(val)) > MAX_REASONABLE_ABS_SPEED_MPS:
                            t07_issues.append(f"t[{idx}].{v_key}={val}")
                if t07_issues:
                    self._record_fail("T-07", ", ".join(t07_issues), sdr=sdr)
                else:
                    self._record_pass("T-07", sdr=sdr)

                conf = t.get("confidence")
                t08_issues: List[str] = []
                if conf is not None and (not is_finite_number(conf) or float(conf) < 0.0):
                    t08_issues.append(f"t[{idx}].confidence={conf}")
                if t08_issues:
                    self._record_fail("T-08", ", ".join(t08_issues), sdr=sdr)
                else:
                    self._record_pass("T-08", sdr=sdr)

                t09_issues: List[str] = []
                az = t.get("azimuth")
                if az is not None and (not is_finite_number(az) or float(az) < 0.0 or float(az) >= 360.0):
                    t09_issues.append(f"t[{idx}].azimuth={az}")
                el = t.get("elevation")
                if el is not None and (not is_finite_number(el) or float(el) < -90.0 or float(el) > 90.0):
                    t09_issues.append(f"t[{idx}].elevation={el}")
                if t09_issues:
                    self._record_fail("T-09", ", ".join(t09_issues), sdr=sdr)
                else:
                    self._record_pass("T-09", sdr=sdr)

                t10_issues: List[str] = []
                for c_key, lo, hi in (
                    ("latitude", -90.0, 90.0),
                    ("longitude", -180.0, 180.0),
                    ("altitude", MIN_ALTITUDE_M, MAX_ALTITUDE_M),
                ):
                    if c_key in t and t[c_key] is not None:
                        c_val = t[c_key]
                        if not is_finite_number(c_val) or float(c_val) < lo or float(c_val) > hi:
                            t10_issues.append(f"t[{idx}].{c_key}={c_val}")
                res = t.get("ellipse_residual_m")
                if res is not None and (
                    not is_finite_number(res) or float(res) < 0.0 or float(res) > MAX_REASONABLE_RESIDUAL_M
                ):
                    t10_issues.append(f"t[{idx}].ellipse_residual_m={res}")
                if t10_issues:
                    self._record_fail("T-10", ", ".join(t10_issues), sdr=sdr)
                else:
                    self._record_pass("T-10", sdr=sdr)

        est_az = payload.get("estimated_azimuth")
        if est_az is not None and (not is_finite_number(est_az) or float(est_az) < 0.0 or float(est_az) >= 360.0):
            self._record_fail("T-09", f"estimated_azimuth={est_az}")

    def ingest_log_line(self, line: str) -> None:
        if "sr_eff" in line or "sample_rate" in line:
            m = re.search(r"sr_eff=([+-]?\d+(?:\.\d+)?)", line)
            if m and float(m.group(1)) <= 0.0:
                self._record_fail("T-01", f"Log sr_eff={m.group(1)}")

    def _format_flow_table(self) -> str:
        header = "\n--- PER-SDR DATA FLOW SNAPSHOT (CURRENT FRAME / LATEST VALUES) ---"
        col_headers = (
            f"{'SDR':<6} {'Chs':<4} {'Sig(dB)':<9} {'SNR(dB)':<9} {'FrmTgt':<7} "
            f"{'TotTgt':<7} {'R/DBin':<10} {'Dop(Hz)':<10} {'Bist(m)':<11} "
            f"{'Vel(m/s)':<10} {'Res(m)':<10} {'PosOK':<6}"
        )
        sep = "-" * len(col_headers)
        lines = [header, col_headers, sep]
        for sdr in range(self.num_sdrs):
            snap = self.sdr_flow[sdr]
            bins_str = (
                f"{snap.last_r_bin}/{snap.last_d_bin}"
                if (snap.last_r_bin is not None and snap.last_d_bin is not None)
                else "-"
            )
            pos_str = "-" if snap.last_pos_valid is None else ("1" if snap.last_pos_valid else "0")
            lines.append(
                f"SDR {sdr:<2} {snap.channels_seen:<4} "
                f"{fmt_num(snap.last_sig_db, '.1f'):<9} "
                f"{fmt_num(snap.last_snr_db, '.1f'):<9} "
                f"{snap.frame_target_count:<7} "
                f"{snap.total_targets_seen:<7} "
                f"{bins_str:<10} "
                f"{fmt_num(snap.last_dop_hz, '.1f'):<10} "
                f"{fmt_num(snap.last_bist_m, '.0f'):<11} "
                f"{fmt_num(snap.last_vel_mps, '.1f'):<10} "
                f"{fmt_num(snap.last_res_m, '.0f'):<10} "
                f"{pos_str:<6}"
            )
        lines.append(sep)
        return "\n".join(lines)

    def _format_checks_table(self, title: str, checks: Dict[str, CheckStat]) -> str:
        header = f"\n--- {title} ---"
        col_headers = (
            f"{'ID':<5} {'Check':<28} {'Stage':<30} {'Status':<7} "
            f"{'Pass':<6} {'Fail':<6} {'NoTgt':<6} {'Last Anomaly'}"
        )
        sep = "-" * len(col_headers)
        lines = [header, col_headers, sep]
        for cid, _, _, _ in CHECK_META:
            chk = checks[cid]
            lines.append(
                f"{chk.check_id:<5} {chk.name:<28} {chk.stage:<30} {chk.status:<7} "
                f"{chk.pass_count:<6} {chk.fail_count:<6} {chk.no_target_frames:<6} {chk.last_issue}"
            )
        lines.append(sep)
        return "\n".join(lines)

    def render_report(self, host: str, port: int) -> str:
        banner = (
            f"\n=== Live SDR Stream Validation ({host}:{port}) | "
            f"Frames: {self.frames_received} | JSON Parse Errs: {self.json_parse_errors} ==="
        )
        sections = [
            banner,
            self._format_flow_table(),
            self._format_checks_table("GLOBAL SUMMARY (T-01 .. T-10)", self.global_checks),
        ]
        for sdr in range(self.num_sdrs):
            sections.append(
                self._format_checks_table(f"PER-SDR REPORT: SDR {sdr} (T-01 .. T-10)", self.per_sdr_checks[sdr])
            )
        return "\n".join(sections)


def extract_json_chunks(buffer: str) -> Tuple[List[str], str]:
    chunks: List[str] = []
    depth = 0
    start_idx: Optional[int] = None
    in_string = False
    escape = False

    for i, ch in enumerate(buffer):
        if in_string:
            if escape:
                escape = False
            elif ch == "\\":
                escape = True
            elif ch == '"':
                in_string = False
            continue

        if ch == '"':
            in_string = True
        elif ch == "{":
            if depth == 0:
                start_idx = i
            depth += 1
        elif ch == "}":
            if depth > 0:
                depth -= 1
                if depth == 0 and start_idx is not None:
                    chunks.append(buffer[start_idx : i + 1])
                    start_idx = None

    if depth == 0:
        remainder = "" if start_idx is None else buffer[start_idx:]
    else:
        remainder = buffer[start_idx:] if start_idx is not None else buffer
    return chunks, remainder


def run_live_validator(
    host: str,
    port: int,
    interval: float,
    reconnect_delay: float,
    log_file: Optional[str] = None,
) -> None:
    validator = StreamValidator(num_sdrs=NUM_SDRS)
    last_print = 0.0

    if log_file:
        try:
            with open(log_file, "r", encoding="utf-8", errors="replace") as lf:
                for line in lf:
                    validator.ingest_log_line(line)
        except OSError as exc:
            validator.record_json_error(f"Log file read error: {exc}")

    while True:
        try:
            with socket.create_connection((host, port), timeout=5.0) as sock:
                sock.settimeout(0.5)
                buffer = ""
                while True:
                    now = time.time()
                    if now - last_print >= interval:
                        print(validator.render_report(host, port), flush=True)
                        last_print = now

                    try:
                        data = sock.recv(65536)
                    except socket.timeout:
                        continue

                    if not data:
                        validator.record_json_error("Socket closed by peer")
                        break

                    buffer += data.decode("utf-8", errors="replace")
                    json_chunks, buffer = extract_json_chunks(buffer)
                    for raw_obj in json_chunks:
                        try:
                            parsed = json.loads(raw_obj)
                        except json.JSONDecodeError as exc:
                            validator.record_json_error(f"JSONDecodeError: {exc.msg}")
                            continue
                        validator.validate_payload(parsed)

        except KeyboardInterrupt:
            print(validator.render_report(host, port), flush=True)
            print("Stopped by user.", flush=True)
            return
        except OSError as exc:
            validator.record_json_error(f"Socket error: {exc}")
            if time.time() - last_print >= interval:
                print(validator.render_report(host, port), flush=True)
                last_print = time.time()
            time.sleep(reconnect_delay)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Validate live SDR JSON socket output and display data flow + T-01..T-10 tables."
    )
    parser.add_argument("--host", default=DEFAULT_HOST, help=f"Socket host (default: {DEFAULT_HOST})")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"Socket port (default: {DEFAULT_PORT})")
    parser.add_argument(
        "--interval",
        type=float,
        default=DEFAULT_REPORT_INTERVAL_SEC,
        help=f"Report refresh interval in seconds (default: {DEFAULT_REPORT_INTERVAL_SEC})",
    )
    parser.add_argument(
        "--reconnect-delay",
        type=float,
        default=1.0,
        help="Reconnect delay in seconds after socket error (default: 1.0)",
    )
    parser.add_argument(
        "--log-file",
        default=None,
        help="Optional log file path for supplementary C debug line checks",
    )
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    run_live_validator(args.host, args.port, args.interval, args.reconnect_delay, args.log_file)
    sys.exit(0)