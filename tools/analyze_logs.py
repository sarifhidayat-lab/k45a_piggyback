#!/usr/bin/env python3
"""
analyze_logs.py - analyze the microSD CSV ride log produced by the
ATmega2560 piggyback ECU firmware.

Required CSV columns:
  ms,mode,rpm,tps,o2_v,ect_v,vbatt,fuel_pct,spark_deg,qs_active
Optional extended columns (logged by current firmware):
  inj_in_us,inj_out_us,fault

Analysis:
  * Ride session detection (power cycles / > 5 s gaps) & corrupt-row filtering.
  * dRPM/dt (acceleration slope) excluding quickshifter cut events
    (qs_active == 1) and logging gaps (> 500 ms).
  * Per-mode summary + per-mode x RPM-bin breakdown aligned with rpm_map.csv
    breakpoints (2000..11000 RPM) so lean/rich cells map directly to rows in
    rpm_map.csv.
  * Electrical & engine health diagnostics: battery voltage, ECT faults,
    quickshifter cuts, and injector pulse stretch / duty cycle.
"""

import argparse
import sys

import numpy as np
import pandas as pd

REQUIRED_COLUMNS = [
    "ms", "mode", "rpm", "tps", "o2_v", "ect_v",
    "vbatt", "fuel_pct", "spark_deg", "qs_active",
]

OPTIONAL_NUMERIC_COLUMNS = ["inj_in_us", "inj_out_us", "fault"]

NUMERIC_COLUMNS = [
    "ms", "rpm", "tps", "o2_v", "ect_v",
    "vbatt", "fuel_pct", "spark_deg", "qs_active",
]

LEAN_VOLTAGE = 0.75        # o2_v below this at high throttle = lean risk
O2_LEAN_V = 0.45           # narrowband lean threshold
O2_RICH_V = 0.60           # narrowband rich threshold
HIGH_TPS = 70.0            # TPS at or above this is "high throttle"
DECEL_SLOPE_RPS = -200.0   # slope below this (RPM/s) counts as deceleration
MAX_DT_MS = 500.0          # ignore slope across logging gaps / power cycles
SESSION_GAP_MS = 5000.0    # gap > 5 s or ms reset starts a new ride session
LOW_VBATT_V = 11.0         # low battery warning threshold
HIGH_DUTY_PCT = 85.0       # injector duty cycle warning threshold
MAX_LEAN_BONUS_PCT = 8     # cap per-mode lean enrichment recommendation
MAX_FUEL_PCT = 35          # matches firmware FUEL_MAX_PCT hard safety clamp

DEFAULT_MODE_FUEL = {"ECO": 0, "STR": 6, "SPT": 10, "RCE": 13}

RPM_BIN_EDGES = [0, 2000, 4000, 6000, 8000, 10000, 11500, 12000, 100000]
RPM_BIN_LABELS = [
    "<=2000", "2001-4000", "4001-6000", "6001-8000",
    "8001-10000", "10001-11500", "11501-12000", ">12000",
]


def load_csv(path):
    """Read the CSV, coerce numeric columns, and drop truncated/corrupt rows.

    Returns (df, dropped_count).
    """
    df = pd.read_csv(path, on_bad_lines="skip")
    missing = [c for c in REQUIRED_COLUMNS if c not in df.columns]
    if missing:
        raise ValueError("Missing required column(s): %s" % ", ".join(missing))

    raw_len = len(df)
    for col in NUMERIC_COLUMNS:
        df[col] = pd.to_numeric(df[col], errors="coerce")
    for col in OPTIONAL_NUMERIC_COLUMNS:
        if col in df.columns:
            df[col] = pd.to_numeric(df[col], errors="coerce")

    df = df.dropna(subset=REQUIRED_COLUMNS).reset_index(drop=True)
    dropped = raw_len - len(df)
    return df, dropped


def detect_sessions(df):
    """Assign a 1-based 'session' ID whenever ms resets or jumps > SESSION_GAP_MS."""
    df = df.copy()
    if len(df) == 0:
        df["session"] = pd.Series(dtype=int)
        return df
    ms = df["ms"].values.astype(np.float64)
    dt = np.diff(ms, prepend=ms[0])
    new_session = (dt < 0) | (dt > SESSION_GAP_MS)
    new_session[0] = False
    df["session"] = np.cumsum(new_session) + 1
    return df


def compute_accel(df):
    """Add an 'accel' column (dRPM/dt in RPM/s) and 'dt_ms' to df.

    Pairs where either row has qs_active == 1, dt <= 0, or dt > MAX_DT_MS
    are excluded.
    """
    df = df.copy()
    n = len(df)
    accel = np.full(n, np.nan)
    dt_col = np.full(n, np.nan)
    if n < 2:
        df["dt_ms"] = dt_col
        df["accel"] = accel
        return df

    ms = df["ms"].values.astype(np.float64)
    rpm = df["rpm"].values.astype(np.float64)
    qs = df["qs_active"].values

    dt = ms[1:] - ms[:-1]
    rpm_diff = rpm[1:] - rpm[:-1]
    both_valid = (qs[:-1] != 1) & (qs[1:] != 1) & (dt > 0) & (dt <= MAX_DT_MS)

    dt_col[1:] = np.where((dt > 0) & (dt <= SESSION_GAP_MS), dt, np.nan)
    with np.errstate(divide="ignore", invalid="ignore"):
        slope = np.where(both_valid, rpm_diff / (dt / 1000.0), np.nan)

    accel[1:] = np.where(np.isfinite(slope), slope, np.nan)
    df["dt_ms"] = dt_col
    df["accel"] = accel
    return df


def find_lean_risks(df):
    """Return a boolean mask of high-throttle lean risk cells."""
    return (df["tps"] >= HIGH_TPS) & (df["o2_v"] < LEAN_VOLTAGE)


def count_events(mask):
    """Count distinct contiguous True runs in a boolean mask."""
    arr = np.asarray(mask, dtype=bool)
    if arr.size == 0:
        return 0
    starts = arr & np.concatenate(([True], ~arr[:-1]))
    return int(starts.sum())


def compute_injector_metrics(df):
    """Compute injector stretch (%) and 4-stroke duty cycle (%) when available."""
    has_inj = ("inj_in_us" in df.columns) and ("inj_out_us" in df.columns)
    if not has_inj:
        return df
    df = df.copy()
    inj_in = df["inj_in_us"].values.astype(np.float64)
    inj_out = df["inj_out_us"].values.astype(np.float64)
    rpm = df["rpm"].values.astype(np.float64)

    with np.errstate(divide="ignore", invalid="ignore"):
        stretch = np.where(inj_in > 0, (inj_out - inj_in) * 100.0 / inj_in, np.nan)
        # 4-stroke single cylinder: 1 injection per 2 revolutions = 120,000,000 / RPM us
        cycle_us = np.where(rpm > 0, 120000000.0 / rpm, np.nan)
        duty = np.where(cycle_us > 0, inj_out * 100.0 / cycle_us, np.nan)

    df["inj_stretch_pct"] = np.where(np.isfinite(stretch), stretch, np.nan)
    df["inj_duty_pct"] = np.where(np.isfinite(duty), duty, np.nan)
    return df


def summarize(df):
    """Return per-mode summary table with recommended fuelPct."""
    lines = []
    lines.append("%-6s %6s %7s %7s %10s %13s %11s %11s %12s" % (
        "mode", "rows", "dur(s)", "maxRPM", "base fuel%",
        "O2 L/S/R(%)", "lean evts", "decel", "rec fuel%"))
    lines.append("-" * 92)

    for mode in df["mode"].unique():
        sub = df[df["mode"] == mode]
        base = DEFAULT_MODE_FUEL.get(mode)
        if base is None:
            valid_fuel = sub["fuel_pct"].dropna()
            base = float(np.median(valid_fuel)) if len(valid_fuel) else 0.0

        dur_s = float(np.nansum(sub["dt_ms"].values)) / 1000.0 if "dt_ms" in sub else 0.0
        max_rpm = int(sub["rpm"].max()) if len(sub) else 0

        n = max(len(sub), 1)
        pct_l = 100.0 * float((sub["o2_v"] < O2_LEAN_V).sum()) / n
        pct_r = 100.0 * float((sub["o2_v"] > O2_RICH_V).sum()) / n
        pct_s = max(0.0, 100.0 - pct_l - pct_r)
        o2_dist = "%2.0f/%2.0f/%2.0f" % (pct_l, pct_s, pct_r)

        lean_events = count_events(find_lean_risks(sub))
        lean_bonus = min(lean_events, MAX_LEAN_BONUS_PCT)
        decel_count = int((sub["accel"] < DECEL_SLOPE_RPS).sum())
        rec = int(round(base + 2 + lean_bonus + (1 if decel_count > 0 else 0)))
        rec = max(0, min(MAX_FUEL_PCT, rec))

        lines.append("%-6s %6d %7.1f %7d %10d %13s %11d %11d %12d" % (
            mode, len(sub), dur_s, max_rpm, round(base),
            o2_dist, lean_events, decel_count, rec))
    return "\n".join(lines)


def summarize_rpm_bins(df):
    """Return per-mode x RPM-bin breakdown aligned with rpm_map.csv."""
    has_inj = "inj_stretch_pct" in df.columns
    lines = []
    if has_inj:
        header = "%-6s %-11s %5s %6s %6s %5s %6s %6s %8s %7s" % (
            "mode", "rpm_bin", "rows", "avgTPS", "avgO2", "lean",
            "fuel%", "spk°", "stretch%", "maxDuty")
    else:
        header = "%-6s %-11s %5s %6s %6s %5s %6s %6s" % (
            "mode", "rpm_bin", "rows", "avgTPS", "avgO2", "lean",
            "fuel%", "spk°")
    lines.append(header)
    lines.append("-" * len(header))

    binned = pd.cut(df["rpm"], bins=RPM_BIN_EDGES, labels=RPM_BIN_LABELS, include_lowest=True)
    work = df.copy()
    work["rpm_bin"] = binned

    for mode in work["mode"].unique():
        sub_m = work[work["mode"] == mode]
        for label in RPM_BIN_LABELS:
            sub = sub_m[sub_m["rpm_bin"] == label]
            if len(sub) == 0:
                continue
            avg_tps = float(sub["tps"].mean())
            avg_o2 = float(sub["o2_v"].mean())
            lean_cnt = int(find_lean_risks(sub).sum())
            avg_fuel = float(sub["fuel_pct"].mean())
            avg_spk = float(sub["spark_deg"].mean())
            if has_inj:
                st = sub["inj_stretch_pct"].dropna()
                du = sub["inj_duty_pct"].dropna()
                st_str = ("%+7.1f%%" % float(st.mean())) if len(st) else "     n/a"
                du_str = ("%6.1f%%" % float(du.max())) if len(du) else "    n/a"
                lines.append("%-6s %-11s %5d %5.0f%% %5.2fV %5d %+5.1f%% %+5.1f° %8s %7s" % (
                    mode, label, len(sub), avg_tps, avg_o2, lean_cnt,
                    avg_fuel, avg_spk, st_str, du_str))
            else:
                lines.append("%-6s %-11s %5d %5.0f%% %5.2fV %5d %+5.1f%% %+5.1f°" % (
                    mode, label, len(sub), avg_tps, avg_o2, lean_cnt,
                    avg_fuel, avg_spk))
    return "\n".join(lines)


def format_diagnostics(df):
    """Format electrical, sensor, quickshifter, and injector diagnostics."""
    lines = ["Diagnostics & Health"]
    if len(df) == 0:
        lines.append("  (no valid rows)")
        return "\n".join(lines)

    vb_min = float(df["vbatt"].min())
    vb_avg = float(df["vbatt"].mean())
    vb_max = float(df["vbatt"].max())
    low_vb_rows = int((df["vbatt"] < LOW_VBATT_V).sum())
    lines.append("  Battery (V): min=%.1f  avg=%.1f  max=%.1f  (low <%.1fV rows: %d)" % (
        vb_min, vb_avg, vb_max, LOW_VBATT_V, low_vb_rows))

    ect_min = float(df["ect_v"].min())
    ect_max = float(df["ect_v"].max())
    ect_fault_rows = int(((df["ect_v"] <= 0.05) | (df["ect_v"] >= 4.95)).sum())
    if "fault" in df.columns:
        fault_vals = df["fault"].fillna(0).astype(int)
        ect_fault_rows = max(ect_fault_rows, int(((fault_vals & 1) != 0).sum()))
    lines.append("  ECT (V):     min=%.2f  max=%.2f  (open/short fault rows: %d)" % (
        ect_min, ect_max, ect_fault_rows))

    qs_rows = int((df["qs_active"] == 1).sum())
    qs_events = count_events(df["qs_active"] == 1)
    lines.append("  Quickshifter: %d shift event(s) (%d logged rows excluded from accel)" % (
        qs_events, qs_rows))

    if "inj_duty_pct" in df.columns:
        valid_duty = df["inj_duty_pct"].dropna()
        valid_in = df["inj_in_us"].dropna()
        valid_out = df["inj_out_us"].dropna()
        if len(valid_duty):
            max_duty = float(valid_duty.max())
            high_duty_rows = int((valid_duty > HIGH_DUTY_PCT).sum())
            short_pulses = int((valid_out < valid_in).sum())
            lines.append("  Injector:    peak duty=%.1f%% (rows >%.0f%%: %d), out<in anomalies: %d" % (
                max_duty, HIGH_DUTY_PCT, high_duty_rows, short_pulses))
    return "\n".join(lines)


def build_report(df, dropped=0, mode_filter=None):
    """Build the full text analysis report."""
    df = detect_sessions(df)
    if mode_filter:
        df = df[df["mode"].str.upper() == mode_filter.upper()].reset_index(drop=True)

    df = compute_accel(df)
    df = compute_injector_metrics(df)
    df["lean"] = find_lean_risks(df)

    sessions = int(df["session"].nunique()) if len(df) else 0
    total_dur_s = float(np.nansum(df["dt_ms"].values)) / 1000.0 if len(df) else 0.0
    lean_df = df[df["lean"]]

    sections = []
    hdr = [
        "Ride log summary",
        "  valid rows: %d (dropped corrupt/truncated: %d)" % (len(df), dropped),
        "  sessions: %d  |  total logged duration: %.1f s" % (sessions, total_dur_s),
        "  lean risk spots (TPS>=%g%% and o2_v<%g V): %d rows (%d events)" % (
            HIGH_TPS, LEAN_VOLTAGE, len(lean_df), count_events(df["lean"])),
    ]
    if mode_filter:
        hdr.append("  mode filter: %s" % mode_filter.upper())
    sections.append("\n".join(hdr))

    if len(df):
        sections.append("Per-mode summary\n" + summarize(df))
        sections.append("Per-mode x RPM-bin breakdown (matches rpm_map.csv)\n" + summarize_rpm_bins(df))
        sections.append(format_diagnostics(df))

    if len(lean_df):
        lean_lines = ["Lean risk cells (TPS>=%g%% and o2_v<%g V):" % (HIGH_TPS, LEAN_VOLTAGE)]
        for idx, row in lean_df.head(25).iterrows():
            lean_lines.append("  row %d: mode=%s rpm=%.0f tps=%.0f%% o2_v=%.2fV fuel=%+.0f%%" % (
                idx, row["mode"], row["rpm"], row["tps"], row["o2_v"], row["fuel_pct"]))
        if len(lean_df) > 25:
            lean_lines.append("  ... (%d more lean rows omitted)" % (len(lean_df) - 25))
        sections.append("\n".join(lean_lines))

    return "\n\n".join(sections)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Analyze ATmega2560 piggyback ECU CSV ride logs.")
    parser.add_argument("csv", help="path to the CSV ride log")
    parser.add_argument("--mode", default=None,
                        help="optional ride mode filter (ECO, STR, SPT, RCE)")
    parser.add_argument("--out", default=None,
                        help="optional path to write the full report")
    args = parser.parse_args(argv)

    try:
        df, dropped = load_csv(args.csv)
    except Exception as e:
        print("Error: %s" % e, file=sys.stderr)
        return 1

    text = build_report(df, dropped=dropped, mode_filter=args.mode)
    print(text)

    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(text + "\n")
        print("\nReport written to %s" % args.out)

    return 0


if __name__ == "__main__":
    sys.exit(main())
