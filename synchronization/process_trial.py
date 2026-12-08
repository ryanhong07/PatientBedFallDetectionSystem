#!/usr/bin/env python3
"""Universal per-trial post-processing runner.

Given a single trial recording folder:
    recordings/<YYYYMMDD_HHMMSS>/
      ├── radar/   (*_trial.npz, *_trial_meta.json)
      ├── mat/     (bed_recording_*.csv, bed_recording_*_imu.csv)
      ├── force/   (ee_pose_*.csv, gsv_six_axis_*.csv, *_processed_*.csv)
      └── dummy/   (*.csv, *.xls)

automatically discovers all available sensor modalities, runs every applicable
synchronization script, and writes all processed files & PNG plots into:
    synchronization/<YYYYMMDD_HHMMSS>/

Usage:
    # Auto-select the latest per-trial folder in recordings/
    python synchronization/process_trial.py

    # Process a specific trial folder
    python synchronization/process_trial.py recordings/20261127_161556

    # Also generate the --no-delay-comp plot alongside the normal 3-sensor plot
    python synchronization/process_trial.py recordings/20261127_161556 --also-no-delay --no-show
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
RECORDINGS_ROOT = PROJECT_ROOT / "recordings"
SYNC_ROOT = PROJECT_ROOT / "synchronization"

LEGACY_DIRS = {
    "radar_recordings",
    "mat_recordings",
    "force_recordings",
    "dummy_recording",
}
TRIAL_DIR_RE = re.compile(r"^(?:Trial(\d+)_)?(\d{8}_\d{6})$", re.IGNORECASE)


def _trial_sort_key(d: Path) -> tuple[int, str, float]:
    m = TRIAL_DIR_RE.match(d.name)
    if m:
        return (1, m.group(2), d.stat().st_mtime)
    return (0, d.name, d.stat().st_mtime)


def find_latest_trial_dir(recordings_root: Path = RECORDINGS_ROOT) -> Path:
    """Return the most recent per-trial folder under recordings/."""
    if not recordings_root.exists():
        raise FileNotFoundError(f"Recordings root not found: {recordings_root}")
    candidates = sorted(
        (
            d for d in recordings_root.iterdir()
            if d.is_dir() and d.name not in LEGACY_DIRS and (
                TRIAL_DIR_RE.match(d.name)
                or any((d / sub).is_dir() for sub in ("radar", "mat", "force", "dummy"))
            )
        ),
        key=_trial_sort_key,
    )
    if not candidates:
        raise FileNotFoundError(
            f"No per-trial folders (e.g. recordings/Trial1_20261208_132854/) found in {recordings_root}"
        )
    return candidates[-1]


def has_files(directory: Path, patterns: tuple[str, ...]) -> bool:
    if not directory.is_dir():
        return False
    for pat in patterns:
        if any(directory.glob(pat)):
            return True
    return False


def run_step(label: str, cmd: list[str]) -> None:
    print("=" * 72)
    print(f"[process_trial] {label}")
    print("  CMD:", " ".join(cmd))
    print("-" * 72)
    res = subprocess.run(cmd, cwd=str(PROJECT_ROOT))
    if res.returncode != 0:
        raise RuntimeError(f"Step '{label}' failed with exit code {res.returncode}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Universal post-processing runner for a per-trial recording folder."
    )
    parser.add_argument(
        "trial_dir",
        nargs="?",
        type=Path,
        default=None,
        help="Path to trial folder (default: latest recordings/<YYYYMMDD_HHMMSS>/)",
    )
    parser.add_argument(
        "-o", "--outdir",
        type=Path,
        default=None,
        help="Output folder (default: synchronization/<trial_id>/)",
    )
    parser.add_argument("--offset", type=float, default=None, help="Optional manual Radar<->Dummy offset [s]")
    parser.add_argument("--time-ref", choices=["dummy", "radar"], default="dummy", help="Plot reference clock (default: dummy)")
    parser.add_argument("--no-delay-comp", action="store_true", help="Run 3-sensor sync with --no-delay-comp only")
    parser.add_argument("--also-no-delay", action="store_true", help="Also generate *_sync_no_delay.png for 3-sensor sync")
    parser.add_argument("--rate-hz", type=float, default=50.0, help="2-sensor EE/Force synced rate [Hz] (default: 50)")
    parser.add_argument("--cutoff-hz", type=float, default=2.5, help="2-sensor Force low-pass cutoff [Hz] (default: 2.5)")
    parser.add_argument("--lag", type=float, default=0.0, help="2-sensor EE/Force lag [s] (default: 0.0)")
    parser.add_argument("--no-show", action="store_true", help="Save plots without opening GUI windows")
    args = parser.parse_args()

    if args.trial_dir is None:
        trial_dir = find_latest_trial_dir()
    else:
        trial_dir = args.trial_dir if args.trial_dir.is_absolute() else (PROJECT_ROOT / args.trial_dir)
    if not trial_dir.is_dir():
        raise FileNotFoundError(f"Trial directory not found: {trial_dir}")

    out_dir = args.outdir
    if out_dir is None:
        out_dir = SYNC_ROOT / trial_dir.name
    elif not out_dir.is_absolute():
        out_dir = PROJECT_ROOT / out_dir
    out_dir.mkdir(parents=True, exist_ok=True)

    radar_dir = (trial_dir / "radar") if (trial_dir / "radar").is_dir() else trial_dir
    dummy_dir = (trial_dir / "dummy") if (trial_dir / "dummy").is_dir() else trial_dir
    mat_dir = (trial_dir / "mat") if (trial_dir / "mat").is_dir() else trial_dir
    force_dir = (trial_dir / "force") if (trial_dir / "force").is_dir() else trial_dir

    has_radar = has_files(radar_dir, ("*.npz",))
    has_dummy = has_files(dummy_dir, ("*.csv", "*.xls", "*.xlsx"))
    has_mat = has_files(mat_dir, ("bed_recording_*.csv",))
    has_ee_proc = has_files(force_dir, ("ee_pose*processed*.csv",))
    has_gsv_proc = has_files(force_dir, ("gsv_six_axis*processed*.csv",))

    print("=" * 72)
    print(f"Trial Folder : {trial_dir}")
    print(f"Output Folder: {out_dir}")
    print(
        f"Detected     : radar={has_radar}, mat={has_mat}, dummy={has_dummy}, "
        f"ee_pose={has_ee_proc}, gsv_force={has_gsv_proc}"
    )
    print("=" * 72)

    ran_any = False

    # 1. 3-sensor sync (Radar + Dummy + optional Pressure Mat)
    if has_radar and has_dummy:
        cmd_3 = [
            sys.executable,
            str(SYNC_ROOT / "sync_dummy_radar.py"),
            "--trial-dir", str(trial_dir),
            "--outdir", str(out_dir),
            "--time-ref", args.time_ref,
        ]
        if args.offset is not None:
            cmd_3 += ["--offset", str(args.offset)]
        if args.no_delay_comp:
            cmd_3.append("--no-delay-comp")
        if args.no_show:
            cmd_3.append("--no-show")
        run_step("3-Sensor Sync (Radar + Dummy + Pressure Mat)", cmd_3)
        ran_any = True

        if args.also_no_delay and not args.no_delay_comp:
            cmd_3_nodelay = [
                sys.executable,
                str(SYNC_ROOT / "sync_dummy_radar.py"),
                "--trial-dir", str(trial_dir),
                "--outdir", str(out_dir),
                "--time-ref", args.time_ref,
                "--no-delay-comp",
            ]
            if args.no_show:
                cmd_3_nodelay.append("--no-show")
            run_step("3-Sensor Sync (No Delay Plot)", cmd_3_nodelay)
    else:
        print("[process_trial] Skipping 3-sensor sync (requires both radar .npz and dummy .csv/.xls).")

    # 2. 2-sensor sync (UR10e EE Pose + 6-Axis GSV Force)
    if has_ee_proc and has_gsv_proc:
        cmd_2 = [
            sys.executable,
            str(SYNC_ROOT / "sync_ee_force.py"),
            "--trial-dir", str(trial_dir),
            "--output-dir", str(out_dir),
            "--rate-hz", str(args.rate_hz),
            "--cutoff-hz", str(args.cutoff_hz),
            "--lag", str(args.lag),
        ]
        if args.no_show:
            cmd_2.append("--no-show")
        run_step("2-Sensor Sync (UR10e EE Pose + 6-Axis Force)", cmd_2)
        ran_any = True
    else:
        print("[process_trial] Skipping 2-sensor sync (requires processed EE pose & GSV force CSVs).")

    if not ran_any:
        raise RuntimeError(f"No supported sensor pairs found in {trial_dir}")

    print("=" * 72)
    print(f"[process_trial] Done! All outputs saved in: {out_dir}")
    for f in sorted(out_dir.iterdir()):
        if f.is_file():
            print(f"  - {f.name}")
    print("=" * 72)


if __name__ == "__main__":
    main()
