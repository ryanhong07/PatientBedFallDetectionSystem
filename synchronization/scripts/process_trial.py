#!/usr/bin/env python3
"""Universal per-trial post-processing runner.

Given a single trial recording folder:
    recordings/Trial1_20261208_132854/
      ├── radar/   (*_trial.npz, *_trial_meta.json)
      ├── mat/     (bed_recording_*.csv, bed_recording_*_imu.csv)
      ├── force/   (ee_pose_*.csv, gsv_six_axis_*.csv, *_processed_*.csv)
      └── dummy/   (*.csv, *.xls)

automatically discovers all available sensor modalities, runs every applicable
synchronization script, and writes all processed files & PNG plots into:
    synchronization/<trial_folder_name>/

Usage:
    # Interactive prompt: choose trial number(s), 'all', 'latest', or 'none'
    python synchronization/scripts/process_trial.py

    # Process a specific trial folder directly
    python synchronization/scripts/process_trial.py recordings/Trial1_20261208_132854

    # Process all trials or just the latest non-interactively
    python synchronization/scripts/process_trial.py --all --no-show
    python synchronization/scripts/process_trial.py --latest --no-show
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path

SYNC_SCRIPTS_DIR = Path(__file__).resolve().parent
SYNC_ROOT = SYNC_SCRIPTS_DIR.parent
PROJECT_ROOT = SYNC_ROOT.parent
RECORDINGS_ROOT = PROJECT_ROOT / "recordings"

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


def list_trial_dirs(recordings_root: Path = RECORDINGS_ROOT) -> list[Path]:
    """Return all per-trial folders under recordings/, sorted chronologically."""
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
    return candidates


def has_files(directory: Path, patterns: tuple[str, ...]) -> bool:
    if not directory.is_dir():
        return False
    for pat in patterns:
        if any(directory.glob(pat)):
            return True
    return False


def detect_modalities(trial_dir: Path) -> dict[str, bool]:
    radar_dir = (trial_dir / "radar") if (trial_dir / "radar").is_dir() else trial_dir
    dummy_dir = (trial_dir / "dummy") if (trial_dir / "dummy").is_dir() else trial_dir
    mat_dir = (trial_dir / "mat") if (trial_dir / "mat").is_dir() else trial_dir
    force_dir = (trial_dir / "force") if (trial_dir / "force").is_dir() else trial_dir
    return {
        "radar": has_files(radar_dir, ("*.npz",)),
        "mat": has_files(mat_dir, ("bed_recording_*.csv",)),
        "dummy": has_files(dummy_dir, ("*.csv", "*.xls", "*.xlsx")),
        "ee_pose": has_files(force_dir, ("ee_pose*processed*.csv",)),
        "gsv_force": has_files(force_dir, ("gsv_six_axis*processed*.csv",)),
    }


def _trial_display_num(d: Path, fallback_idx: int) -> int:
    m = TRIAL_DIR_RE.match(d.name)
    if m and m.group(1):
        return int(m.group(1))
    return fallback_idx


def prompt_user_for_trials(trials: list[Path]) -> list[Path]:
    """Interactively prompt the user to select trial number(s), 'all', 'latest', or 'none'."""
    print("=" * 72)
    print("Available trials in recordings/:")
    num_to_dir: dict[int, Path] = {}
    for idx, d in enumerate(trials, start=1):
        num = _trial_display_num(d, idx)
        # Avoid key collision if two folders share a number
        key_num = num if num not in num_to_dir else idx
        num_to_dir[key_num] = d

        mods = detect_modalities(d)
        present = [
            name for name, ok in (
                ("radar", mods["radar"]),
                ("mat", mods["mat"]),
                ("dummy", mods["dummy"]),
                ("force", mods["ee_pose"] and mods["gsv_force"]),
            ) if ok
        ]
        synced_tag = " [synced]" if (SYNC_ROOT / d.name).is_dir() else ""
        print(f"  [{key_num:>2}] {d.name:<28} ({', '.join(present) or 'empty'}){synced_tag}")
    print("=" * 72)

    while True:
        try:
            raw = input(
                "Enter trial number(s) (e.g. 1, 1,3,5, 1-5), 'all', 'latest', or 'none': "
            ).strip()
        except (EOFError, KeyboardInterrupt):
            print("\nCancelled.")
            return []

        low = raw.lower()
        if low in ("", "none", "n", "q", "quit", "exit"):
            print("No trials selected. Exiting.")
            return []
        if low == "all":
            return list(trials)
        if low == "latest":
            return [trials[-1]]

        selected: list[Path] = []
        valid = True
        for token in re.split(r"[,\s]+", raw):
            if not token:
                continue
            if "-" in token:
                parts = token.split("-", 1)
                if len(parts) == 2 and parts[0].isdigit() and parts[1].isdigit():
                    lo, hi = int(parts[0]), int(parts[1])
                    if lo > hi:
                        lo, hi = hi, lo
                    matched_any = False
                    for n in range(lo, hi + 1):
                        if n in num_to_dir and num_to_dir[n] not in selected:
                            selected.append(num_to_dir[n])
                            matched_any = True
                    if not matched_any:
                        print(f"  No trials found in range '{token}'.")
                        valid = False
                        break
                else:
                    print(f"  Invalid range: '{token}'")
                    valid = False
                    break
            elif token.isdigit():
                n = int(token)
                if n in num_to_dir:
                    if num_to_dir[n] not in selected:
                        selected.append(num_to_dir[n])
                else:
                    print(f"  Trial number {n} not found.")
                    valid = False
                    break
            else:
                print(f"  Unrecognized input: '{token}'")
                valid = False
                break

        if valid and selected:
            return selected
        print("Please try again (e.g. 1, 2,4, 1-5, all, latest, or none).")


def run_step(label: str, cmd: list[str]) -> None:
    print("=" * 72)
    print(f"[process_trial] {label}")
    print("  CMD:", " ".join(cmd))
    print("-" * 72)
    res = subprocess.run(cmd, cwd=str(PROJECT_ROOT))
    if res.returncode != 0:
        raise RuntimeError(f"Step '{label}' failed with exit code {res.returncode}")


def process_one_trial(trial_dir: Path, args: argparse.Namespace, force_no_show: bool = False) -> Path:
    if not trial_dir.is_dir():
        raise FileNotFoundError(f"Trial directory not found: {trial_dir}")

    out_dir = args.outdir
    if out_dir is None:
        out_dir = SYNC_ROOT / trial_dir.name
    elif not out_dir.is_absolute():
        out_dir = PROJECT_ROOT / out_dir
    out_dir.mkdir(parents=True, exist_ok=True)

    mods = detect_modalities(trial_dir)
    no_show = args.no_show or force_no_show

    print("=" * 72)
    print(f"Trial Folder : {trial_dir}")
    print(f"Output Folder: {out_dir}")
    print(
        f"Detected     : radar={mods['radar']}, mat={mods['mat']}, dummy={mods['dummy']}, "
        f"ee_pose={mods['ee_pose']}, gsv_force={mods['gsv_force']}"
    )
    print("=" * 72)

    ran_any = False

    # 1. 3-sensor sync (Radar + Dummy + optional Pressure Mat)
    if mods["radar"] and mods["dummy"]:
        cmd_3 = [
            sys.executable,
            str(SYNC_SCRIPTS_DIR / "sync_dummy_radar.py"),
            "--trial-dir", str(trial_dir),
            "--outdir", str(out_dir),
            "--time-ref", args.time_ref,
        ]
        if args.offset is not None:
            cmd_3 += ["--offset", str(args.offset)]
        if args.no_delay_comp:
            cmd_3.append("--no-delay-comp")
        if no_show:
            cmd_3.append("--no-show")
        run_step("3-Sensor Sync (Radar + Dummy + Pressure Mat)", cmd_3)
        ran_any = True

        if args.also_no_delay and not args.no_delay_comp:
            cmd_3_nodelay = [
                sys.executable,
                str(SYNC_SCRIPTS_DIR / "sync_dummy_radar.py"),
                "--trial-dir", str(trial_dir),
                "--outdir", str(out_dir),
                "--time-ref", args.time_ref,
                "--no-delay-comp",
            ]
            if no_show:
                cmd_3_nodelay.append("--no-show")
            run_step("3-Sensor Sync (No Delay Plot)", cmd_3_nodelay)
    else:
        print("[process_trial] Skipping 3-sensor sync (requires both radar .npz and dummy .csv/.xls).")

    # 2. 2-sensor sync (UR10e EE Pose + 6-Axis GSV Force)
    if mods["ee_pose"] and mods["gsv_force"]:
        cmd_2 = [
            sys.executable,
            str(SYNC_SCRIPTS_DIR / "sync_ee_force.py"),
            "--trial-dir", str(trial_dir),
            "--output-dir", str(out_dir),
            "--rate-hz", str(args.rate_hz),
            "--cutoff-hz", str(args.cutoff_hz),
            "--lag", str(args.lag),
        ]
        if no_show:
            cmd_2.append("--no-show")
        run_step("2-Sensor Sync (UR10e EE Pose + 6-Axis Force)", cmd_2)
        ran_any = True
    else:
        print("[process_trial] Skipping 2-sensor sync (requires processed EE pose & GSV force CSVs).")

    if not ran_any:
        raise RuntimeError(f"No supported sensor pairs found in {trial_dir}")

    print("=" * 72)
    print(f"[process_trial] Done! Outputs saved in: {out_dir}")
    for f in sorted(out_dir.iterdir()):
        if f.is_file():
            print(f"  - {f.name}")
    print("=" * 72)
    return out_dir


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Universal post-processing runner for per-trial recording folders."
    )
    parser.add_argument(
        "trial_dir",
        nargs="?",
        type=Path,
        default=None,
        help="Path to a specific trial folder (if omitted, opens interactive trial selector)",
    )
    parser.add_argument("--all", action="store_true", help="Process all trial folders without prompting")
    parser.add_argument("--latest", action="store_true", help="Process only the latest trial folder without prompting")
    parser.add_argument(
        "-o", "--outdir",
        type=Path,
        default=None,
        help="Output folder for a single trial (default: synchronization/<trial_id>/)",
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

    if args.trial_dir is not None:
        t_dir = args.trial_dir if args.trial_dir.is_absolute() else (PROJECT_ROOT / args.trial_dir)
        selected = [t_dir]
    elif args.all:
        selected = list_trial_dirs()
    elif args.latest:
        selected = [list_trial_dirs()[-1]]
    else:
        trials = list_trial_dirs()
        selected = prompt_user_for_trials(trials)
        if not selected:
            return

    if len(selected) > 1 and args.outdir is not None:
        print("[process_trial] Warning: ignoring --outdir when processing multiple trials.")
        args.outdir = None

    batch_mode = len(selected) > 1
    succeeded: list[str] = []
    failed: list[tuple[str, str]] = []

    for i, t_dir in enumerate(selected, start=1):
        if batch_mode:
            print(f"\n>>> Processing [{i}/{len(selected)}]: {t_dir.name}")
        try:
            process_one_trial(t_dir, args, force_no_show=batch_mode)
            succeeded.append(t_dir.name)
        except Exception as exc:
            print(f"[process_trial] ERROR on {t_dir.name}: {exc}")
            failed.append((t_dir.name, str(exc)))
            if not batch_mode:
                sys.exit(1)

    if batch_mode:
        print("\n" + "=" * 72)
        print(f"[process_trial] Batch Summary: {len(succeeded)} succeeded, {len(failed)} failed")
        for name, err in failed:
            print(f"  FAILED {name}: {err}")
        print("=" * 72)
        if failed:
            sys.exit(1)


if __name__ == "__main__":
    main()
