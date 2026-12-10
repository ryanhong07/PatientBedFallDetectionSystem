#!/usr/bin/env python3
"""Automatically transfer CrashSoft dummy files (Trial<N>.xls/.xlsx/.csv)
into their matching recordings/Trial<N>_*/dummy/ folders.

Usage:
    # Move Trial*.xls/.xlsx/.csv from the project root into recordings/Trial*/dummy/
    python scripts/import_dummy_data.py

    # Copy from a USB drive or Downloads folder (keeps originals on source)
    python scripts/import_dummy_data.py /media/ryan/USB --copy

    # Preview without moving/copying anything
    python scripts/import_dummy_data.py ~/Downloads --dry-run

    # Transfer AND immediately run synchronization/scripts/process_trial.py on imported trials
    python scripts/import_dummy_data.py --process
"""

from __future__ import annotations

import argparse
import re
import shutil
import subprocess
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
RECORDINGS_ROOT = PROJECT_ROOT / "recordings"
SYNC_RUNNER = PROJECT_ROOT / "synchronization" / "scripts" / "process_trial.py"

DUMMY_FILE_RE = re.compile(r"^trial[_\-\s]?(\d+)\.(xls|xlsx|csv)$", re.IGNORECASE)
TRIAL_DIR_RE = re.compile(r"^trial(\d+)_", re.IGNORECASE)


def find_trial_dirs(recordings_root: Path = RECORDINGS_ROOT) -> dict[int, Path]:
    """Map trial number N -> recordings/Trial<N>_<timestamp>/ (latest if duplicated)."""
    mapping: dict[int, Path] = {}
    if not recordings_root.is_dir():
        return mapping
    for d in sorted(recordings_root.iterdir()):
        if not d.is_dir():
            continue
        m = TRIAL_DIR_RE.match(d.name)
        if m:
            mapping[int(m.group(1))] = d
    return mapping


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Transfer Trial<N>.xls/.xlsx/.csv dummy files into recordings/Trial<N>_*/dummy/."
    )
    parser.add_argument(
        "source_dir",
        nargs="?",
        type=Path,
        default=PROJECT_ROOT,
        help="Folder containing Trial<N>.xls/.xlsx/.csv files (default: project root)",
    )
    parser.add_argument(
        "--recordings-dir",
        type=Path,
        default=RECORDINGS_ROOT,
        help="Recordings root directory (default: recordings/)",
    )
    parser.add_argument(
        "--copy",
        action="store_true",
        help="Copy files instead of moving them (useful when importing from a USB drive)",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Overwrite destination file if it already exists",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Show planned transfers without moving or copying any files",
    )
    parser.add_argument(
        "--process",
        action="store_true",
        help="Run synchronization/scripts/process_trial.py on each imported trial afterward",
    )
    args = parser.parse_args()

    src_dir = args.source_dir.expanduser().resolve()
    rec_dir = args.recordings_dir if args.recordings_dir.is_absolute() else (PROJECT_ROOT / args.recordings_dir)

    if not src_dir.is_dir():
        raise FileNotFoundError(f"Source directory not found: {src_dir}")

    trial_dirs = find_trial_dirs(rec_dir)
    if not trial_dirs:
        raise FileNotFoundError(f"No Trial<N>_* folders found in {rec_dir}")

    # Find matching dummy files in source_dir
    matched: list[tuple[int, Path]] = []
    for f in sorted(src_dir.iterdir()):
        if not f.is_file():
            continue
        m = DUMMY_FILE_RE.match(f.name)
        if m:
            matched.append((int(m.group(1)), f))

    if not matched:
        print(f"No Trial<N>.xls/.xlsx/.csv files found in: {src_dir}")
        return

    matched.sort(key=lambda item: (item[0], item[1].name))
    action_verb = "COPY" if args.copy else "MOVE"
    imported_trials: list[Path] = []
    skipped = 0
    missing = 0

    print("=" * 72)
    print(f"Source     : {src_dir}")
    print(f"Recordings : {rec_dir}")
    print(f"Mode       : {action_verb}{' (DRY RUN)' if args.dry_run else ''}")
    print("=" * 72)

    for trial_num, src_file in matched:
        target_trial = trial_dirs.get(trial_num)
        if target_trial is None:
            print(f"  [MISS] {src_file.name:<18} -> no matching Trial{trial_num}_* folder in {rec_dir}")
            missing += 1
            continue

        dummy_dir = target_trial / "dummy"
        dest_file = dummy_dir / src_file.name

        if dest_file.exists() and not args.overwrite:
            print(f"  [SKIP] {src_file.name:<18} -> already exists at {dest_file.relative_to(PROJECT_ROOT)}")
            skipped += 1
            continue

        rel_dest = dest_file.relative_to(PROJECT_ROOT) if dest_file.is_relative_to(PROJECT_ROOT) else dest_file
        print(f"  [{action_verb}] {src_file.name:<18} -> {rel_dest}")

        if not args.dry_run:
            dummy_dir.mkdir(parents=True, exist_ok=True)
            (dummy_dir / ".gitkeep").touch()
            if args.copy:
                shutil.copy2(src_file, dest_file)
            else:
                shutil.move(str(src_file), str(dest_file))

        if target_trial not in imported_trials:
            imported_trials.append(target_trial)

    print("=" * 72)
    print(
        f"Summary: {len(imported_trials)} transferred, {skipped} skipped (already present), "
        f"{missing} unmatched."
    )
    print("=" * 72)

    if args.process and imported_trials and not args.dry_run:
        for t_dir in imported_trials:
            cmd = [sys.executable, str(SYNC_RUNNER), str(t_dir), "--no-show"]
            print(f"\n>>> Running post-processing for {t_dir.name}...")
            subprocess.run(cmd, cwd=str(PROJECT_ROOT), check=True)


if __name__ == "__main__":
    main()
