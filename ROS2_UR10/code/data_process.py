from pathlib import Path
import pandas as pd


def data_process(timestamp: str = "0", base_dir: str | Path = ".") -> None:
    base_dir = Path(__file__).resolve().parent.parent
    out_dir = Path(base_dir) / "output"
    gsv_path = out_dir / f"gsv_six_axis_{timestamp}.csv"
    ee_path = out_dir / f"ee_pose_log_{timestamp}.csv"
    gsv_out = out_dir / f"gsv_six_axis_processed_{timestamp}.csv"
    ee_out = out_dir / f"ee_pose_log_processed_{timestamp}.csv"

    print(f"Working dir: {Path.cwd()}")
    print(f"Reading:\n  {gsv_path.resolve()}\n  {ee_path.resolve()}")

    if not gsv_path.exists():
        raise FileNotFoundError(f"Missing GSV file: {gsv_path.resolve()}")
    if not ee_path.exists():
        raise FileNotFoundError(f"Missing EE pose file: {ee_path.resolve()}")

    df_gsv = pd.read_csv(gsv_path)
    df_ee = pd.read_csv(ee_path)

    if df_gsv.empty:
        raise ValueError(f"{gsv_path} is empty.")
    if df_ee.empty:
        raise ValueError(f"{ee_path} is empty.")

    # Ensure numeric types before math
    df_gsv["host_time_sec"] = pd.to_numeric(df_gsv["host_time_sec"], errors="raise")
    df_ee["stamp_sec"] = pd.to_numeric(df_ee["stamp_sec"], errors="raise")
    for col in ("x", "y", "z"):
        df_ee[col] = pd.to_numeric(df_ee[col], errors="raise") * 1000.0  # m -> mm

    # Shift starting time to 0 for both datasets
    df_gsv["host_time_sec"] = df_gsv["host_time_sec"] - df_gsv["host_time_sec"].iloc[0]
    df_ee["stamp_sec"] = df_ee["stamp_sec"] - df_ee["stamp_sec"].iloc[0]

    # Save processed DataFrames back to CSV without the pandas index
    df_gsv.to_csv(gsv_out, index=False)
    df_ee.to_csv(ee_out, index=False)
    print(f"Saved processed files to:\n  {gsv_out.resolve()}\n  {ee_out.resolve()}")


if __name__ == "__main__":
    data_process()