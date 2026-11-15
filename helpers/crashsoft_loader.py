# ===========================================================================
# Loader for dummy accelerometer data exported from MESSRING CrashSoft (M=BUS)
#
# Supported exports:
#   1. ISO-MME (ISO/TS 13499)  <- recommended, lossless incl. units/sample rate
#        <TestName>/
#            <TestName>.mme
#            Channel/
#                <TestName>.chn      (channel list)
#                <TestName>.001      (one text file per channel)
#                <TestName>.002 ...
#   2. CSV / ASCII table: one time column + one column per channel
#
# Returns a DummyData object with:
#   time_s   : (n_samples,)            time relative to CrashSoft T0 (trigger) [s]
#   data_g   : (n_channels, n_samples) acceleration in g
#   names    : list of channel names (ISO codes for MME, header names for CSV)
#   units    : original unit strings
# ===========================================================================

import glob
import os
import re
from dataclasses import dataclass, field

import numpy as np

G0 = 9.80665


@dataclass
class DummyData:
    time_s: np.ndarray
    data_g: np.ndarray
    names: list
    units: list
    meta: dict = field(default_factory=dict)

    @property
    def fs_hz(self):
        return 1.0 / float(np.median(np.diff(self.time_s)))

    def channel(self, name):
        return self.data_g[self.names.index(name)]


# ---------------------------------------------------------------------------
# Unit handling
# ---------------------------------------------------------------------------
def _to_g_factor(unit):
    u = (unit or "").strip().lower().replace(" ", "")
    if u in ("g", "gn", "g0"):
        return 1.0
    if u in ("m/s**2", "m/s^2", "m/s2", "m/s²", "ms-2", "m*s**-2"):
        return 1.0 / G0
    # unknown (e.g. "V", "mV"): leave untouched, caller is warned
    return None


# ---------------------------------------------------------------------------
# ISO-MME
# ---------------------------------------------------------------------------
_HDR_RE = re.compile(r"^\s*([^:]+?)\s*:(.*)$")


def _parse_float(s):
    return float(s.strip().replace(",", "."))


def read_mme_channel_file(path):
    """Read one ISO-MME channel file (.001, .002, ...). Returns (header dict, values)."""
    header = {}
    values = []
    with open(path, "r", encoding="latin-1", errors="replace") as f:
        in_data = False
        for line in f:
            line = line.strip()
            if not line:
                continue
            if not in_data:
                try:
                    values.append(_parse_float(line))
                    in_data = True
                    continue
                except ValueError:
                    pass
                m = _HDR_RE.match(line)
                if m:
                    header[m.group(1).strip().lower()] = m.group(2).strip()
            else:
                try:
                    values.append(_parse_float(line))
                except ValueError:
                    pass
    return header, np.asarray(values, dtype=np.float64)


def _hdr_get(header, *keys, default=None):
    for k in keys:
        if k in header and header[k] not in ("", "NOVALUE"):
            return header[k]
    return default


def load_iso_mme(mme_dir, channel_filter=None, accel_only=True):
    """
    mme_dir        : test folder (containing 'Channel/'), the .mme file, or the Channel folder
    channel_filter : optional regex; only channel names matching it are kept
    accel_only     : keep only acceleration channels (ISO code physical dimension 'AC')
    """
    if os.path.isfile(mme_dir):
        mme_dir = os.path.dirname(mme_dir)
    chan_dir = os.path.join(mme_dir, "Channel")
    if not os.path.isdir(chan_dir):
        # maybe the user passed the Channel folder itself
        chan_dir = mme_dir
    files = sorted(
        f for f in glob.glob(os.path.join(chan_dir, "*.*"))
        if re.search(r"\.\d{3}$", f)
    )
    if not files:
        raise FileNotFoundError(f"No ISO-MME channel files (*.001, *.002, ...) in '{chan_dir}'")

    chans = []
    for fpath in files:
        hdr, vals = read_mme_channel_file(fpath)
        name = _hdr_get(hdr, "channel code", "name of the channel", default=os.path.basename(fpath))
        # some exports have "Name of the channel" = human text, "Channel code" = ISO code
        if channel_filter and not re.search(channel_filter, name):
            continue
        dim = _hdr_get(hdr, "dimension", default="")
        if accel_only and len(name) >= 14 and name[12:14].upper() != "AC" and dim.lower() != "acceleration":
            continue
        dt = _parse_float(_hdr_get(hdr, "sampling interval"))
        t_first = _parse_float(_hdr_get(hdr, "time of first sample", default="0"))
        unit = _hdr_get(hdr, "unit", default="")
        chans.append(dict(name=name, dt=dt, t0=t_first, unit=unit, values=vals, header=hdr,
                          file=os.path.basename(fpath)))

    if not chans:
        raise ValueError("No channels left after filtering.")

    # Put all channels on a common time grid (M=BUS normally samples all channels synchronously)
    dt = min(c["dt"] for c in chans)
    t_start = max(c["t0"] for c in chans)
    t_end = min(c["t0"] + (len(c["values"]) - 1) * c["dt"] for c in chans)
    n = int(np.floor((t_end - t_start) / dt + 1e-9)) + 1
    t = t_start + np.arange(n) * dt

    data, names, units = [], [], []
    for c in chans:
        tc = c["t0"] + np.arange(len(c["values"])) * c["dt"]
        y = c["values"] if (len(tc) == n and np.allclose(tc, t)) else np.interp(t, tc, c["values"])
        k = _to_g_factor(c["unit"])
        if k is None:
            print(f"[warn] channel {c['name']}: unknown unit '{c['unit']}', not converted to g")
            k = 1.0
        data.append(y * k)
        names.append(c["name"])
        units.append(c["unit"])

    return DummyData(time_s=t, data_g=np.vstack(data), names=names, units=units,
                     meta={"source": "iso_mme", "dir": mme_dir, "dt_s": dt})


# ---------------------------------------------------------------------------
# CSV / ASCII / Excel Table Loader
# ---------------------------------------------------------------------------
def _parse_table_rows(headers, rows, time_col=0, time_scale=1.0, unit="g",
                      channel_filter=None, accel_only=True):
    """
    Common parser for table data (from CSV or Excel).
    headers: list of header lists (e.g. [names, iso_codes, dimensions, units] or just [names])
    rows: 2D numpy array or list of numeric rows.
    """
    arr = np.asarray(rows, dtype=np.float64)
    ncol = arr.shape[1]

    iso_codes = None
    dimensions = None
    col_units = None

    if len(headers) >= 4 and any("acceleration" in str(x).lower() for x in headers[2]):
        # CrashSoft 4-row export: row 0=names, 1=ISO, 2=dimension, 3=unit
        names = [str(x).strip().strip('"') for x in headers[0]]
        iso_codes = [str(x).strip().strip('"') for x in headers[1]]
        dimensions = [str(x).strip().lower() for x in headers[2]]
        col_units = [str(x).strip() for x in headers[3]]
    elif len(headers) >= 1:
        names = [str(x).strip().strip('"') for x in headers[0]]
        col_units = [unit] * ncol
    else:
        names = ["time"] + [f"ch{k}" for k in range(1, ncol)]
        col_units = [unit] * ncol

    t = arr[:, time_col] * time_scale

    keep = []
    for k in range(ncol):
        if k == time_col:
            continue
        if accel_only and dimensions and dimensions[k] != "acceleration":
            continue
        if channel_filter and not (re.search(channel_filter, names[k]) or
                                   (iso_codes and re.search(channel_filter, iso_codes[k]))):
            continue
        keep.append(k)

    if not keep:
        # If filtering was too strict, fallback to all non-time columns
        keep = [k for k in range(ncol) if k != time_col]

    data_g = []
    out_names = []
    out_units = []

    for k in keep:
        u = col_units[k] if col_units else unit
        factor = _to_g_factor(u)
        if factor is None:
            factor = 1.0
        data_g.append(arr[:, k] * factor)
        # Use ISO code if descriptive, else name
        name_str = names[k]
        if iso_codes and len(iso_codes[k]) >= 8 and not iso_codes[k].startswith("000000"):
            name_str = f"{names[k]} ({iso_codes[k]})"
        out_names.append(name_str)
        out_units.append(u)

    return DummyData(time_s=t, data_g=np.vstack(data_g), names=out_names,
                     units=out_units, meta={"headers": headers})


def convert_excel_to_csv(xls_path, csv_path=None):
    """
    Convert a CrashSoft zip-based .xls / .xlsx file into a standard .csv file.
    Returns the path to the written .csv file.
    """
    import csv
    import zipfile
    import xml.etree.ElementTree as ET

    if csv_path is None:
        csv_path = os.path.splitext(xls_path)[0] + ".csv"

    with zipfile.ZipFile(xls_path, "r") as z:
        shared_strings = []
        if "xl/sharedStrings.xml" in z.namelist():
            tree = ET.fromstring(z.read("xl/sharedStrings.xml"))
            for si in tree.findall("{http://schemas.openxmlformats.org/spreadsheetml/2006/main}si"):
                t = si.find("{http://schemas.openxmlformats.org/spreadsheetml/2006/main}t")
                shared_strings.append(t.text if t is not None else "")

        sheet_xml = "xl/worksheets/sheet1.xml"
        with z.open(sheet_xml) as f, open(csv_path, "w", newline="", encoding="utf-8") as out_f:
            writer = csv.writer(out_f)
            context = ET.iterparse(f, events=("end",))
            for event, elem in context:
                if elem.tag.endswith("row"):
                    cols = []
                    for c in elem.findall("{http://schemas.openxmlformats.org/spreadsheetml/2006/main}c"):
                        v = c.find("{http://schemas.openxmlformats.org/spreadsheetml/2006/main}v")
                        val = v.text if v is not None else ""
                        if c.attrib.get("t") == "s" and val != "":
                            val = shared_strings[int(val)]
                        cols.append(val)
                    writer.writerow(cols)
                    elem.clear()
    return csv_path


def load_excel(path, sheet_name=None, time_col=0, time_scale=1.0, unit="g",
               channel_filter=None, accel_only=True):
    """
    Read CrashSoft Excel (.xlsx or zip-based .xls) export by converting to .csv if needed,
    then loading the .csv file.
    """
    csv_path = os.path.splitext(path)[0] + ".csv"
    if not os.path.exists(csv_path) or os.path.getmtime(csv_path) < os.path.getmtime(path):
        print(f"[crashsoft_loader] Converting '{os.path.basename(path)}' -> '{os.path.basename(csv_path)}'...")
        convert_excel_to_csv(path, csv_path)
    return load_csv(csv_path, time_col=time_col, time_scale=time_scale,
                    unit=unit, channel_filter=channel_filter, accel_only=accel_only)


def load_csv(path, sep=None, decimal=None, time_col=0, time_scale=1.0, unit="g",
             channel_filter=None, accel_only=True):
    """
    Generic table export: header rows + numeric data rows.
    Handles single-row header or CrashSoft 4-row header (Names, ISO codes, types, units).
    """
    # Peek first 50 lines to detect separator, decimal, and header rows rapidly
    head_lines = []
    with open(path, "r", encoding="latin-1", errors="replace") as f:
        for _ in range(50):
            line = f.readline()
            if not line:
                break
            head_lines.append(line.rstrip("\r\n"))

    if not head_lines:
        raise ValueError(f"Empty CSV file: '{path}'")

    if sep is None:
        sample = "\n".join(head_lines)
        sep = max([";", "\t", ","], key=sample.count)
    if decimal is None:
        decimal = "," if sep != "," and re.search(r"\d,\d", "\n".join(head_lines[-20:])) else "."

    def to_num(tok):
        tok = tok.strip().strip('"')
        if decimal == ",":
            tok = tok.replace(",", ".")
        return float(tok)

    first = None
    for i, l in enumerate(head_lines):
        toks = l.split(sep)
        if len(toks) < 2:
            continue
        try:
            [to_num(t) for t in toks if t.strip() != ""]
            first = i
            break
        except ValueError:
            continue

    if first is not None and decimal == ".":
        ncol = len(head_lines[first].split(sep))
        headers = []
        for j in range(first):
            toks = [t.strip().strip('"') for t in head_lines[j].split(sep)]
            if len(toks) == ncol:
                headers.append(toks)
        try:
            rows = np.loadtxt(path, delimiter=sep, skiprows=first, dtype=np.float64)
            if rows.ndim == 1:
                rows = rows.reshape(1, -1)
            return _parse_table_rows(headers, rows, time_col=time_col, time_scale=time_scale,
                                     unit=unit, channel_filter=channel_filter, accel_only=accel_only)
        except Exception:
            pass

    # Fallback line-by-line parser for custom decimals or irregular rows
    with open(path, "r", encoding="latin-1", errors="replace") as f:
        lines = [l.rstrip("\r\n") for l in f]

    if first is None:
        for i, l in enumerate(lines):
            toks = l.split(sep)
            if len(toks) < 2:
                continue
            try:
                [to_num(t) for t in toks if t.strip() != ""]
                first = i
                break
            except ValueError:
                continue
    if first is None:
        raise ValueError(f"No numeric data rows found in '{path}'")

    ncol = len(lines[first].split(sep))
    headers = []
    for j in range(first):
        toks = [t.strip().strip('"') for t in lines[j].split(sep)]
        if len(toks) == ncol:
            headers.append(toks)

    rows = []
    for l in lines[first:]:
        toks = l.split(sep)
        if len(toks) != ncol:
            continue
        try:
            rows.append([to_num(t) if t.strip() else np.nan for t in toks])
        except ValueError:
            continue

    return _parse_table_rows(headers, rows, time_col=time_col, time_scale=time_scale,
                             unit=unit, channel_filter=channel_filter, accel_only=accel_only)


def load_crashsoft(path, **kwargs):
    """Auto-detect: directory / .mme -> ISO-MME, .xls/.xlsx -> converts to .csv, otherwise CSV."""
    import zipfile
    if os.path.isdir(path) or path.lower().endswith((".mme", ".chn")):
        return load_iso_mme(path, **{k: v for k, v in kwargs.items()
                                     if k in ("channel_filter", "accel_only")})
    if path.lower().endswith((".xlsx", ".xls")) or (os.path.isfile(path) and zipfile.is_zipfile(path)):
        return load_excel(path, **{k: v for k, v in kwargs.items()
                                   if k in ("time_col", "time_scale", "unit", "channel_filter", "accel_only")})
    return load_csv(path, **{k: v for k, v in kwargs.items()
                             if k in ("sep", "decimal", "time_col", "time_scale", "unit",
                                      "channel_filter", "accel_only")})


# ---------------------------------------------------------------------------
# Helpers for ISO channel codes, e.g. 11HEAD0000H3ACXP
#   [0] test object  [1] position  [2:6] main location  [6:10] fine location
#   [10:12] dummy type  [12:14] dimension (AC)  [14] direction X/Y/Z/R  [15] filter class
# ---------------------------------------------------------------------------
def group_triaxial(dummy: DummyData):
    """
    Group X/Y/Z channels of the same sensor location and return resultant magnitudes.
    Returns dict {location_key: resultant (n_samples,)}; channels without X/Y/Z partners
    are returned as |a| on their own.
    """
    groups = {}
    for i, n in enumerate(dummy.names):
        if len(n) >= 15 and n[14].upper() in "XYZ":
            key = n[:14] + "R" + n[15:]
        else:
            key = n
        groups.setdefault(key, []).append(i)
    return {k: np.sqrt(np.sum(dummy.data_g[idx] ** 2, axis=0)) for k, idx in groups.items()}
