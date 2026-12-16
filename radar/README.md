# Radar Signal Processing Guide (`scripts/`)

This guide explains—step by step and in plain English—how the raw 60 GHz radar numbers recorded by [`record_all_sensors.py`](../scripts/record_all_sensors.py) / [`record_fall_radar.py`](scripts/record_fall_radar.py) are processed into the **blue radar curve** in Chart 1 of [`sync_dummy_radar.py`](../synchronization/scripts/sync_dummy_radar.py) (`Radar downward fall energy` on fall trials, or `Radar MTI motion energy` on non-fall trials, both used in multi-sensor cross-correlation), as well as the Range-Doppler plots in [`replay_fall_radar.py`](scripts/replay_fall_radar.py).

---

## 1. What Is Inside the Raw Radar Data?

When [`record_all_sensors.py`](../scripts/record_all_sensors.py) (or [`record_fall_radar.py`](scripts/record_fall_radar.py)) records a trial, it saves the raw unprocessed data cube `frames` inside `recordings/Trial<N>_<YYYYMMDD_HHMMSS>/radar/<timestamp>_trial.npz` (or legacy `recordings/radar_recordings/<trial>.npz`) with shape:

```plaintext
(N_frames, 3, 64, 128)   # Example (20261113_154906): (190, 3, 64, 128)
```

Think of each dimension like this:
* **`190` Frames (Time, 20 Hz)**: One radar snapshot every `0.05 s`.
* **`3` RX Antennas**: Three tiny receiver antennas on the BGT60TR13C chip listening to the echoes.
* **`64` Chirps per Frame**: In each `0.05 s` snapshot, the radar fires 64 rapid frequency sweeps (`59.25 GHz → 61.75 GHz`, ~2.5 GHz bandwidth) back-to-back in ~20 ms.
* **`128` ADC Samples per Chirp**: The raw Intermediate Frequency (IF) voltage wave captured during a single chirp. **A higher frequency wave = an object farther away from the ceiling.**

---

## 2. Step-by-Step: From Raw Data Cube to the Blue Line

Inside `radar_motion_energy()` and `zscore_log()` in [`sync_dummy_radar.py`](../synchronization/scripts/sync_dummy_radar.py), each frame goes through **6 simple steps**:

```
Raw Chirp (128 samples)
   │
   ▼ 1. Remove DC offset (center wave at 0)
   ▼ 2. Multiply by Hanning window (smooth edges)
   ▼ 3. Range FFT + crop to 0.3 m – 2.5 m (turn waves into distance bins)
   ▼ 4. MTI: subtract mean across 64 chirps (erase static bed/floor!)
   ▼ 5. Square & sum all remaining reflections ──► 1 Energy number (E) per frame
   ▼ 6. zscore_log(E) ───────────────────────────► Blue Line on Chart 1!
```

### Step 1 — Remove DC Offset (`x - x.mean()`)
Each 128-sample chirp can have a slight constant voltage bias (DC offset). Subtracting the average of each chirp centers the wave cleanly around `0` so it doesn't create a fake spike at `0 m` distance.

### Step 2 — Multiply by a Hanning Window (`x * np.hanning(128)`)
Before running an FFT, sharp edges at the start and end of a 128-sample snippet cause artificial "ringing" (spectral leakage) across nearby distances. Multiplying by a bell-shaped **Hanning window** gently tapers both ends to `0` so distance peaks stay sharp.

### Step 3 — Range FFT & Crop to the Fall Zone (`0.3 m` to `2.5 m`)
Running a **Real Fast Fourier Transform (`rfft`)** converts the 128 time samples into **65 distance bins** (`0.00 m` to `3.84 m`, with **`~6 cm` per bin**):
* Anything closer than **`0.3 m`** (bins `0–4`) is direct TX-to-RX leakage on the chip itself, so we throw it away.
* Anything farther than **`2.5 m`** (the floor height) is beyond the floor, so we throw it away.
* We keep only the active room zone between **`0.3 m` and `2.5 m`** (bins `5` to `43`).

### Step 4 — MTI Clutter Removal (`rp - rp.mean(axis=1)`)
**MTI** stands for **Moving Target Indicator**.
* Right now, the distance bins are dominated by huge reflections from **stationary objects** (the metal hospital bed frame, the mattress, and the floor).
* Because stationary objects don't move during the 20 ms burst of 64 chirps, their reflection stays identical in every single chirp. Moving objects (like a falling dummy or moving robot arm), however, shift slightly in phase from chirp to chirp.
* By taking the **average across the 64 chirps** and subtracting it from every chirp:
  $$\text{Moving Signal} = \text{Chirp} - \text{Average of 64 Chirps}$$
  All stationary objects cancel out to **`0`**, leaving **only moving targets**!

### Step 5 — Sum Energy into One Number per Frame (`E`)
We square the magnitude of every remaining moving reflection across all 3 antennas, 64 chirps, and active distance bins (`0.3–2.5 m`) and add them together into **one scalar number `E`** for that frame:
* **Quiet frame** (`t = 4.63 s` in `20261113_154906`): `E = 0.278`
* **Median (typical) frame**: `E_median = 0.950`
* **Peak frame** (`t = 6.87 s`): `E = 6.985`

### Step 6 — Normalize into the Blue Line (`zscore_log`)
Finally, we convert `E` into a unitless score so it fits on Chart 1 alongside the Dummy and Pressure Mat:
1. **Divide by the median** (`ratio = E / 0.950`): How many times stronger than normal is this frame? (`0.29×` when quiet, `7.35×` at peak).
2. **Log compression** (`y = ln(1 + ratio)`): Compresses huge spikes (`7.35` $\rightarrow$ `2.12`) so smaller movements remain visible.
3. **Z-score** (`z = (y - mean) / std`): Centers the curve around `0`:
   * Quiet frame (`E = 0.278`) $\rightarrow$ **`z = -1.40`**
   * Peak frame (`E = 6.985`) $\rightarrow$ **`z = +3.73`** *(the highest blue spike on Chart 1)*

---

## 3. Bonus: How `replay_fall_radar.py` Goes One Step Further (Micro-Doppler)

While [`sync_dummy_radar.py`](../synchronization/scripts/sync_dummy_radar.py) collapses each frame into a single 1D energy curve (`E`) for timeline alignment, [`replay_fall_radar.py`](scripts/replay_fall_radar.py) runs a **second FFT across the 64 chirps** (`DopplerAlgo`):
* **1st FFT** (along the 128 samples) $\rightarrow$ **Distance from ceiling** (`0` to `3.84 m`).
* **2nd FFT** (along the 64 chirps) $\rightarrow$ **Radial velocity** (`-4.0 m/s` moving up toward ceiling to `+4.0 m/s` falling down toward floor).

That produces the 3 diagnostic plots in `replay_fall_radar.py`:
1. **Static + Dynamic Range-Time** (shows where the bed, dummy, and floor are in meters).
2. **MTI Moving-Target Range-Time** (isolates only the moving dummy/robot).
3. **Micro-Doppler Spectrogram** (shows downward fall speed in `m/s` over time).
