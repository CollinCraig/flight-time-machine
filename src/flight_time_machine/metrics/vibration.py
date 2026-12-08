"""IMU vibration: RMS per axis, clipping, and the spectrum of the raw accelerometer stream."""
from __future__ import annotations

import numpy as np
from scipy import signal

from ..ingest.model import FlightLog, sample_rate, window
from .phases import Flight

GRAVITY = 9.80665
SATURATION_MS2 = 16.0 * GRAVITY * 0.98   # a 16 g accelerometer close to its rail
MIN_PEAK_HZ = 5.0                        # below this the spectrum is flight dynamics, not vibration


def spectrum(t: np.ndarray, values: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """Hann-windowed amplitude spectrum (Welch). Returns (frequency Hz, amplitude, sample rate).

    Amplitude is in the unit of ``values``: a sine of amplitude A shows a peak of height A.
    """
    fs = sample_rate(t)
    values = values[np.isfinite(values)]
    if fs <= 0 or len(values) < 32:
        return np.zeros(0), np.zeros(0), fs
    nperseg = int(min(len(values), max(64, 2 ** int(np.floor(np.log2(max(fs * 2.56, 64)))))))
    freq, power = signal.welch(values, fs=fs, window="hann", nperseg=nperseg, noverlap=nperseg // 2,
                               detrend="linear", scaling="spectrum")
    return freq, np.sqrt(2.0 * power), fs


def top_peaks(freq: np.ndarray, amp: np.ndarray, count: int = 3) -> list[dict]:
    keep = freq >= MIN_PEAK_HZ
    if keep.sum() < 3:
        return []
    f, a = freq[keep], amp[keep]
    index, _ = signal.find_peaks(a, prominence=max(float(a.max()) * 0.05, 1e-9))
    if not len(index):
        index = np.array([int(np.argmax(a))])
    best = index[np.argsort(a[index])[::-1][:count]]
    return [{"freq_hz": round(float(f[i]), 2), "amp_ms2": round(float(a[i]), 4)} for i in best]


def _ac_rms(t: np.ndarray, values: np.ndarray, fs: float) -> float:
    """RMS after removing slow motion (a one-second moving average)."""
    if len(values) < 4:
        return float("nan")
    width = int(max(3, round(fs))) | 1
    if width >= len(values):
        return float(np.std(values))
    kernel = np.ones(width) / width
    trend = np.convolve(values, kernel, mode="same")
    edge = width // 2
    core = (values - trend)[edge:len(values) - edge]
    return float(np.sqrt(np.mean(core ** 2)))


def analyze(log: FlightLog, flight: Flight | None) -> dict:
    imus = log.instances("imu")
    vibes = log.instances("vibe")
    if not imus and not vibes:
        return {"available": False, "reason": "no IMU or vibration stream in the log"}
    t0, t1 = (flight.t_takeoff, flight.t_touchdown) if flight else (log.t_start, log.t_end)
    out: dict = {"available": True, "window_s": [round(t0, 2), round(t1, 2)], "imus": [], "spectra": {}}

    for name in imus:
        data = window(log.streams[name], t0, t1)
        if len(data["t"]) < 32:
            continue
        fs = sample_rate(data["t"])
        entry = {"imu": int(name[3:]), "sample_rate_hz": round(fs, 1), "nyquist_hz": round(fs / 2, 1),
                 "samples": int(len(data["t"])), "rms_ms2": {}, "peaks": {}, "saturated_samples": 0}
        spectra = {}
        for axis in "xyz":
            values = data[f"a{axis}"]
            entry["rms_ms2"][axis] = round(_ac_rms(data["t"], values, fs), 4)
            entry["saturated_samples"] += int(np.sum(np.abs(values) >= SATURATION_MS2))
            freq, amp, _fs = spectrum(data["t"], values)
            entry["peaks"][axis] = top_peaks(freq, amp)
            spectra[axis] = (freq, amp)
        strongest = [p[0] for p in entry["peaks"].values() if p]
        if strongest:
            best = max(strongest, key=lambda p: p["amp_ms2"])
            entry["dominant_hz"], entry["dominant_amp_ms2"] = best["freq_hz"], best["amp_ms2"]
        if fs < 100:
            entry["note"] = (f"IMU logged at {fs:.0f} Hz: the spectrum only reaches {fs / 2:.0f} Hz. "
                             "Log the fast or raw IMU stream to see motor and propeller lines.")
        out["imus"].append(entry)
        out["spectra"][name] = spectra

    out["vibe"] = []
    total_clip = 0
    for name in vibes:
        data = window(log.streams[name], t0, t1)
        if not len(data["t"]):
            continue
        clip = data["clip"][np.isfinite(data["clip"])]
        clips = int(max(0.0, clip[-1] - clip[0])) if len(clip) else 0
        total_clip += clips
        level = {axis: {"mean": round(float(np.nanmean(data[axis])), 3), "max": round(float(np.nanmax(data[axis])), 3)}
                 for axis in "xyz" if np.isfinite(data[axis]).any()}
        out["vibe"].append({"imu": int(name[4:]), "clip_count": clips, "level_ms2": level})
    out["clip_count"] = total_clip + sum(e["saturated_samples"] for e in out["imus"]) if not vibes else total_clip
    out["clip_source"] = "autopilot clip counters" if vibes else "raw samples near the sensor rail"

    rms_all = [v for e in out["imus"] for v in e["rms_ms2"].values() if np.isfinite(v)]
    out["max_rms_ms2"] = round(max(rms_all), 4) if rms_all else None
    levels = [v["max"] for e in out["vibe"] for v in e["level_ms2"].values()]
    out["max_vibe_ms2"] = round(max(levels), 3) if levels else None
    return out
