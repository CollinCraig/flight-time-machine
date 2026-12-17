"""Cross-sensor barometer drift: does one barometer walk away from the others during a flight?

Two healthy barometers on one vehicle never log the same altitude, but the difference between
them stays small and level. A drifting sensor shows up as a sustained change in that difference.
This module measures the change, times it, and says how sure it is.

The defaults come from a reference SITL flight (ArduCopter V4.7.2 SITL, two barometers at 10 Hz,
1,505 samples each). In that log the per-sample difference has a spread of about 0.16 m and its
5 s mean holds near -0.15 m from arming until about 97 s. Barometer 1 then climbs about 0.4 m
against barometer 0 over roughly 6 s and stays there until landing. A ground pressure
calibration at 20 s moves the difference by about 0.2 m on its own, so the analysis starts after
the last calibration and after arming.

Two sensors can only show that they disagree. To name the one that moved, the check compares each
barometer with GPS altitude before and after the change. Without a usable GPS the drifting sensor
is left unnamed, and the report says so.

Everything here is deterministic: no randomness, no wall clock, only the log and the options.
"""
from __future__ import annotations

import math
import re
from dataclasses import asdict, dataclass, field

import numpy as np

from ..ingest.model import FlightLog, interp, sample_rate

CHECK_ID = "baro_divergence"
STATUS_DRIFT, STATUS_CLEAR = "drift", "no_drift"
STATUS_INSUFFICIENT, STATUS_UNSUPPORTED = "insufficient_evidence", "unsupported"
GROUND_CALIBRATION = re.compile(r"BARO\d?_GND_PRESS")
GPS_3D_FIX = 3


@dataclass(frozen=True)
class BaroDriftOptions:
    """Detector settings. Every one is in seconds or metres and ends up in the report."""

    baseline_s: float = 10.0     # reference window at the start of the analysis window
    smooth_s: float = 5.0        # trailing moving average of the difference
    min_shift_m: float = 0.20    # smallest sustained change in the difference reported as drift
    k_sigma: float = 6.0         # the change must also be this many standard errors of the 5 s mean
    hold_s: float = 3.0          # and stay above the threshold this long
    settle_s: float = 2.0        # skipped after a ground pressure calibration
    min_window_s: float = 20.0   # a shorter analysis window is insufficient evidence
    max_ramp_s: float = 30.0     # longest ramp the onset fit considers
    fit_step_s: float = 0.1      # grid step of the onset fit
    min_gps_samples: int = 10    # GPS samples needed on each side of the change to name the sensor
    gps_window_s: float = 20.0   # GPS comparison windows just before the onset and just after the ramp

    def __post_init__(self):
        for name, value in asdict(self).items():
            if not (isinstance(value, (int, float)) and math.isfinite(value) and value > 0):
                raise ValueError(f"baro drift option {name} must be a finite number above zero, got {value!r}")


@dataclass
class PairResult:
    """One barometer compared with the reference barometer."""

    reference: str
    instance: str
    status: str
    reason: str = ""
    samples: int = 0
    baseline_offset_m: float | None = None
    noise_sd_m: float | None = None
    threshold_m: float | None = None
    peak_shift_m: float | None = None
    final_shift_m: float | None = None
    detected_t: float | None = None
    onset_t: float | None = None
    ramp_end_t: float | None = None
    ramp_rate_m_s: float | None = None
    shape: str | None = None
    persistent: bool | None = None
    # The causal trace the replay reads: time, raw difference and smoothed excursion.
    trace_t: np.ndarray = field(default_factory=lambda: np.zeros(0), repr=False)
    trace_diff: np.ndarray = field(default_factory=lambda: np.zeros(0), repr=False)
    trace_excursion: np.ndarray = field(default_factory=lambda: np.zeros(0), repr=False)

    def as_dict(self, t_arm: float | None) -> dict:
        out = {key: getattr(self, key) for key in (
            "reference", "instance", "status", "reason", "samples", "baseline_offset_m", "noise_sd_m",
            "threshold_m", "peak_shift_m", "final_shift_m", "detected_t", "onset_t", "ramp_end_t",
            "ramp_rate_m_s", "shape", "persistent")}
        out["onset_after_arm_s"] = (None if self.onset_t is None or t_arm is None
                                    else self.onset_t - t_arm)
        return {key: _round(value) for key, value in out.items()}


@dataclass
class BaroCheck:
    """The whole barometer check: every pair, the window it used and who moved."""

    status: str
    summary: str
    reference: str | None = None
    reference_source: str = ""
    window: tuple[float, float] | None = None
    window_source: str = ""
    calibration_t: float | None = None
    instances: dict[str, dict] = field(default_factory=dict)
    pairs: list[PairResult] = field(default_factory=list)
    drifting_instance: str | None = None
    attribution: dict = field(default_factory=dict)
    options: BaroDriftOptions = field(default_factory=BaroDriftOptions)


def _round(value, digits: int = 4):
    if isinstance(value, (bool, str)) or value is None:
        return value
    if isinstance(value, (int, np.integer)):
        return int(value)
    value = float(value)
    return round(value, digits) if math.isfinite(value) else None


def baro_ids(log: FlightLog) -> list[str]:
    """Barometer sensor IDs that hold data, as strings, in numeric order. Gaps in the numbering are kept."""
    return [name[len("baro"):] for name in log.instances("baro")]


def describe_instances(log: FlightLog) -> dict[str, dict]:
    """Sample count, rate and span of every barometer, keyed by its actual sensor ID."""
    out = {}
    for sensor in baro_ids(log):
        stream = log.get(f"baro{sensor}")
        t = stream["t"]
        healthy = stream.get("healthy", np.full(len(t), np.nan))
        out[sensor] = {"samples": int(len(t)), "rate_hz": _round(sample_rate(t), 3),
                       "t_first": _round(t[0]), "t_last": _round(t[-1]),
                       "finite_alt_samples": int(np.isfinite(stream["alt"]).sum()),
                       "unhealthy_samples": int((healthy == 0).sum())}
    return out


def choose_reference(log: FlightLog, sensors: list[str]) -> tuple[str, str]:
    """The barometer the others are compared with: ArduPilot's BARO_PRIMARY when it names a logged sensor."""
    primary = log.params.get("BARO_PRIMARY")
    if primary is not None and math.isfinite(primary) and float(primary).is_integer():
        name = str(int(primary))
        if name in sensors:
            return name, "BARO_PRIMARY"
    return sensors[0], "lowest_id"


def analysis_window(log: FlightLog, settle_s: float) -> tuple[float, float, str, float | None]:
    """(start, end, source, last calibration time). Armed time when the log has it, else the whole log.

    The start moves past the last ground pressure calibration that happens before the end, since a
    calibration shifts every barometer's zero and so the difference between them.
    """
    intervals = log.armed_intervals()
    if intervals:
        start, end, source = intervals[0][0], intervals[-1][1], "armed"
    else:
        start, end, source = log.t_start, log.t_end, "whole_log"
    calibrations = [t for t, name, _value in log.param_changes if GROUND_CALIBRATION.fullmatch(name) and t <= end]
    last = max(calibrations) if calibrations else None
    if last is not None and last + settle_s > start:
        start = last + settle_s
    return float(start), float(end), source, last


def trailing_mean(t: np.ndarray, values: np.ndarray, span_s: float) -> np.ndarray:
    """Mean of the samples in (t - span_s, t] at every sample. Gaps in time shorten the window, never stretch it."""
    if len(t) == 0:
        return np.zeros(0)
    sums = np.concatenate([[0.0], np.cumsum(values)])
    first = np.searchsorted(t, t - span_s, side="right")
    last = np.arange(1, len(t) + 1)
    return (sums[last] - sums[first]) / (last - first)


def _sustained_run(t: np.ndarray, over: np.ndarray, hold_s: float) -> tuple[int, int, int] | None:
    """(first index, index where the run has lasted hold_s, last index) of the earliest run that lasts hold_s."""
    i, n = 0, len(over)
    while i < n:
        if not over[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and over[j + 1]:
            j += 1
        if t[j] - t[i] >= hold_s:
            k = int(np.searchsorted(t, t[i] + hold_s, side="left"))
            return i, min(k, j), j
        i = j + 1
    return None


def _grid_fit(t: np.ndarray, y: np.ndarray, onsets: np.ndarray, ramps: np.ndarray):
    """(sse, t_on, T, L) with the smallest squared error over the grid. Ties keep the earliest onset, shortest ramp.

    For each (t_on, T) the pre-onset level ``a`` and the change ``L`` come from the 2 by 2 normal
    equations of ``y = a + L * g`` with ``g = clip((t - t_on) / T, 0, 1)``.
    """
    n, sy, syy = float(len(t)), float(y.sum()), float(np.dot(y, y))
    best = None
    for ramp in ramps:
        g = np.clip((t[None, :] - onsets[:, None]) / ramp, 0.0, 1.0)
        sg, sgg, sgy = g.sum(axis=1), np.einsum("ij,ij->i", g, g), g @ y
        det = n * sgg - sg * sg
        ok = det > 1e-9 * max(n * n, 1.0)
        safe = np.where(ok, det, 1.0)
        level = np.where(ok, (n * sgy - sg * sy) / safe, 0.0)
        pre = np.where(ok, (sy - level * sg) / n, sy / n)
        sse = np.where(ok, syy - pre * sy - level * sgy, np.inf)
        i = int(np.argmin(sse))
        if best is None or sse[i] < best[0] - 1e-12:
            best = (float(sse[i]), float(onsets[i]), float(ramp), float(level[i]))
    return best


def fit_onset(t: np.ndarray, excess: np.ndarray, lo: float, hi: float, options: BaroDriftOptions
              ) -> tuple[float, float, float] | None:
    """Least squares fit of a level, a linear ramp and a new level to ``excess`` (difference minus baseline).

    Model: ``excess = a + L * clip((t - t_on) / T, 0, 1)``. ``t_on`` is searched in [lo, hi]
    and ``T`` from one fit step up to ``max_ramp_s``; ``a`` and ``L`` have a closed form for each
    pair, so a small error in the baseline does not move the onset. A coarse grid (five fit steps)
    finds the area and a fine grid (one fit step) refines it. Returns (t_on, T, L).
    """
    if len(t) < 3 or not hi > lo:
        return None
    step, coarse = options.fit_step_s, 5.0 * options.fit_step_s
    onsets = np.arange(lo, hi + coarse / 2.0, coarse)
    ramps = np.concatenate([[step], np.arange(coarse, options.max_ramp_s + coarse / 2.0, coarse)])
    best = _grid_fit(t, excess, onsets, ramps)
    if best is None or not math.isfinite(best[0]):
        return None
    _sse, onset, ramp, _level = best
    # Onset and ramp length trade off around the ramp's centre, so the fine grid spans two coarse
    # steps on both axes: a 1.0 s coarse ramp from 96.0 s can still refine to a 0.1 s step at 96.4 s.
    reach = 2.0 * coarse
    onsets = np.arange(max(lo, onset - reach), min(hi, onset + reach) + step / 2.0, step)
    ramps = np.arange(max(step, ramp - reach), min(options.max_ramp_s, ramp + reach) + step / 2.0, step)
    _sse, onset, ramp, level = _grid_fit(t, excess, onsets, ramps)
    return onset, ramp, level


def compare_pair(log: FlightLog, reference: str, sensor: str, start: float, end: float,
                 options: BaroDriftOptions) -> PairResult:
    """Measure the change in ``baro<sensor> - baro<reference>`` inside [start, end]."""
    result = PairResult(reference=reference, instance=sensor, status=STATUS_INSUFFICIENT)
    ref, other = log.get(f"baro{reference}"), log.get(f"baro{sensor}")
    t = ref["t"]
    keep = (t >= start) & (t <= end) & np.isfinite(ref["alt"])
    if "healthy" in ref:
        keep &= ref["healthy"] != 0
    t = t[keep]
    other_ok = np.isfinite(other["alt"])
    if "healthy" in other:
        other_ok &= other["healthy"] != 0
    other_alt = interp(t, other["t"][other_ok], other["alt"][other_ok])
    diff = other_alt - ref["alt"][keep]
    finite = np.isfinite(diff)
    t, diff = t[finite], diff[finite]
    result.samples = int(len(t))
    if len(t) < 2 or t[-1] - t[0] < options.min_window_s:
        span = 0.0 if len(t) < 2 else t[-1] - t[0]
        result.reason = (f"only {span:.1f} s of overlapping samples in the analysis window, "
                         f"{options.min_window_s:g} s needed")
        return result
    base = t < t[0] + options.baseline_s
    if base.sum() < 10:
        result.reason = f"only {int(base.sum())} samples in the {options.baseline_s:g} s baseline window, 10 needed"
        return result

    baseline = float(np.median(diff[base]))
    sigma = max(1.4826 * float(np.median(np.abs(diff[base] - baseline))), 1e-3)
    rate = sample_rate(t)
    threshold = max(options.min_shift_m, options.k_sigma * sigma / math.sqrt(max(rate * options.smooth_s, 1.0)))
    excursion = trailing_mean(t, diff, options.smooth_s) - baseline
    excursion[t < t[0] + options.baseline_s] = np.nan       # the baseline window is the reference, not a test

    result.baseline_offset_m, result.noise_sd_m, result.threshold_m = baseline, sigma, threshold
    result.trace_t, result.trace_diff, result.trace_excursion = t, diff, excursion
    tested = np.isfinite(excursion)
    if not tested.any():
        result.reason = "no samples after the baseline window"
        return result
    peak_index = int(np.argmax(np.abs(np.where(tested, excursion, 0.0))))
    result.peak_shift_m = float(excursion[peak_index])

    runs = [(run, sign) for sign in (1.0, -1.0)
            if (run := _sustained_run(t, tested & (sign * np.nan_to_num(excursion) >= threshold), options.hold_s))]
    if not runs:
        result.status = STATUS_CLEAR
        result.reason = (f"the {options.smooth_s:g} s mean of the difference stayed within {threshold:.2f} m of its "
                         f"baseline (largest change {result.peak_shift_m:+.2f} m)")
        return result

    (first, held, last), sign = min(runs, key=lambda item: item[0][1])
    result.status = STATUS_DRIFT
    result.detected_t = float(t[held])
    after = (t >= t[first]) & tested
    result.peak_shift_m = float(sign * np.max(sign * excursion[after]))
    # The trailing mean crosses the threshold at most one ramp and one smoothing span after the onset.
    lo = max(t[0] + options.baseline_s - options.smooth_s, t[first] - options.max_ramp_s - options.smooth_s)
    segment = (t >= lo - options.baseline_s) & (t <= min(t[last], t[first] + options.max_ramp_s))
    fit = fit_onset(t[segment], diff[segment] - baseline, float(lo), float(t[first]), options)
    if fit is not None:
        onset, ramp, level = fit
        result.onset_t, result.ramp_end_t = onset, onset + ramp
        result.ramp_rate_m_s = level / ramp
        result.shape = "step" if ramp <= max(1.0, 2.0 / max(rate, 1e-9)) else "ramp"
    tail = t >= max(t[-1] - options.baseline_s, t[first])
    result.final_shift_m = float(np.median(diff[tail]) - baseline)
    result.persistent = bool(sign * result.final_shift_m >= max(threshold, 0.5 * abs(result.peak_shift_m)))
    held_for = "stayed there to the end of the window" if result.persistent else "came back toward its baseline"
    result.reason = (f"the difference moved {result.peak_shift_m:+.2f} m from its baseline of {baseline:+.2f} m "
                     f"(threshold {threshold:.2f} m) and {held_for}")
    return result


def _gps_attribution(log: FlightLog, pair: PairResult, sensors: list[str], start: float, end: float,
                     options: BaroDriftOptions) -> dict:
    """Name the barometer that moved by comparing every barometer with GPS altitude before and after the change."""
    gps = log.get("gps")
    none = {"method": "none", "instance": None, "changes_m": {}, "reason": ""}
    if gps is None:
        none["reason"] = ("no GPS altitude in the log: two barometers only show that they disagree, "
                          "not which one moved")
        return none
    fix = (gps["status"] >= GPS_3D_FIX) & np.isfinite(gps["alt"])
    gt, galt = gps["t"][fix], gps["alt"][fix]
    onset = pair.onset_t if pair.onset_t is not None else pair.detected_t
    settled = pair.ramp_end_t if pair.ramp_end_t is not None else pair.detected_t
    # Short windows next to the change: GPS altitude wanders slowly, and a climb or descent far from
    # the change only adds lag between GPS and the barometers.
    before = (gt >= max(start, onset - options.gps_window_s)) & (gt < onset)
    after = (gt >= settled) & (gt <= min(end, settled + options.gps_window_s))
    if before.sum() < options.min_gps_samples or after.sum() < options.min_gps_samples:
        none["reason"] = (f"too few GPS samples with a 3D fix around the change ({int(before.sum())} before, "
                          f"{int(after.sum())} after, {options.min_gps_samples} needed on each side)")
        return none
    changes = {}
    for sensor in sensors:
        stream = log.get(f"baro{sensor}")
        ok = np.isfinite(stream["alt"])
        residual = interp(gt, stream["t"][ok], stream["alt"][ok]) - galt
        pre, post = residual[before], residual[after]
        pre, post = pre[np.isfinite(pre)], post[np.isfinite(post)]
        if len(pre) < options.min_gps_samples or len(post) < options.min_gps_samples:
            continue
        changes[sensor] = float(np.median(post) - np.median(pre))
    pair_ids = (pair.reference, pair.instance)
    if not all(s in changes for s in pair_ids):
        none["reason"] = "a barometer of the pair has too few samples next to the GPS samples"
        return none
    rounded = {s: _round(v) for s, v in changes.items()}
    moved = [s for s in pair_ids if abs(changes[s]) >= pair.threshold_m]
    still = [s for s in pair_ids if abs(changes[s]) < 0.5 * pair.threshold_m]
    if len(moved) == 1 and len(still) == 1:
        culprit = moved[0]
        return {"method": "gps_altitude", "instance": culprit, "changes_m": rounded,
                "reason": (f"against GPS altitude, barometer {culprit} moved {changes[culprit]:+.2f} m and barometer "
                           f"{still[0]} moved {changes[still[0]]:+.2f} m")}
    return {"method": "none", "instance": None, "changes_m": rounded,
            "reason": ("GPS altitude does not single out one barometer: the changes against GPS are "
                       + ", ".join(f"barometer {s} {changes[s]:+.2f} m" for s in pair_ids))}


def check_baro(log: FlightLog, options: BaroDriftOptions | None = None) -> BaroCheck:
    """Run the barometer drift check on a loaded flight log."""
    options = options or BaroDriftOptions()
    sensors = baro_ids(log)
    instances = describe_instances(log)
    if not sensors:
        return BaroCheck(STATUS_UNSUPPORTED, "the log records no barometer data, so barometer drift cannot be "
                                             "checked", options=options)
    start, end, source, calibration = analysis_window(log, options.settle_s)
    check = BaroCheck(STATUS_INSUFFICIENT, "", window=(start, end), window_source=source,
                      calibration_t=calibration, instances=instances, options=options)
    if len(sensors) < 2:
        check.reference, check.reference_source = sensors[0], "only_sensor"
        check.summary = (f"only one barometer (ID {sensors[0]}) is logged: a cross-sensor drift check needs two, "
                         f"so the evidence is insufficient")
        return check
    check.reference, check.reference_source = choose_reference(log, sensors)
    check.pairs = [compare_pair(log, check.reference, s, start, end, options) for s in sensors if s != check.reference]
    drifted = [p for p in check.pairs if p.status == STATUS_DRIFT]
    if drifted:
        first = min(drifted, key=lambda p: (p.detected_t, int(p.instance)))
        check.status = STATUS_DRIFT
        check.attribution = _gps_attribution(log, first, sensors, start, end, options)
        check.drifting_instance = check.attribution.get("instance")
        who = (f"barometer {check.drifting_instance} drifted" if check.drifting_instance is not None
               else f"barometers {first.reference} and {first.instance} diverged (the one that moved is not named)")
        check.summary = (f"{who}: {first.peak_shift_m:+.2f} m change in their difference from "
                         f"{first.onset_t if first.onset_t is not None else first.detected_t:.1f} s")
    elif all(p.status == STATUS_CLEAR for p in check.pairs):
        check.status = STATUS_CLEAR
        check.summary = f"{len(sensors)} barometers agree: no sustained change in their difference"
    else:
        check.summary = "; ".join(f"barometer {p.instance}: {p.reason}" for p in check.pairs
                                  if p.status == STATUS_INSUFFICIENT)
    return check
