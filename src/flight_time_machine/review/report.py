"""The Flight Review document: one flight, its sensor inventory, the checks and plain findings.

``build_review`` turns a loaded log into a JSON-ready dictionary with schema
``ftm.flight_review/1``. The shape is fixed by ``schema/flight_review.schema.json`` (checked by
``contract.validate``) and mirrored for TypeScript readers in ``contract/flight-review.ts`` at
the repository root.

Sensor instances are keyed by the ID the log gives them, as strings, so a log with barometers
0 and 2 keeps both, and a reader can never confuse "the second sensor" with "sensor 1".
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
from pathlib import Path

from .. import __version__
from ..ingest import load_log
from ..ingest.model import FlightLog, damage_notes
from ..scorecard import file_sha256, sanitize
from .baro import CHECK_ID, STATUS_CLEAR, STATUS_DRIFT, STATUS_INSUFFICIENT, BaroCheck, BaroDriftOptions, check_baro

SCHEMA = "ftm.flight_review/1"
VERDICTS = {STATUS_DRIFT: "DRIFT", STATUS_CLEAR: "CLEAR", STATUS_INSUFFICIENT: "INSUFFICIENT"}
EVENT_KINDS = ("arm", "disarm", "mode", "failsafe", "failsafe_clear", "error", "lane_switch", "takeoff", "land")


@dataclass
class Review:
    """A built review: the document, plus the log and check the replay and the HTML page read."""

    document: dict
    log: FlightLog
    baro: BaroCheck
    options: BaroDriftOptions = field(default_factory=BaroDriftOptions)


def _r(value, digits: int = 4):
    return None if value is None else round(float(value), digits)


def flight_id(path: str | Path) -> str:
    """The flight's name: the file name without its extension (``flight01`` for ``flight01.BIN``)."""
    return Path(path).stem


def _flight_block(log: FlightLog, path: Path | None) -> dict:
    intervals = log.armed_intervals()
    block = {"id": flight_id(log.path), "file": Path(log.path).name, "autopilot": log.autopilot,
             "firmware": log.firmware, "duration_s": _r(log.duration_s, 3),
             "t_arm": _r(intervals[0][0]) if intervals else None,
             "t_disarm": _r(intervals[-1][1]) if intervals else None,
             "sha256": None, "bytes": None}
    if path is not None and path.is_file():
        block["sha256"], block["bytes"] = file_sha256(path), path.stat().st_size
    return block


def _events(log: FlightLog) -> list[dict]:
    return [event.as_dict() for event in log.events if event.kind in EVENT_KINDS]


def _finding(check: BaroCheck, t_arm: float | None) -> list[dict]:
    """Plain-language findings, one per drifting pair. Each one cites sensor, timing and measurements."""
    out = []
    for pair in check.pairs:
        if pair.status != STATUS_DRIFT:
            continue
        onset = pair.onset_t if pair.onset_t is not None else pair.detected_t
        after_arm = f" ({onset - t_arm:.1f} s after arming)" if t_arm is not None else ""
        named = check.drifting_instance
        subject = (f"Barometer {named}" if named is not None
                   else f"The difference between barometers {pair.instance} and {pair.reference}")
        if named is not None and named == pair.instance:
            relation = f"moved {pair.peak_shift_m:+.2f} m against barometer {pair.reference}"
        elif named is not None:
            relation = f"moved {-pair.peak_shift_m:+.2f} m against barometer {pair.instance}"
        else:
            relation = f"changed by {pair.peak_shift_m:+.2f} m"
        shape = ""
        if pair.ramp_rate_m_s is not None and pair.ramp_end_t is not None:
            shape = (f", at about {abs(pair.ramp_rate_m_s):.2f} m/s over {pair.ramp_end_t - onset:.1f} s"
                     if pair.shape == "ramp" else ", as a step")
        held = (" and stayed there to the end of the analysis window" if pair.persistent
                else " and then came back toward its baseline")
        reason = check.attribution.get("reason", "")
        evidence = (f"Baseline difference {pair.baseline_offset_m:+.2f} m, per-sample spread {pair.noise_sd_m:.2f} m, "
                    f"threshold {pair.threshold_m:.2f} m, {pair.samples} paired samples."
                    + (f" {reason[:1].upper()}{reason[1:]}." if reason else ""))
        out.append({"id": f"{CHECK_ID}:{pair.reference}:{pair.instance}", "check": CHECK_ID,
                    "severity": "warning", "sensor": "baro", "instance": named, "pair": [pair.reference, pair.instance],
                    "t": _r(onset), "t_after_arm_s": _r(onset - t_arm) if t_arm is not None else None,
                    "text": f"{subject} {relation} from {onset:.1f} s{after_arm}{shape}{held}.",
                    "evidence": evidence})
    return out


def build_review(log: FlightLog, path: str | Path | None = None, options: BaroDriftOptions | None = None) -> Review:
    """Review a loaded flight log. ``path`` is only read for its size and SHA-256."""
    options = options or BaroDriftOptions()
    check = check_baro(log, options)
    flight = _flight_block(log, Path(path) if path is not None else None)
    t_arm = flight["t_arm"]
    window = None
    if check.window is not None:
        window = {"t_start": _r(check.window[0]), "t_end": _r(check.window[1]), "source": check.window_source,
                  "calibration_t": _r(check.calibration_t)}
    document = {
        "schema": SCHEMA,
        "version": __version__,
        "flight": flight,
        "window": window,
        "sensors": {"baro": {"instances": check.instances, "reference": check.reference,
                             "reference_source": check.reference_source or None}},
        "checks": [{"id": CHECK_ID, "status": check.status, "summary": check.summary,
                    "pairs": [pair.as_dict(t_arm) for pair in check.pairs],
                    "drifting_instance": check.drifting_instance,
                    "attribution": check.attribution or None}],
        "findings": _finding(check, t_arm),
        "events": _events(log),
        "verdict": VERDICTS.get(check.status, "UNSUPPORTED"),
        "options": asdict(options),
        "notes": list(log.notes),
        "damage": damage_notes(log.notes),
    }
    return Review(document=sanitize(document), log=log, baro=check, options=options)


def review_file(path: str | Path, options: BaroDriftOptions | None = None) -> Review:
    """Load a log (ArduPilot .bin or PX4 .ulg) and review it."""
    path = Path(path)
    return build_review(load_log(path), path, options)
