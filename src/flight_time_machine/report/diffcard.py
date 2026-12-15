"""The regression diff card as one offline HTML file."""
from __future__ import annotations

from pathlib import Path

import numpy as np

from ..diff import GROUPS
from .page import badge, card, esc, fact, fnum, num, page, table
from .svg import Series, landing_scatter, line_chart, status_icon


def _series(side: dict | None, key: str):
    if not side or key not in side:
        return None
    block = side[key]
    values = np.array([np.nan if v is None else v for v in block["v"]], dtype=float)
    return np.array(block["t"], dtype=float), values


def _overlay(card_data: dict, key: str, label: str, y_label: str, unit: str, include_y=(), limits=None) -> str:
    series = []
    for slot, side in enumerate(("baseline", "candidate")):
        data = _series(card_data["series"].get(side), key)
        if data is not None:
            series.append(Series(side, data[0], data[1], slot, unit))
    bands = []
    cand = card_data["candidate"]
    if cand.get("fault_window") and cand.get("flight"):
        t_arm = cand["flight"]["t_arm"]
        bands.append((cand["fault_window"][0] - t_arm, cand["fault_window"][1] - t_arm, "candidate fault window"))
    return line_chart(series, label=label, x_label="time since arming (s)", y_label=y_label, bands=bands,
                      include_y=include_y, limits=limits)


def _gate_tiles(card_data: dict) -> str:
    tiles = []
    for group in GROUPS:
        status = card_data["groups"][group]
        members = [g for g in card_data["gates"] if g["group"] == group]
        lines = []
        for gate in members:
            digits = 0 if gate["unit"] == "count" else 2
            lines.append(f'{esc(gate["label"])}: {num(gate["baseline"], digits)} to '
                         f'<b>{num(gate["candidate"], digits)}</b> {esc(gate["unit"])}')
        tiles.append(f'<div class="tile {esc(status)}"><div class="name">{esc(group)}</div>'
                     f'<div class="row"><div class="score" style="font-size:22px">{esc("N/A" if status == "NA" else status)}'
                     f'</div>{badge(status)}</div><div class="text">{"<br>".join(lines)}</div></div>')
    return f'<div class="tiles">{"".join(tiles)}</div>'


def build(card_data: dict) -> str:
    base, cand = card_data["baseline"], card_data["candidate"]
    verdict = card_data["verdict"]
    head = (
        '<header class="top"><div><h1>Regression Diff Card</h1>'
        f'<div class="meta"><span>baseline <span class="mono">{esc(base["file"])}</span></span>'
        f'<span>candidate <span class="mono">{esc(cand["file"])}</span></span></div>'
        f'<p class="sub" style="margin-top:10px;max-width:760px">{esc(card_data["summary"])}</p></div>'
        f'<div class="verdict">{status_icon("FAIL" if verdict == "NO_DATA" else verdict)}<div>'
        f'<div class="lab">Regression verdict</div>'
        f'<div class="big">{esc(verdict.replace("_", " "))}</div></div></div></header>'
    )
    gate_rows = []
    for gate in card_data["gates"]:
        digits = 0 if gate["unit"] == "count" else 3
        limit = []
        if gate["max"] is not None:
            limit.append(f"at most {gate['max']:g}")
        if gate["max_increase"] is not None:
            limit.append(f"at most {gate['max_increase']:g} worse")
        gate_rows.append([esc(gate["group"]), esc(gate["label"]), num(gate["baseline"], digits),
                          num(gate["candidate"], digits), num(gate["delta"], digits), esc(gate["unit"]),
                          esc(", ".join(limit)), badge(gate["status"]), esc(gate["reason"])])
    compare_rows = []
    for row in card_data["comparison"]:
        delta = "n/a" if row["delta"] is None else f"{row['delta']:+.{row['digits']}f}"
        compare_rows.append([esc(row["label"]), num(row["baseline"], row["digits"]),
                             num(row["candidate"], row["digits"]), delta, esc(row["unit"])])
    side_rows = []
    for name, side in (("Baseline", base), ("Candidate", cand)):
        flight = side.get("flight") or {}
        fault = side.get("fault_window")
        side_rows.append([name, f'<span class="mono">{esc(side["file"])}</span>',
                          f'{side["bytes"] / 1e6:.2f} MB' if side.get("bytes") else "n/a",
                          esc(side.get("firmware") or "unknown"), badge(side["status"]),
                          num(side.get("score"), 1), num(flight.get("air_time_s"), 1),
                          esc(f"{fnum(fault[0], '.1f')} to {fnum(fault[1], '.1f')} s" if fault else "none")])

    charts = []
    limits = card_data["gate_limits"]
    ratio_limit = limits["ekf_max_innovation_ratio"]["max"]
    charts.append(card("Highest innovation test ratio", _overlay(
        card_data, "ekf_max_ratio", "Highest innovation test ratio, baseline and candidate", "innovation test ratio",
        "", include_y=(0.0, ratio_limit * 1.08), limits=[(ratio_limit, f"gate {ratio_limit:g}", "FAIL")]),
        "The largest of the velocity, position, height and compass ratios at each moment."))
    charts.append(card("Altitude", _overlay(card_data, "altitude", "Altitude, baseline and candidate",
                                            "altitude (m)", "m"),
                       "Height above the takeoff point. A failsafe descent shows up as a dip."))
    charts.append(card("Altitude error against target", _overlay(
        card_data, "alt_error", "Altitude error, baseline and candidate", "altitude minus target (m)", "m"),
        "Positive values are overshoot."))
    points = []
    for side in ("baseline", "candidate"):
        for landing in card_data["landings"][side][-1:]:
            if "north_m" in landing:
                points.append({"north_m": landing["north_m"], "east_m": landing["east_m"], "name": side})
    cep = limits["landing_cep_cm"]["max"]
    charts.append(card("Touchdown scatter", landing_scatter(
        points, warn_cm=cep, fail_cm=cep * 3.0, label="Touchdown positions of baseline and candidate"),
        f"The cross is each flight's own landing reference. The ring is the CEP gate ({cep:g} cm)."))

    recovery = card_data.get("fault_recovery") or {}
    recovery_html = ""
    if recovery.get("available"):
        facts = "".join([
            fact("Fault duration", num(recovery.get("fault_duration_s"), 1), "s"),
            fact("Time to failsafe", num(recovery.get("time_to_failsafe_s"), 2), "s"),
            fact("Estimator healthy after", num(recovery.get("estimator_recovery_s"), 2), "s"),
            fact("Failsafe cleared after", num(recovery.get("failsafe_clear_after_fault_end_s"), 2), "s"),
            fact("Recovery time", num(recovery.get("recovery_time_s"), 2), "s"),
            fact("Position drift", num(recovery.get("max_position_drift_m"), 2), "m"),
        ])
        modes = ", ".join(f"{m['mode']} at {fnum(m['t'], '.1f')} s" for m in recovery.get("mode_changes", [])) or "none"
        recovery_html = (f'<h2>Candidate fault and recovery</h2><div class="facts">{facts}</div>'
                         f'<p class="note">Mode changes after the fault began: {esc(modes)}.</p>')

    body = "\n".join([
        head, _gate_tiles(card_data),
        "<h2>Regression gates</h2>",
        '<div class="grid">' + card("Gate results", table(
            ["Group", "Gate", "Baseline", "Candidate", "Change", "Unit", "Limit", "Result", "Why"], gate_rows,
            numeric=(2, 3, 4)), "A gate fails when the candidate breaks its absolute limit or is worse than the "
                                "baseline by more than the allowed margin.", wide=True) + "</div>",
        recovery_html,
        "<h2>Baseline against candidate</h2>", f'<div class="grid">{"".join(charts)}</div>',
        "<h2>All compared metrics</h2>",
        '<div class="grid">' + card("Metric by metric", table(
            ["Metric", "Baseline", "Candidate", "Change", "Unit"], compare_rows, numeric=(1, 2, 3)), wide=True)
        + card("Inputs", table(["Side", "File", "Size", "Firmware", "Health", "Score", "Air time (s)", "Fault window"],
                               side_rows, numeric=(5, 6)), wide=True) + "</div>",
        f'<footer>Generated by flight-time-machine {esc(card_data["generator"]["version"])}, schema '
        f'{esc(card_data["schema"])}. This file is self-contained: it loads nothing from the network.</footer>',
    ])
    return page(f"Regression Diff Card: {base['file']} against {cand['file']}", body)


def write(card_data: dict, path: str | Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(build(card_data), encoding="utf-8", newline="\n")
    return path
