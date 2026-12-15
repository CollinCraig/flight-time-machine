"""The Flight Health Report: one offline HTML file built from an Analysis."""
from __future__ import annotations

from pathlib import Path

import numpy as np

from ..ingest.model import window
from ..scorecard import Analysis
from .page import _real, badge, card, esc, fact, fnum, num, page, scaled, table
from .svg import Series, landing_scatter, line_chart, status_icon, xy_chart

SUBSYSTEM_ORDER = ("vibration", "estimator", "battery", "tracking", "landing", "companion")


def _tiles(scorecard: dict) -> str:
    tiles = []
    for name in SUBSYSTEM_ORDER:
        sub = scorecard["subsystems"][name]
        score = f'{sub["score"]:.0f}<small> / 100</small>' if sub["score"] is not None else "<small>not scored</small>"
        tiles.append(f'<div class="tile {esc(sub["status"])}"><div class="name">{esc(sub["title"])}</div>'
                     f'<div class="row"><div class="score">{score}</div>{badge(sub["status"])}</div>'
                     f'<div class="text">{esc(sub["summary"])}</div></div>')
    return f'<div class="tiles">{"".join(tiles)}</div>'


def _checks_table(scorecard: dict, names=SUBSYSTEM_ORDER) -> str:
    rows = []
    for name in names:
        sub = scorecard["subsystems"][name]
        for check in sub["checks"]:
            rows.append([esc(sub["title"]), esc(check["label"]),
                         num(check["value"], 3 if check["unit"] not in ("count", "%") else 1),
                         esc(check["unit"]), num(check["warn"], 2), num(check["fail"], 2),
                         esc(check["direction"]), badge(check["status"])])
    return table(["Subsystem", "Check", "Value", "Unit", "Warn at", "Fail at", "Direction", "Status"], rows,
                 numeric=(2, 4, 5))


def _bands(scorecard: dict) -> list[tuple[float, float, str]]:
    fault = scorecard.get("fault_window")
    if not fault or len(fault) != 2 or _real(fault[0]) is None or _real(fault[1]) is None:
        return []
    return [(fault[0], fault[1], "fault window")]


def _span(analysis: Analysis) -> tuple[float, float]:
    flight = analysis.flight
    if flight is None:
        return analysis.log.t_start, analysis.log.t_end
    return flight.t_arm - 2.0, flight.t_disarm + 2.0


def _clip(stream, span):
    return window(stream, span[0], span[1])


def _vibration(analysis: Analysis) -> str:
    log, metrics = analysis.log, analysis.scorecard["metrics"]["vibration"]
    if not metrics.get("available"):
        return f'<p class="empty">{esc(metrics.get("reason", "not available"))}</p>'
    span, bands = _span(analysis), _bands(analysis.scorecard)
    cards = []
    for imu_name, spectra in list(analysis.spectra.items())[:2]:
        entry = next((e for e in metrics["imus"] if f"imu{e['imu']}" == imu_name), None)
        series = [Series(f"{axis.upper()} axis", spectra[axis][0], spectra[axis][1], i, "m/s^2")
                  for i, axis in enumerate("xyz") if axis in spectra and len(spectra[axis][0])]
        subtitle = "Hann-windowed Welch amplitude spectrum of the raw accelerometer, in flight."
        if entry:
            subtitle += f" Sampled at {fnum(entry['sample_rate_hz'], '.0f')} Hz, so it reaches {fnum(entry['nyquist_hz'], '.0f')} Hz."
        body = line_chart(series, label=f"Accelerometer spectrum of IMU {imu_name[3:]}", x_label="frequency (Hz)",
                          y_label="amplitude (m/s^2)")
        if entry and entry.get("note"):
            body += f'<p class="note">{esc(entry["note"])}</p>'
        cards.append(card(f"Accelerometer spectrum, IMU {imu_name[3:]}", body, subtitle))
    vibes = log.instances("vibe")
    if vibes:
        data = _clip(log.streams[vibes[0]], span)
        series = [Series(f"{axis.upper()} axis", data["t"], data[axis], i, "m/s^2") for i, axis in enumerate("xyz")]
        cards.append(card(f"Vibration level over time, IMU {vibes[0][4:]}",
                          line_chart(series, label="Vibration level over time", y_label="level (m/s^2)", bands=bands),
                          "The autopilot's own vibration estimate. Time is seconds since boot."))
    rows = []
    for entry in metrics["imus"]:
        clip = next((v["clip_count"] for v in metrics.get("vibe", []) if v["imu"] == entry["imu"]), None)
        for axis in "xyz":
            peaks = entry["peaks"].get(axis) or []
            top = peaks[0] if peaks else None
            rows.append([f"IMU {entry['imu']}", axis.upper(), num(entry["sample_rate_hz"], 0),
                         num(entry["rms_ms2"][axis], 3), num(top["freq_hz"], 1) if top else "n/a",
                         num(top["amp_ms2"], 4) if top else "n/a",
                         esc(", ".join(f"{fnum(p['freq_hz'], '.0f')} Hz" for p in peaks[1:]) or "none"),
                         num(clip, 0) if clip is not None else num(entry["saturated_samples"], 0)])
    cards.append(card("Vibration by axis", table(
        ["IMU", "Axis", "Rate (Hz)", "AC RMS (m/s^2)", "Peak (Hz)", "Peak amp (m/s^2)", "Other lines", "Clips"],
        rows, numeric=(2, 3, 4, 5, 7)), f"Clip counts come from {metrics.get('clip_source', 'the log')}.", wide=True))
    return f'<div class="grid">{"".join(cards)}</div>'


def _estimator(analysis: Analysis) -> str:
    log, metrics = analysis.log, analysis.scorecard["metrics"]["estimator"]
    if not metrics.get("available"):
        return f'<p class="empty">{esc(metrics.get("reason", "not available"))}</p>'
    levels = analysis.scorecard["thresholds"]["estimator"]["innovation_ratio"]
    data = _clip(log.streams["ekf"], _span(analysis))
    names = [("vel", "velocity"), ("pos", "position"), ("hgt", "height"), ("mag", "compass")]
    series = [Series(label, data["t"], data[key], i, "") for i, (key, label) in enumerate(names) if key in data]
    chart = line_chart(series, label="Estimator innovation test ratios", y_label="innovation test ratio",
                       bands=_bands(analysis.scorecard), include_y=(0.0, levels["fail"] * 1.08),
                       limits=[(levels["warn"], f"warn {levels['warn']:g}", "WARN"),
                               (levels["fail"], f"reject {levels['fail']:g}", "FAIL")], width=1320, height=300)
    rows = [[esc(r["label"].capitalize()), num(r["max"], 3), num(r["t_max"], 1), num(r["mean"], 4), num(r["p95"], 3),
             num(r["breaches_above_warn"], 0), num(r["seconds_above_warn"], 2), num(r["breaches_above_fail"], 0),
             num(r["seconds_above_fail"], 2)] for r in metrics["ratios"].values()]
    facts = "".join([
        fact("Estimator", metrics["estimator"] or "unknown"),
        fact("Max ratio", f"{fnum(metrics['max_ratio'], '.3f')}"),
        fact("Lane switches", str(metrics["lane_switches"])),
        fact("EKF failsafes", str(metrics["ekf_failsafe_count"])),
        fact("Position lost", num(metrics.get("position_lost_s"), 2), "s airborne"),
    ])
    cards = [
        card("Innovation test ratios", chart,
             "A ratio of 1.0 is where the filter rejects the measurement. Lower is healthier.", wide=True),
        card("Innovation statistics while armed", table(
            ["Channel", "Max", "At (s)", "Mean", "p95", "Warn breaches", "Seconds above warn", "Reject breaches",
             "Seconds above reject"], rows, numeric=(1, 2, 3, 4, 5, 6, 7, 8)), wide=True),
    ]
    return f'<div class="facts">{facts}</div><div class="grid" style="margin-top:14px">{"".join(cards)}</div>'


def _battery(analysis: Analysis) -> str:
    log, metrics = analysis.log, analysis.scorecard["metrics"]["battery"]
    if not metrics.get("available"):
        return f'<p class="empty">{esc(metrics.get("reason", "not available"))}</p>'
    span, bands = _span(analysis), _bands(analysis.scorecard)
    data = _clip(log.streams["batt"], span)
    limits = metrics["thresholds"]
    cells = metrics["cells"]
    cards = [card("Pack voltage", line_chart(
        [Series("voltage", data["t"], data["volt"], 0, "V")], label="Pack voltage over time", y_label="voltage (V)",
        bands=bands, limits=[(limits["min_cell_v"]["warn"] * cells, f"warn {limits['min_cell_v']['warn'] * cells:.1f} V",
                              "WARN")]),
        f"Lowest {fnum(metrics['v_min'], '.2f')} V at {fnum(metrics['t_v_min'], '.1f')} s.")]
    if metrics.get("has_current"):
        cards.append(card("Pack current", line_chart(
            [Series("current", data["t"], data["curr"], 1, "A")], label="Pack current over time",
            y_label="current (A)", bands=bands), f"Peak {fnum(metrics['peak_current_a'], '.1f')} A, "
                                                 f"{fnum(metrics['consumed_mah'], '.0f')} mAh consumed."))
        fit_info = metrics.get("ir_fit")
        if (_real(metrics.get("ir_mohm")) is not None and fit_info
                and _real(fit_info.get("soc_slope_v_per_mah")) is not None and _real(fit_info.get("v0")) is not None):
            flight = analysis.flight
            armed = window(log.streams["batt"], flight.t_arm, flight.t_disarm) if flight else data
            mah = np.nan_to_num(armed["mah"], nan=0.0)
            corrected = armed["volt"] + fit_info["soc_slope_v_per_mah"] * (mah - (mah[0] if len(mah) else 0.0))
            bins = [b for b in metrics.get("ir_bins") or []
                    if _real(b.get("current_a")) is not None and _real(b.get("voltage_v")) is not None]
            slope = -metrics["ir_mohm"] / 1000.0
            if bins:
                intercept = (float(np.mean([b["voltage_v"] for b in bins]))
                             - slope * float(np.mean([b["current_a"] for b in bins])))
            else:
                intercept = fit_info["v0"]
            markers = [(b["current_a"], b["voltage_v"], f"{fnum(b['current_a'], '.1f')} A: {fnum(b['voltage_v'], '.3f')} V "
                        f"({b['samples']} samples)") for b in bins]
            cards.append(card("Voltage against current (dV/dI)", xy_chart(
                armed["curr"], corrected, label="Voltage against current", x_label="current (A)",
                y_label="voltage, charge-corrected (V)", fit=(slope, intercept), markers=markers,
                fit_name=f"{fnum(metrics['ir_mohm'], '.1f')} mOhm"),
                "The slope of this cloud is the pack internal resistance. The slow fall with consumed charge "
                "is removed first."))
    methods = metrics.get("ir_methods_mohm") or {}
    rows = [
        ["Profile", esc(f"{metrics['profile']} ({metrics['chemistry']}, {cells}S, cells {metrics['cells_source']})")],
        ["Internal resistance (headline)", num(metrics.get("ir_mohm"), 2, "mOhm")
         + (f" ({fnum(metrics['ir_mohm_per_cell'], '.2f')} mOhm per cell)" if metrics.get("ir_mohm_per_cell") else "")],
        ["By method", esc(", ".join(f"{k.replace('_', ' ')} {v:.2f} mOhm" for k, v in methods.items() if v is not None)
                          or "n/a")],
        ["Estimate quality", esc(f"{metrics.get('ir_quality', 'n/a')}"
                                 + (f", regression r2 {fnum(metrics['ir_regression_r2'], '.3f')}"
                                    if "ir_regression_r2" in metrics else ""))],
        ["Autopilot's own resistance estimate", num(metrics.get("autopilot_ir_mohm"), 2, "mOhm")],
        ["Resting voltage", num(metrics.get("v_rest"), 3, "V") + esc(f" ({metrics.get('v_rest_source', '')})")],
        ["Voltage at the top 5 percent of current", num(metrics.get("v_loaded"), 3, "V")],
        ["Sag, resting to lowest loaded", num(metrics.get("sag_v"), 3, "V")
         + (f" ({fnum(metrics['sag_pct'], '.1f')} %)" if metrics.get("sag_pct") is not None else "")],
        ["Lowest pack and cell voltage", f"{fnum(metrics['v_min'], '.3f')} V, {fnum(metrics['min_cell_v'], '.3f')} V per cell"],
        ["Peak and mean current", f"{num(metrics.get('peak_current_a'), 2, 'A')}, "
                                  f"{num(metrics.get('mean_current_a'), 2, 'A')}"],
        ["Charge consumed", num(metrics.get("consumed_mah"), 1, "mAh")
         + (f" ({fnum(metrics['usage_pct'], '.1f')} % of {fnum(metrics['capacity_mah'], '.0f')} mAh)" if "usage_pct" in metrics else "")],
        ["Limits for this profile", esc(f"IR warn {limits['pack_ir_mohm']['warn']:g} / fail "
                                        f"{limits['pack_ir_mohm']['fail']:g} mOhm, sag warn {limits['sag_v']['warn']:g} "
                                        f"/ fail {limits['sag_v']['fail']:g} V, cell warn "
                                        f"{limits['min_cell_v']['warn']:g} / fail {limits['min_cell_v']['fail']:g} V")],
    ]
    body = table(["Quantity", "Value"], rows)
    for text in metrics.get("notes") or []:
        body += f'<p class="note">{esc(text)}</p>'
    cards.append(card("Battery numbers", body, analysis.scorecard["battery_profile"]["description"], wide=True))
    return f'<div class="grid">{"".join(cards)}</div>'


def _tracking(analysis: Analysis) -> str:
    log, metrics = analysis.log, analysis.scorecard["metrics"]["tracking"]
    if not metrics.get("available"):
        return f'<p class="empty">{esc(metrics.get("reason", "not available"))}</p>'
    span, bands = _span(analysis), _bands(analysis.scorecard)
    cards = []
    att = log.get("att")
    if att is not None:
        data = _clip(att, span)
        for axis in ("roll", "pitch"):
            if f"{axis}_rmse_deg" not in metrics:
                continue
            series = [Series("actual", data["t"], data[axis], 0, "deg"),
                      Series("target", data["t"], data[f"des_{axis}"], 1, "deg")]
            cards.append(card(f"{axis.capitalize()} tracking", line_chart(
                series, label=f"{axis} actual against target", y_label=f"{axis} (deg)", bands=bands, height=220),
                f"RMSE {fnum(metrics[axis + '_rmse_deg'], '.2f')} deg, largest error "
                f"{fnum(metrics[axis + '_max_err_deg'], '.2f')} deg."))
        if "yaw_rmse_deg" in metrics:
            error = (data["yaw"] - data["des_yaw"] + 180.0) % 360.0 - 180.0
            cards.append(card("Yaw error", line_chart(
                [Series("yaw error", data["t"], error, 0, "deg")], label="Yaw error over time",
                y_label="yaw error (deg)", bands=bands, height=220),
                f"RMSE {fnum(metrics['yaw_rmse_deg'], '.2f')} deg, largest error {fnum(metrics['yaw_max_err_deg'], '.2f')} deg. "
                "Shown as an error because yaw wraps at 360 deg."))
    alt = log.get("alt")
    if alt is not None and "alt_rmse_m" in metrics:
        data = _clip(alt, span)
        series = [Series("actual", data["t"], data["alt"], 0, "m"), Series("target", data["t"], data["des_alt"], 1, "m")]
        cards.append(card("Altitude tracking", line_chart(
            series, label="Altitude actual against target", y_label="altitude (m)", bands=bands, height=220),
            f"RMSE {fnum(metrics['alt_rmse_m'], '.3f')} m, overshoot {fnum(metrics['alt_overshoot_m'], '.3f')} m, "
            f"peak {fnum(metrics['max_alt_m'], '.2f')} m."))
    return f'<div class="grid">{"".join(cards)}</div>'


def _landing(analysis: Analysis) -> str:
    metrics = analysis.scorecard["metrics"]["landing"]
    if not metrics.get("available"):
        return f'<p class="empty">{esc(metrics.get("reason", "not available"))}</p>'
    levels = analysis.scorecard["thresholds"]["landing"]["cep50_cm"]
    points, rows = [], []
    for i, landing in enumerate(metrics["landings"], 1):
        for name, error in landing["errors"].items():
            rows.append([f"Landing {i}", esc(name.replace("_", " ")), num(error["radial_cm"], 1),
                         num(scaled(error["north_m"], 100.0), 1), num(scaled(error["east_m"], 100.0), 1),
                         esc(error["note"]),
                         "scored" if name == landing.get("reference") else ""])
        if "north_m" in landing:
            label = f"landing {i}" if len(metrics["landings"]) > 1 else "touchdown"
            points.append({"north_m": landing["north_m"], "east_m": landing["east_m"], "name": label})
    scatter = landing_scatter(points[:3], warn_cm=levels["warn"], fail_cm=levels["fail"],
                              label="Touchdown position relative to the reference")
    facts = "".join([
        fact("CEP50", f"{fnum(metrics['cep50_cm'], '.1f')}", "cm"),
        fact("Reference", str(metrics["reference"]).replace("_", " ")),
        fact("Landings", str(metrics["landing_count"])),
        fact("Touchdown speed", num(metrics.get("touchdown_speed_ms"), 2), "m/s"),
    ])
    cards = [card("Touchdown scatter", scatter, "The cross is the reference point. " + metrics["note"] + "."),
             card("Touchdown error by reference", table(
                 ["Landing", "Reference", "Radial (cm)", "North (cm)", "East (cm)", "Meaning", ""], rows,
                 numeric=(2, 3, 4)))]
    return f'<div class="facts">{facts}</div><div class="grid" style="margin-top:14px">{"".join(cards)}</div>'


def _companion(analysis: Analysis) -> str:
    metrics = analysis.scorecard["metrics"]["companion"]
    if not metrics.get("available"):
        return ""
    keys = [("records", "Records", 0, ""), ("sync_method", "Sync method", 0, ""),
            ("sync_pairs", "Timestamp pairs used", 0, ""), ("sync_pairs_rejected", "Pairs rejected", 0, ""),
            ("sync_jitter_ms", "Sync residual jitter", 3, "ms"), ("sync_max_residual_ms", "Largest residual", 3, "ms"),
            ("clock_drift_ppm", "Clock drift", 1, "ppm"), ("clock_offset_s", "Clock offset", 4, "s"),
            ("overlap_with_log_s", "Overlap with the flight log", 1, "s"), ("frame_count", "Frames", 0, ""),
            ("frame_rate_hz", "Frame rate", 2, "Hz"), ("frame_interval_jitter_ms", "Frame interval jitter", 2, "ms"),
            ("dropped_frames", "Dropped frames", 0, ""), ("dropped_frame_pct", "Dropped frames", 2, "%"),
            ("latency_mean_ms", "Latency, mean", 1, "ms"), ("latency_p95_ms", "Latency, p95", 1, "ms"),
            ("latency_max_ms", "Latency, max", 1, "ms"), ("detection_count", "Detections", 0, ""),
            ("detection_rate_pct", "Detection rate", 1, "%")]
    rows = [[esc(label), num(metrics[key], digits, unit)] for key, label, digits, unit in keys
            if metrics.get(key) is not None]
    offsets = metrics.get("target_offset_m")
    if offsets:
        rows.append(["Target offset, mean / max / last",
                     f"{fnum(offsets['mean'], '.3f')} / {fnum(offsets['max'], '.3f')} / {fnum(offsets['last'], '.3f')} m"])
    body = table(["Quantity", "Value"], rows)
    if metrics.get("reason"):
        body += f'<p class="note">{esc(metrics["reason"])}</p>'
    return (f'<h2>{status_icon(analysis.scorecard["subsystems"]["companion"]["status"])}Companion timeline</h2>'
            f'<div class="grid">{card("Sync quality and vision pipeline", body, wide=True)}</div>')


def _recovery(analysis: Analysis) -> str:
    metrics = analysis.scorecard["metrics"]["fault_recovery"]
    if not metrics.get("available"):
        return ""
    rows = [
        ["Fault window", f"{fnum(metrics['fault_start_s'], '.2f')} s to {fnum(metrics['fault_end_s'], '.2f')} s "
                         f"({fnum(metrics['fault_duration_s'], '.2f')} s)"],
        ["Recovered", "yes" if metrics["recovered"] else "no"],
        ["Recovery time after the fault cleared", num(metrics.get("recovery_time_s"), 2, "s")],
        ["Estimator healthy again after", num(metrics.get("estimator_recovery_s"), 2, "s")],
        ["Failsafe cleared after", num(metrics.get("failsafe_clear_after_fault_end_s"), 2, "s")],
        ["Time from fault onset to failsafe", num(metrics.get("time_to_failsafe_s"), 2, "s")],
        ["Unhealthy time during the fault", num(metrics.get("unhealthy_s_during_fault"), 2, "s")],
        ["Largest position drift against simulator truth", num(metrics.get("max_position_drift_m"), 2, "m")],
        ["Failsafes", esc(", ".join(f"{f['detail']} at {fnum(f['t'], '.1f')} s" for f in metrics.get("failsafes", [])) or "none")],
        ["Mode changes", esc(", ".join(f"{m['mode']} at {fnum(m['t'], '.1f')} s" for m in metrics.get("mode_changes", []))
                             or "none")],
    ]
    return ('<h2>Fault and recovery</h2><div class="grid">'
            + card("What the fault did", table(["Quantity", "Value"], rows),
                   "The window comes from the simulator parameter records in the log, or from --fault-window.",
                   wide=True) + "</div>")


def _events(scorecard: dict) -> str:
    rows = [[num(e["t"], 2), esc(e["kind"].replace("_", " ")), esc(e["detail"]),
             esc("" if e["code"] is None else f"{e['code']:g}")] for e in scorecard["events"]]
    texts = [[num(e["t"], 2), esc(e["detail"])] for e in scorecard["messages"]]
    return ('<div class="grid">'
            + card("Events", table(["Time (s)", "Event", "Detail", "Code"], rows, numeric=(0,)))
            + card("Autopilot messages (latest)", table(["Time (s)", "Message"], texts, numeric=(0,))) + "</div>")


def build(analysis: Analysis) -> str:
    sc = analysis.scorecard
    log_info = sc["log"]
    flight = sc.get("flight")
    title = f"Flight Health Report: {log_info['file']}"
    score = f"{sc['score']:.0f}" if sc["score"] is not None else "n/a"
    size = f"{log_info['bytes'] / 1e6:.2f} MB" if log_info.get("bytes") else "unknown size"
    head = (
        '<header class="top"><div>'
        f'<h1>Flight Health Report</h1><div class="mono">{esc(log_info["file"])}</div>'
        f'<div class="meta"><span>{esc(log_info["autopilot"])}</span><span>{esc(log_info["firmware"] or "firmware unknown")}'
        f'</span><span>{size}</span><span>log span {fnum(log_info["duration_s"], ".1f")} s</span>'
        f'<span>{sc["flight_count"]} flight(s)</span></div></div>'
        f'<div class="verdict">{status_icon(sc["status"])}<div><div class="lab">Overall</div>'
        f'<div class="big">{esc(sc["status"])}</div></div><div style="margin-left:auto;text-align:right">'
        f'<div class="lab">Score</div><div class="big">{score}</div></div></div></header>'
    )
    facts = ""
    if flight:
        facts = '<div class="facts">' + "".join([
            fact("Armed", f"{fnum(flight['t_arm'], '.1f')}", "s"), fact("Takeoff", f"{fnum(flight['t_takeoff'], '.1f')}", "s"),
            fact("Touchdown", f"{fnum(flight['t_touchdown'], '.1f')}", "s"), fact("Air time", f"{fnum(flight['air_time_s'], '.1f')}", "s"),
            fact("Max altitude", f"{fnum(flight['max_alt_m'], '.1f')}", "m"),
            fact("Fault window", f"{fnum(sc['fault_window'][0], '.1f')} to {fnum(sc['fault_window'][1], '.1f')}" if sc.get("fault_window")
                 else "none", "s" if sc.get("fault_window") else ""),
        ]) + "</div>"
    sections = [
        head, _tiles(sc), facts,
        f'<h2>{status_icon(sc["subsystems"]["vibration"]["status"])}IMU vibration</h2>', _vibration(analysis),
        f'<h2>{status_icon(sc["subsystems"]["estimator"]["status"])}Estimator health</h2>', _estimator(analysis),
        f'<h2>{status_icon(sc["subsystems"]["battery"]["status"])}Battery</h2>', _battery(analysis),
        f'<h2>{status_icon(sc["subsystems"]["tracking"]["status"])}Control tracking</h2>', _tracking(analysis),
        f'<h2>{status_icon(sc["subsystems"]["landing"]["status"])}Landing accuracy</h2>', _landing(analysis),
        _companion(analysis), _recovery(analysis),
        "<h2>All checks</h2>", '<div class="grid">' + card("Every graded check with its limits", _checks_table(sc),
                                                           wide=True) + "</div>",
        "<h2>Timeline</h2>", _events(sc),
        f'<footer>Generated by flight-time-machine {esc(sc["generator"]["version"])}, schema {esc(sc["schema"])}. '
        f'Times are seconds on the autopilot boot clock. Log SHA-256 <span class="mono">'
        f'{esc(log_info.get("sha256") or "n/a")}</span>. This file is self-contained: it loads nothing from the '
        'network.</footer>',
    ]
    return page(title, "\n".join(s for s in sections if s))


def write(analysis: Analysis, path: str | Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(build(analysis), encoding="utf-8", newline="\n")
    return path
