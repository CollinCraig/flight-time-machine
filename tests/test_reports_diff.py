"""HTML reports (offline, inline SVG) and regression diff cards."""
from __future__ import annotations

import copy
import html.parser
import json
import re

import numpy as np
import pytest

from flight_time_machine import diff
from flight_time_machine.report import diffcard, flight, svg
from flight_time_machine.report.page import page
from flight_time_machine.scorecard import AnalyzeOptions, write_json

VOID = {"meta", "br", "hr", "img", "input", "link", "line", "circle", "polyline", "rect", "path", "ellipse",
        "polygon", "use", "stop"}


def test_batch_reloads_changed_inputs(tmp_path, sitl_fixture, sitl_analysis, monkeypatch):
    base = tmp_path / "base.bin"
    base.write_bytes(sitl_fixture.read_bytes())
    candidate = write_json(sitl_analysis.scorecard, tmp_path / "candidate.json")
    thresholds = tmp_path / "limits.json"
    gates = tmp_path / "gates.json"
    thresholds.write_bytes(b"{}")
    gates.write_bytes(b"{}")
    options = AnalyzeOptions(thresholds_path=str(thresholds))
    calls = []
    original = diff.load_side

    def counted(path, options):
        calls.append(path)
        return original(path, options)

    monkeypatch.setattr(diff, "load_side", counted)
    cards = diff.compare_many(base, [candidate] * 8, options, gates)

    def check_fresh():
        calls.clear()
        card = next(cards)
        assert calls == [base, candidate]
        assert card == diff.compare(original(base, options), original(candidate, options), diff.load_gates(gates))
        return card

    check_fresh()
    sidecar = base.with_suffix(".run.json")
    sidecar.write_bytes(b'{"fault_window":{"start":52,"end":56}}')
    assert check_fresh()["baseline"]["fault_window"] == [52, 56]
    sidecar.write_bytes(b'{"fault_window":{"start":54,"end":58}}')
    assert check_fresh()["baseline"]["fault_window"] == [54, 58]
    options.fault_window = (55, 60)
    assert check_fresh()["baseline"]["fault_window"] == [55, 60]
    thresholds.write_bytes(b'{"tracking":{"yaw_rmse_deg":{"warn":0.1,"fail":0.2}}}')
    assert check_fresh()["baseline"]["status"] == "FAIL"
    gates.write_bytes(b'{"landing_cep_cm":{"max":0.5}}')
    assert check_fresh()["verdict"] == "FAIL"
    data = sitl_fixture.read_bytes()
    base.write_bytes(data[:data.index(b"\xa3\x95", int(len(data) * .94))])
    assert check_fresh()["baseline"]["bytes"] < len(data)
    base.unlink()
    with pytest.raises(diff.DiffError, match="file not found"):
        next(cards)


def test_batch_rechecks_json_and_rejects_mid_comparison_changes(tmp_path, sitl_analysis, monkeypatch):
    base = write_json(sitl_analysis.scorecard, tmp_path / "base.json")
    candidate = write_json(sitl_analysis.scorecard, tmp_path / "candidate.json")
    cards = diff.compare_many(base, [candidate] * 4, AnalyzeOptions())
    first = next(cards)
    write_json({**sitl_analysis.scorecard, "score": 12}, base)
    assert next(cards)["baseline"]["score"] == 12 != first["baseline"]["score"]
    write_json({**sitl_analysis.scorecard, "score": 34}, candidate)
    assert next(cards)["candidate"]["score"] == 34
    original = diff.load_side

    def replace_during_read(path, options):
        side = original(path, options)
        base.write_bytes(b"{}")
        return side

    monkeypatch.setattr(diff, "load_side", replace_during_read)
    with pytest.raises(diff.DiffError, match="changed during analysis"):
        next(cards)


class Checker(html.parser.HTMLParser):
    """Counts tags, checks nesting, and collects every attribute that could reach the network."""

    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.stack, self.counts, self.remote, self.errors = [], {}, [], []
        self.text = []

    def handle_starttag(self, tag, attrs):
        self.counts[tag] = self.counts.get(tag, 0) + 1
        for name, value in attrs:
            if name in ("src", "href", "xlink:href", "action", "data", "poster", "srcset") and value:
                self.remote.append((tag, name, value))
            if name == "style" and value and "url(" in value:
                self.remote.append((tag, name, value))
        if tag not in VOID:
            self.stack.append(tag)

    def handle_startendtag(self, tag, attrs):
        self.counts[tag] = self.counts.get(tag, 0) + 1

    def handle_endtag(self, tag):
        if tag in VOID:
            return
        if not self.stack or self.stack[-1] != tag:
            self.errors.append(f"unexpected </{tag}> inside {self.stack[-3:]}")
        else:
            self.stack.pop()

    def handle_data(self, data):
        self.text.append(data)


def check_offline(document: str) -> Checker:
    """Assert that a report is one self-contained file, and return the parse for further checks."""
    checker = Checker()
    checker.feed(document)
    checker.close()
    assert checker.errors == [] and checker.stack == [], (checker.errors[:3], checker.stack)
    assert document.lstrip().lower().startswith("<!doctype html>")
    assert checker.remote == [], f"the report references outside resources: {checker.remote[:3]}"
    for forbidden in ("http://", "https://", "//cdn", "@import", "url(", "<link", "<iframe", "<object", "<embed",
                      "<img", "@font-face", "fetch(", "XMLHttpRequest", "WebSocket", "import(", "sendBeacon"):
        assert forbidden not in document, f"found {forbidden!r} in the report"
    assert not re.search(r"<script[^>]*\bsrc\s*=", document)
    assert checker.counts.get("script", 0) == 1 and checker.counts.get("style", 0) == 1
    assert 'name="viewport"' in document and "width=device-width" in document
    assert "@media" in document                               # responsive rules for tablet and phone widths
    assert chr(0x2014) not in document
    return checker


# ---- charts ---------------------------------------------------------------------------------------
def test_nice_ticks_and_number_format():
    assert svg.nice_ticks(0.0, 1.0) == pytest.approx([0.0, 0.2, 0.4, 0.6, 0.8, 1.0])
    ticks = svg.nice_ticks(13.2, 16.9)
    assert ticks[0] <= 13.2 + 1.0 and ticks[-1] >= 16.9 - 1.0 and len(ticks) <= 9
    assert all(b > a for a, b in zip(ticks, ticks[1:]))
    assert svg.nice_ticks(5.0, 5.0)                           # a flat signal still gets an axis
    assert svg.fmt(0.0) == "0" and svg.fmt(1500.0) in ("1500", "1.5k") and svg.fmt(0.25) == "0.25"


def test_decimation_keeps_the_extremes():
    x = np.arange(100000, dtype=float)
    y = np.zeros(len(x))
    y[54321], y[777] = 9.0, -4.0
    dx, dy = svg.decimate(x, y, 800)
    assert len(dx) <= 1700 and dy.max() == 9.0 and dy.min() == -4.0
    assert np.all(np.diff(dx) >= 0)
    same_x, same_y = svg.decimate(x[:100], y[:100], 800)
    assert len(same_x) == 100


def test_line_chart_markup():
    t = np.linspace(0.0, 10.0, 200)
    chart = svg.line_chart([svg.Series("roll", t, np.sin(t), 0, "deg"), svg.Series("target", t, np.cos(t), 1, "deg")],
                           label="Roll <test> & target", y_label="deg", bands=[(2.0, 4.0, "fault window")],
                           limits=[(0.9, "warn 0.9", "WARN")])
    assert chart.count("<polyline") == 2 and 'class="legend"' in chart
    assert 'aria-label="Roll &lt;test&gt; &amp; target"' in chart            # text is escaped
    assert "fault window" in chart and "warn 0.9" in chart
    assert "stroke-dasharray" in chart                         # the second series differs by more than colour
    assert "xmlns" not in chart and "href" not in chart
    one = svg.line_chart([svg.Series("only", t, t, 0, "m")], label="one series")
    assert 'class="legend"' not in one                         # a single series needs no legend
    wide = svg.line_chart([svg.Series("only", t, t, 0, "m")], label="wide", width=1320)
    assert 'viewBox="0 0 1320 ' in wide
    assert "No data" in svg.line_chart([svg.Series("empty", np.array([]), np.array([]), 0, "")], label="empty")
    nan = svg.line_chart([svg.Series("gaps", t, np.where(t > 5, np.nan, t), 0, "")], label="gaps")
    assert "nan" not in nan.lower().replace("aria", "")


def test_landing_scatter_and_icons():
    chart = svg.landing_scatter([{"north_m": 0.12, "east_m": -0.05, "name": "touchdown"}], warn_cm=100.0,
                                fail_cm=300.0, label="Touchdown")
    assert chart.count("<circle") >= 3 and "touchdown" in chart
    far = svg.landing_scatter([{"north_m": 9.0, "east_m": 4.0, "name": "far"}], warn_cm=100.0, fail_cm=300.0,
                              label="far")
    assert "far" in far                                        # a miss outside the rings is still drawn
    for status in ("PASS", "WARN", "FAIL", "NA"):
        assert svg.status_icon(status).startswith("<svg")


def test_page_shell_is_self_contained():
    document = page("Title <x>", "<p>body</p>")
    checker = check_offline(document)
    assert "<title>Title &lt;x&gt;</title>" in document
    assert checker.counts["script"] == 1


# ---- flight report --------------------------------------------------------------------------------
def test_flight_report_for_a_real_log(sitl_analysis, tmp_path):
    out = flight.write(sitl_analysis, tmp_path / "nested" / "report.html")
    document = out.read_text(encoding="utf-8")
    checker = check_offline(document)
    assert checker.counts["svg"] >= 14 and checker.counts["polyline"] >= 15
    assert checker.counts["table"] >= 5
    text = " ".join(" ".join(checker.text).split())
    card = sitl_analysis.scorecard
    for needle in ("Flight Health Report", "sitl_hover.bin", "ArduCopter V4.8.0-dev", "IMU vibration",
                   "Estimator health", "Battery", "Control tracking", "Landing accuracy", "Companion sync",
                   "EKF3", "lipo-4s", "PASS"):
        assert needle in text, needle
    # The numbers in the page are the numbers in the scorecard.
    battery = card["metrics"]["battery"]
    assert f"{battery['ir_mohm']:.2f} mOhm" in text
    assert f"{card['metrics']['landing']['cep50_cm']:.1f}" in text
    assert f"{card['metrics']['tracking']['alt_rmse_m']:.3f}" in text
    assert f"{card['score']:.0f}" in text
    assert 150_000 < len(document) < 1_500_000
    points = re.findall(r'points="([^"]+)"', document)
    assert all(re.fullmatch(r"[-0-9. ,]+", p) for p in points)                # no NaN or inf in any path


def test_flight_report_handles_missing_subsystems():
    from flight_time_machine.ingest.model import FlightLog
    from flight_time_machine.scorecard import analyze_log
    document = flight.build(analyze_log(FlightLog(path="empty.bin", autopilot="ardupilot")))
    check_offline(document)
    assert "empty.bin" in document and "N/A" in document


# ---- diff cards -----------------------------------------------------------------------------------
@pytest.fixture()
def baseline(sitl_analysis):
    return copy.deepcopy(sitl_analysis.scorecard)


def _regressed(baseline: dict) -> dict:
    """The baseline flight with a GPS loss written into its numbers."""
    candidate = copy.deepcopy(baseline)
    candidate["log"]["file"] = "candidate.bin"
    flight_info = candidate["flight"]
    start = flight_info["t_takeoff"] + 8.0
    candidate["fault_window"] = [start, start + 6.0]
    metrics = candidate["metrics"]
    metrics["estimator"].update(max_ratio=1.8, ekf_failsafe_count=1, position_lost_s=4.2)
    metrics["tracking"]["alt_overshoot_m"] = metrics["tracking"]["alt_overshoot_m"] + 0.8
    metrics["landing"]["cep50_cm"] = 240.0
    metrics["fault_recovery"] = {
        "available": True, "recovered": True, "fault_start_s": start, "fault_end_s": start + 6.0,
        "fault_duration_s": 6.0, "recovery_time_s": 14.5, "estimator_recovery_s": 3.0,
        "failsafe_clear_after_fault_end_s": 14.5, "time_to_failsafe_s": 2.0, "max_position_drift_m": 3.1,
        "mode_changes": [{"t": start + 2.0, "mode": "LAND"}]}
    candidate["status"], candidate["score"] = "FAIL", 0.0
    return candidate


def test_identical_flights_pass_every_gate(baseline):
    card = diff.compare(baseline, copy.deepcopy(baseline))
    assert card["schema"] == diff.SCHEMA and card["verdict"] == "PASS"
    assert card["groups"] == {"EKF stability": "PASS", "Recovery time": "NA", "Altitude overshoot": "PASS",
                              "Landing CEP": "PASS"}
    assert all(gate["delta"] in (0, 0.0, None) for gate in card["gates"])
    assert "all 5 graded gates passed" in card["summary"]
    assert all(row["delta"] in (0, 0.0, None) for row in card["comparison"])


def test_a_regression_fails_the_right_gates(baseline):
    card = diff.compare(baseline, _regressed(baseline))
    assert card["verdict"] == "FAIL"
    status = {gate["gate"]: gate["status"] for gate in card["gates"]}
    assert status == {"ekf_max_innovation_ratio": "FAIL", "ekf_failsafes": "FAIL", "ekf_position_lost_s": "FAIL",
                      "recovery_time_s": "FAIL", "alt_overshoot_m": "FAIL", "landing_cep_cm": "FAIL"}
    assert set(card["groups"].values()) == {"FAIL"}
    reasons = {gate["gate"]: gate["reason"] for gate in card["gates"]}
    assert "above the limit 1 ratio" in reasons["ekf_max_innovation_ratio"]
    assert "worse than the baseline" in reasons["ekf_max_innovation_ratio"]
    assert "above the limit 10 s" in reasons["recovery_time_s"]
    assert "above the limit 100 cm" in reasons["landing_cep_cm"]
    assert card["summary"].startswith("6 of 6 gates failed")
    assert card["fault_recovery"]["recovery_time_s"] == 14.5


def test_gates_have_absolute_and_relative_limits(baseline):
    candidate = copy.deepcopy(baseline)
    base_cep = baseline["metrics"]["landing"]["cep50_cm"]
    candidate["metrics"]["landing"]["cep50_cm"] = base_cep + 60.0            # under 100 cm, but 60 cm worse
    gate = next(g for g in diff.compare(baseline, candidate)["gates"] if g["gate"] == "landing_cep_cm")
    assert gate["status"] == "FAIL" and "worse than the baseline" in gate["reason"]
    assert "above the limit" not in gate["reason"]
    relaxed = diff.load_gates(None, {"landing_cep_cm": {"max_increase": 80.0}})
    gate = next(g for g in diff.compare(baseline, candidate, relaxed)["gates"] if g["gate"] == "landing_cep_cm")
    assert gate["status"] == "PASS"
    improved = copy.deepcopy(baseline)
    improved["metrics"]["landing"]["cep50_cm"] = 0.5
    assert diff.compare(baseline, improved)["verdict"] == "PASS"            # getting better never fails a gate


def test_recovery_gate_states(baseline):
    candidate = _regressed(baseline)
    candidate["metrics"]["fault_recovery"].update(recovery_time_s=3.0)
    gate = next(g for g in diff.compare(baseline, candidate)["gates"] if g["gate"] == "recovery_time_s")
    assert gate["status"] == "PASS"
    candidate["metrics"]["fault_recovery"].update(recovered=False, recovery_time_s=None)
    gate = next(g for g in diff.compare(baseline, candidate)["gates"] if g["gate"] == "recovery_time_s")
    assert gate["status"] == "FAIL" and "did not recover" in gate["reason"]
    gate = next(g for g in diff.compare(baseline, baseline)["gates"] if g["gate"] == "recovery_time_s")
    assert gate["status"] == "NA"


def test_gate_files(tmp_path, baseline):
    path = tmp_path / "gates.yaml"
    path.write_text("landing_cep_cm: {max: 1.0}\nekf_max_innovation_ratio: {max: 0.01, max_increase: 5}\n",
                    encoding="utf-8")
    gates = diff.load_gates(path)
    assert gates["landing_cep_cm"] == {"max": 1.0, "max_increase": 50.0}
    assert gates["recovery_time_s"] == diff.DEFAULT_GATES["recovery_time_s"]
    card = diff.compare(baseline, copy.deepcopy(baseline), gates)
    assert card["verdict"] == "FAIL"                                         # a strict file fails a healthy flight
    assert {g["gate"] for g in card["gates"] if g["status"] == "FAIL"} == {"landing_cep_cm",
                                                                         "ekf_max_innovation_ratio"}
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps({"made_up_gate": {"max": 1}}), encoding="utf-8")
    with pytest.raises(diff.DiffError, match="unknown gate"):
        diff.load_gates(bad)


def test_diff_accepts_logs_and_scorecards(sitl_fixture, sitl_analysis, px4_log, tmp_path):
    saved = write_json(sitl_analysis.scorecard, tmp_path / "baseline_scorecard.json")
    from_json, from_log = diff.load_side(saved), diff.load_side(sitl_fixture)
    assert from_json["log"]["sha256"] == from_log["log"]["sha256"]
    assert from_json["metrics"]["battery"]["ir_mohm"] == from_log["metrics"]["battery"]["ir_mohm"]
    cross = diff.compare(from_json, diff.load_side(px4_log))                 # ArduPilot against PX4 also works
    assert cross["candidate"]["autopilot"] == "px4" and cross["verdict"] in ("PASS", "FAIL")
    other = tmp_path / "other.json"
    other.write_text(json.dumps({"schema": "something/else"}), encoding="utf-8")
    with pytest.raises(diff.DiffError, match="not a scorecard"):
        diff.load_side(other)
    with pytest.raises(diff.DiffError, match="file not found"):
        diff.load_side(tmp_path / "missing.bin")


def test_diff_card_html_and_json(baseline, tmp_path):
    card = diff.compare(baseline, _regressed(baseline))
    saved = json.loads(diff.write_json(card, tmp_path / "diff.json").read_text(encoding="utf-8"))
    assert saved == json.loads(json.dumps(card))
    document = diffcard.write(card, tmp_path / "diff.html").read_text(encoding="utf-8")
    checker = check_offline(document)
    text = " ".join(" ".join(checker.text).split())
    for needle in ("Regression Diff Card", "sitl_hover.bin", "candidate.bin", "EKF stability", "Recovery time",
                   "Altitude overshoot", "Landing CEP", "FAIL", "Regression gates", "candidate fault window",
                   "LAND at"):
        assert needle in text, needle
    assert checker.counts["svg"] >= 6
    assert checker.counts["polyline"] >= 6                     # baseline and candidate on three overlays
    assert "14.50" in text and "240.0" in text
    passing = diffcard.build(diff.compare(baseline, copy.deepcopy(baseline)))
    check_offline(passing)
    assert "PASS" in passing and "all 5 graded gates passed" in passing
