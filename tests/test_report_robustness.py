"""Reports and charts must survive any value a scorecard can hold.

A scorecard stores null where a metric was NaN, and ``ftm diff`` reads scorecards from disk, so
the report code sees values that no healthy flight produces. Each test here failed before the
fix it guards: the first group hung, the second group raised and lost the whole report.
"""
from __future__ import annotations

import contextlib
import copy
import dataclasses
import io
import json
import math
import subprocess
import sys

import numpy as np
import pytest

from flight_time_machine import cli
from flight_time_machine.diff import compare, load_side
from flight_time_machine.report import diffcard
from flight_time_machine.report import flight as flight_report
from flight_time_machine.report import svg
from flight_time_machine.report.page import fnum, num, scaled

NEXT_AFTER_1E17 = math.nextafter(1e17, math.inf)


# ---- chart axes always end ------------------------------------------------------------------------
@pytest.mark.parametrize("lo, hi, target", [
    (1e17, NEXT_AFTER_1E17, 7),          # the hang: the step was smaller than the gap between doubles
    (1.0, math.nextafter(1.0, 2.0), 5),
    (-1e300, math.nextafter(-1e300, 0.0), 5),
    (0.0, 5e-324, 5),                    # was "math domain error"
    (-5e-324, 5e-324, 5),
    (-1.7e308, 1.7e308, 5),              # was OverflowError
    (1e308, 1.7e308, 5),
    (5.0, 5.0, 5), (0.0, 0.0, 5), (2.0, 1.0, 5),
    (math.nan, 1.0, 5), (1.0, math.inf, 5), (-math.inf, math.inf, 5),
    (10 ** 400, 10 ** 401, 5),           # an integer too large for a float
    (0.0, 1.0, 0), (0.0, 1.0, -3),
])
def test_nice_ticks_ends_for_every_range(lo, hi, target):
    ticks = svg.nice_ticks(lo, hi, target)
    assert 1 <= len(ticks) <= svg.MAX_TICKS
    assert all(isinstance(t, float) and math.isfinite(t) for t in ticks)
    assert ticks == sorted(ticks)


def test_nice_ticks_is_unchanged_for_ordinary_ranges():
    # Expected values were produced by the version before the fix.
    assert svg.nice_ticks(0, 10) == [0.0, 2.0, 4.0, 6.0, 8.0, 10.0]
    assert svg.nice_ticks(0.0, 1.0) == [0.0, 0.2, 0.4, 0.6, 0.8, 1.0]
    assert svg.nice_ticks(-3.2, 7.9, 7) == [-2.0, 0.0, 2.0, 4.0, 6.0]
    assert svg.nice_ticks(14.1, 16.8) == [15.0, 16.0]
    assert svg.nice_ticks(-0.06, 1.06) == [0.0, 0.25, 0.5, 0.75, 1.0]
    assert svg.nice_ticks(11.02, 16.9, 5) == [12.0, 14.0, 16.0]
    assert svg.nice_ticks(0, 123456, 7) == [0.0, 20000.0, 40000.0, 60000.0, 80000.0, 100000.0, 120000.0]


@pytest.mark.parametrize("x, y", [
    ([1e17, NEXT_AFTER_1E17], [1.0, 2.0]),
    ([0.0, 1.0], [1e17, NEXT_AFTER_1E17]),
    ([0.0, 1.0], [3.0, 3.0]),
    ([5.0, 5.0], [1.0, 2.0]),
    ([0.0, 1.0], [-1.7e308, 1.7e308]),
    ([-1.7e308, 1.7e308], [0.0, 1.0]),
    ([0.0, 1.0, 2.0], [math.nan, 4.0, math.inf]),
    ([0.0, 5e-324], [0.0, 5e-324]),
])
def test_line_chart_draws_every_series_without_bad_numbers(x, y):
    chart = svg.line_chart([svg.Series("s", np.array(x), np.array(y))], label="odd data", include_y=(0.0, math.nan),
                           bands=[(0.0, 1.0, "band")], limits=[(1.5, "limit", "WARN")])
    assert chart.startswith("<svg") and chart.endswith("</svg>")
    assert "nan" not in chart and "inf" not in chart
    assert chart.count("<text class=\"tick\"") <= 2 * svg.MAX_TICKS


def test_a_flat_series_far_from_zero_stays_inside_the_chart():
    # Half a unit is nothing next to 1e17, so the old "widen by 0.5" left a range of zero width.
    lo, hi = svg._usable(1e17, 1e17)
    assert lo < 1e17 < hi
    assert svg._usable(3.0, 3.0) == (2.5, 3.5) and svg._usable(1.0, 4.0) == (1.0, 4.0)
    assert svg._usable(4.0, 1.0) == (1.0, 4.0) and svg._usable(math.nan, 1.0) == (0.0, 1.0)
    plot = svg.Plot((0.0, 1.0), svg._range([np.array([1e17, 1e17])]))
    assert plot.t <= plot.py(1e17) <= plot.b


def test_plot_scales_are_unchanged_for_ordinary_ranges():
    plot = svg.Plot((2.0, 12.0), (-1.0, 1.0))
    assert plot.px(2.0) == plot.l and plot.px(12.0) == plot.r
    assert plot.py(-1.0) == plot.b and plot.py(1.0) == plot.t
    assert plot.px(7.0) == plot.l + 0.5 * (plot.r - plot.l)


def test_xy_chart_and_landing_scatter_accept_missing_points():
    flat = np.array([2.0, 2.0, 2.0])
    assert svg.xy_chart(flat, flat, label="flat", x_label="x", y_label="y", fit=(0.0, 2.0)).count("<circle") >= 3
    points = [{"north_m": None, "east_m": 0.1, "name": "a"}, {"north_m": math.nan, "east_m": 0.0, "name": "b"},
              {"north_m": 0.02, "east_m": -0.03, "name": "c"}]
    scatter = svg.landing_scatter(points, warn_cm=30.0, fail_cm=None, label="touchdown")
    assert scatter.count('class="marker"') == 1 and "nan" not in scatter
    assert "No touchdown position" in svg.landing_scatter(points[:2], warn_cm=30.0, fail_cm=90.0, label="none")


@pytest.mark.parametrize("series", [
    {"t": [1e17, NEXT_AFTER_1E17], "v": [1.0, 2.0]},
    {"t": [0.0, 1.0], "v": [1e17, NEXT_AFTER_1E17]},
    {"t": [0.0, 1.0], "v": [None, None]},
    {"t": [0.0, 1.0], "v": [-1.7e308, 1.7e308]},
])
def test_diff_html_from_a_crafted_scorecard_ends(repo_root, tmp_path, series):
    """The reported hang: ``ftm diff A B --html-out`` on a scorecard with an unplottable series.

    It runs in a child process with a time limit, because the old code never returned.
    """
    scorecard = json.loads((repo_root / "runs" / "nominal_scorecard.json").read_text(encoding="utf-8"))
    for key in scorecard["series"]:
        scorecard["series"][key] = series
    crafted = tmp_path / "crafted.json"
    crafted.write_text(json.dumps(scorecard), encoding="utf-8")
    out = tmp_path / "card.html"
    result = subprocess.run([sys.executable, "-m", "flight_time_machine.cli", "diff", str(crafted), str(crafted),
                             "--html-out", str(out)], capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, result.stderr
    page = out.read_text(encoding="utf-8")
    assert page.rstrip().endswith("</html>") and len(page) < 2_000_000


# ---- missing values print as "n/a" ----------------------------------------------------------------
def test_number_helpers_never_raise():
    for missing in (None, math.nan, math.inf, -math.inf, "12", [1], 10 ** 400):
        assert fnum(missing, ".2f") == "n/a"
        assert scaled(missing, 100.0) is None
    assert fnum(1.234, ".2f") == "1.23" and fnum(7, ".1f") == "7.0" and fnum(np.float64(2.5), ".1f") == "2.5"
    assert scaled(0.25, 100.0) == 25.0
    assert num(math.nan) == "n/a" and num(math.inf, 1, "V") == "n/a" and num(10 ** 400) == "n/a"
    assert num(None) == "n/a" and num(1.5, 1, "V") == "1.5 V" and num("text <b>") == "text &lt;b&gt;"


# Values that a log produces. Limits and battery profile numbers come from configuration files,
# which are validated when they are loaded, so they are not part of this sweep.
DATA_KEYS = ("log", "flight", "metrics", "fault_window", "score", "flight_count", "events", "messages")


def _numeric_leaves(node, path=()):
    if isinstance(node, dict):
        for key, value in node.items():
            if key in ("thresholds", "cells", "imu"):
                continue
            yield from _numeric_leaves(value, path + (key,))
    elif isinstance(node, list):
        for index, value in enumerate(node[:3]):
            yield from _numeric_leaves(value, path + (index,))
    elif isinstance(node, (int, float)) and not isinstance(node, bool):
        yield path


def _with_null(scorecard: dict, path: tuple) -> dict:
    changed = copy.deepcopy(scorecard)
    node = changed
    for key in path[:-1]:
        node = node[key]
    node[path[-1]] = None
    return changed


@pytest.mark.parametrize("fixture", ["sitl_analysis", "px4_analysis"])
def test_report_and_summary_survive_any_single_null_metric(fixture, request):
    analysis = request.getfixturevalue(fixture)
    scorecard = analysis.scorecard
    paths = list(_numeric_leaves({key: scorecard[key] for key in DATA_KEYS if key in scorecard}))
    assert len(paths) > 100, "the sweep must cover the whole scorecard"
    failures = []
    for path in paths:
        changed = _with_null(scorecard, path)
        for name, build in (("report", lambda: flight_report.build(dataclasses.replace(analysis, scorecard=changed))),
                            ("summary", lambda: cli._print_scorecard(changed))):
            try:
                with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                    build()
            except Exception as error:  # noqa: BLE001 - every failure is collected and shown together
                failures.append(f"{name}: {'.'.join(map(str, path))}: {type(error).__name__}: {error}")
    assert not failures, f"{len(failures)} of {2 * len(paths)} builds failed:\n" + "\n".join(failures[:40])


def test_report_shows_na_for_a_null_flight_value(sitl_analysis):
    changed = copy.deepcopy(sitl_analysis.scorecard)
    changed["flight"]["max_alt_m"] = None       # what a NaN altitude becomes in the scorecard
    page = flight_report.build(dataclasses.replace(sitl_analysis, scorecard=changed))
    assert '<div class="k">Max altitude</div><div class="v">n/a' in page
    out = io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
        cli._print_scorecard(changed)
    assert "max altitude n/a m" in out.getvalue()


def test_diff_card_survives_null_values_in_either_scorecard(repo_root, tmp_path):
    source = json.loads((repo_root / "runs" / "nominal_scorecard.json").read_text(encoding="utf-8"))
    paths = list(_numeric_leaves({key: source[key] for key in ("flight", "metrics", "fault_window", "score")
                                  if key in source}))
    assert len(paths) > 50
    baseline = tmp_path / "baseline.json"
    baseline.write_text(json.dumps(source), encoding="utf-8")
    failures = []
    for index, path in enumerate(paths):
        candidate = tmp_path / "candidate.json"
        candidate.write_text(json.dumps(_with_null(source, path)), encoding="utf-8")
        try:
            card = compare(load_side(baseline), load_side(candidate), allow_na=True)
            json.dumps(card, allow_nan=False)
            page = diffcard.build(card)
            assert page.rstrip().endswith("</html>")
        except Exception as error:  # noqa: BLE001
            failures.append(f"{'.'.join(map(str, path))}: {type(error).__name__}: {error}")
    assert not failures, f"{len(failures)} of {len(paths)} cards failed:\n" + "\n".join(failures[:40])
