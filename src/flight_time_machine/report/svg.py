"""Inline SVG charts with no external dependency.

Every chart is one ``<svg>`` element with a viewBox, so it scales with its container.
Series identity is carried by colour and by dash pattern together, and the legend is
plain HTML next to the chart. The plot geometry is written into ``data-`` attributes so
the small inline script in the report can show a crosshair and exact values on hover.
"""
from __future__ import annotations

import html
import math
from dataclasses import dataclass

import numpy as np

# Categorical slots, in fixed order, stepped for the dark chart surface.
SERIES_COLORS = ("#338ced", "#e76624", "#00a888", "#d28e05")
SERIES_DASHES = ("", "7 4", "2 4", "10 4 2 4")
STATUS_COLORS = {"PASS": "#0aac23", "WARN": "#fbb315", "FAIL": "#dc3c3d", "NA": "#9c9c9c"}
MAX_POINTS = 480
# An axis never needs more ticks than this. It also bounds the tick loop for every input.
MAX_TICKS = 64


@dataclass
class Series:
    name: str
    x: np.ndarray
    y: np.ndarray
    slot: int = 0
    unit: str = ""


def nice_ticks(lo: float, hi: float, target: int = 5) -> list[float]:
    """Round tick values that cover [lo, hi].

    The inputs can come from a scorecard file, so every range must end: a range too narrow or
    too wide for round steps gets its two ends as ticks. An earlier version stepped with
    ``value += step`` until it passed ``hi``. For two adjacent doubles (1e17 and the next one)
    the step is smaller than the spacing of doubles there, the value never moved, and the loop
    filled memory until the process died.
    """
    try:
        lo, hi = float(lo), float(hi)
    except (TypeError, ValueError, OverflowError):
        return [0.0, 1.0]
    if not math.isfinite(lo) or not math.isfinite(hi):
        return [0.0, 1.0]
    if hi <= lo:
        hi = lo + (abs(lo) if lo else 1.0)
    raw = (hi - lo) / max(target, 1)
    if not math.isfinite(raw) or raw <= 0.0:
        return [lo, hi]
    power = 10.0 ** math.floor(math.log10(raw))
    step = next((m * power for m in (1, 2, 2.5, 5, 10) if m * power >= raw), 0.0)
    # A step that cannot move the ends of the range cannot make ticks either.
    if not math.isfinite(step) or step <= 0.0 or lo + step == lo or hi + step == hi:
        return [lo, hi]
    first = math.ceil(lo / step - 1e-9) * step
    ticks = []
    value = first
    for _ in range(MAX_TICKS):
        if not value <= hi + step * 1e-9:
            break
        ticks.append(0.0 if abs(value) < step * 1e-9 else round(value, 10))
        value += step
    return ticks or [lo, hi]


def _is_real(value) -> bool:
    """True for a finite number. Chart inputs can be null where a metric was NaN."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def fmt(value: float) -> str:
    """Compact tick label."""
    if value == 0:
        return "0"
    magnitude = abs(value)
    if magnitude >= 1000:
        return f"{value:.0f}"
    if magnitude >= 100:
        return f"{value:.0f}"
    if magnitude >= 10:
        return f"{value:.1f}".rstrip("0").rstrip(".")
    if magnitude >= 1:
        return f"{value:.2f}".rstrip("0").rstrip(".")
    return f"{value:.3f}".rstrip("0").rstrip(".")


def decimate(x: np.ndarray, y: np.ndarray, max_points: int = MAX_POINTS) -> tuple[np.ndarray, np.ndarray]:
    """Keep the minimum and maximum of each bucket so spikes survive the reduction."""
    n = len(x)
    if n <= max_points:
        return x, y
    buckets = max_points // 2
    edges = np.linspace(0, n, buckets + 1).astype(int)
    keep = []
    for i in range(buckets):
        a, b = edges[i], edges[i + 1]
        if b <= a:
            continue
        chunk = y[a:b]
        if np.all(np.isnan(chunk)):
            keep.append(a)
            continue
        lo, hi = a + int(np.nanargmin(chunk)), a + int(np.nanargmax(chunk))
        keep.extend(sorted({lo, hi}))
    keep = np.array(keep)
    return x[keep], y[keep]


def _usable(lo: float, hi: float) -> tuple[float, float]:
    """An axis range with ``lo < hi``, whatever the data was.

    A flat series, a series near 1e17 (where adding 0.5 changes nothing) and a non-finite end
    all used to reach the scale functions as a zero or undefined span.
    """
    if not (math.isfinite(lo) and math.isfinite(hi)):
        return 0.0, 1.0
    if lo > hi:
        lo, hi = hi, lo
    if hi - lo < 1e-12:
        lo, hi = lo - 0.5, hi + 0.5
    if not lo < hi:
        # Half a unit vanished next to a large value: open the range in proportion to it.
        half = max(abs(lo), abs(hi), 1.0) * 1e-6
        lo, hi = lo - half, hi + half
    if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
        return 0.0, 1.0
    return lo, hi


def _range(values: list[np.ndarray], pad: float = 0.06, include: tuple = ()) -> tuple[float, float]:
    finite = [v[np.isfinite(v)] for v in values if len(v)]
    finite = [v for v in finite if len(v)]
    lo = min((float(v.min()) for v in finite), default=0.0)
    hi = max((float(v.max()) for v in finite), default=1.0)
    for extra in include:
        if extra is not None and math.isfinite(extra):
            lo, hi = min(lo, extra), max(hi, extra)
    lo, hi = _usable(lo, hi)
    span = hi - lo
    if not math.isfinite(span):
        # The two ends are too far apart to pad (their difference overflows).
        return lo, hi
    return _usable(lo - pad * span, hi + pad * span)


class Plot:
    """Shared frame: scales, grid, axes and labels."""

    def __init__(self, x_range, y_range, width=640, height=250, x_label="", y_label="", left=54, right=14,
                 top=12, bottom=40):
        self.w, self.h = width, height
        self.l, self.r, self.t, self.b = left, width - right, top, height - bottom
        self.x0, self.x1 = _usable(float(x_range[0]), float(x_range[1]))
        self.y0, self.y1 = _usable(float(y_range[0]), float(y_range[1]))
        self.x_label, self.y_label = x_label, y_label
        self.parts: list[str] = []

    # The scales halve every term first. That is exact, so ordinary ranges give the same pixels
    # as a plain subtraction, and a range as wide as the doubles themselves does not overflow.
    def px(self, x) -> float:
        return self.l + (x * 0.5 - self.x0 * 0.5) / (self.x1 * 0.5 - self.x0 * 0.5) * (self.r - self.l)

    def py(self, y) -> float:
        return self.b - (y * 0.5 - self.y0 * 0.5) / (self.y1 * 0.5 - self.y0 * 0.5) * (self.b - self.t)

    def frame(self) -> None:
        p = self.parts
        for tick in nice_ticks(self.y0, self.y1):
            if self.y0 <= tick <= self.y1:
                y = self.py(tick)
                p.append(f'<line class="grid" x1="{self.l}" y1="{y:.1f}" x2="{self.r}" y2="{y:.1f}"/>')
                p.append(f'<text class="tick" x="{self.l - 6}" y="{y + 3.5:.1f}" text-anchor="end">{fmt(tick)}</text>')
        for tick in nice_ticks(self.x0, self.x1, 7):
            if self.x0 <= tick <= self.x1:
                x = self.px(tick)
                p.append(f'<line class="grid" x1="{x:.1f}" y1="{self.t}" x2="{x:.1f}" y2="{self.b}"/>')
                p.append(f'<text class="tick" x="{x:.1f}" y="{self.b + 15}" text-anchor="middle">{fmt(tick)}</text>')
        p.append(f'<line class="axis" x1="{self.l}" y1="{self.b}" x2="{self.r}" y2="{self.b}"/>')
        if self.x_label:
            p.append(f'<text class="axis-title" x="{(self.l + self.r) / 2:.1f}" y="{self.h - 6}" '
                     f'text-anchor="middle">{html.escape(self.x_label)}</text>')
        if self.y_label:
            p.append(f'<text class="axis-title" x="12" y="{(self.t + self.b) / 2:.1f}" text-anchor="middle" '
                     f'transform="rotate(-90 12 {(self.t + self.b) / 2:.1f})">{html.escape(self.y_label)}</text>')

    def band(self, x_start: float, x_end: float, label: str) -> None:
        a, b = max(self.px(x_start), self.l), min(self.px(x_end), self.r)
        if b <= a:
            return
        self.parts.append(f'<rect class="band" x="{a:.1f}" y="{self.t}" width="{b - a:.1f}" '
                          f'height="{self.b - self.t}"><title>{html.escape(label)}</title></rect>')
        self.parts.append(f'<text class="band-label" x="{a + 4:.1f}" y="{self.t + 11}">{html.escape(label)}</text>')

    def hline(self, y: float, label: str, status: str) -> None:
        if not self.y0 <= y <= self.y1:
            return
        yy = self.py(y)
        color = STATUS_COLORS.get(status, STATUS_COLORS["NA"])
        self.parts.append(f'<line class="limit" stroke="{color}" x1="{self.l}" y1="{yy:.1f}" x2="{self.r}" '
                          f'y2="{yy:.1f}"/>')
        self.parts.append(f'<text class="limit-label" x="{self.r - 4}" y="{yy - 4:.1f}" text-anchor="end">'
                          f'{html.escape(label)}</text>')

    def polyline(self, series: Series) -> None:
        x, y = decimate(np.asarray(series.x, dtype=float), np.asarray(series.y, dtype=float))
        color = SERIES_COLORS[series.slot % len(SERIES_COLORS)]
        dash = SERIES_DASHES[series.slot % len(SERIES_DASHES)]
        dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
        finite = np.isfinite(x) & np.isfinite(y)
        # Break the line wherever data is missing.
        segments, start = [], None
        for i, good in enumerate(finite):
            if good and start is None:
                start = i
            if (not good or i == len(finite) - 1) and start is not None:
                end = i + 1 if good else i
                if end - start >= 2:
                    segments.append((start, end))
                start = None
        for a, b in segments:
            points = " ".join(f"{self.px(x[i]):.1f},{self.py(y[i]):.1f}" for i in range(a, b))
            self.parts.append(f'<polyline class="s" fill="none" stroke="{color}" stroke-width="2"{dash_attr} '
                              f'stroke-linejoin="round" data-name="{html.escape(series.name, quote=True)}" '
                              f'data-unit="{html.escape(series.unit, quote=True)}" points="{points}"/>')

    def render(self, label: str, hover: bool = True) -> str:
        attrs = (f'data-x0="{self.x0:.6g}" data-x1="{self.x1:.6g}" data-y0="{self.y0:.6g}" data-y1="{self.y1:.6g}" '
                 f'data-l="{self.l}" data-r="{self.r}" data-t="{self.t}" data-b="{self.b}"')
        extra = '<line class="xh" x1="0" y1="0" x2="0" y2="0" visibility="hidden"/>' if hover else ""
        return (f'<svg class="chart{" hover" if hover else ""}" viewBox="0 0 {self.w} {self.h}" role="img" '
                f'aria-label="{html.escape(label, quote=True)}" {attrs}>{"".join(self.parts)}{extra}</svg>')


def legend(series: list[Series]) -> str:
    """HTML legend. One series needs none: the chart title names it."""
    if len(series) < 2:
        return ""
    items = []
    for s in series:
        color = SERIES_COLORS[s.slot % len(SERIES_COLORS)]
        dash = SERIES_DASHES[s.slot % len(SERIES_DASHES)]
        dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
        items.append(f'<span class="key"><svg viewBox="0 0 28 8" width="28" height="8" aria-hidden="true">'
                     f'<line x1="1" y1="4" x2="27" y2="4" stroke="{color}" stroke-width="2"{dash_attr}/></svg>'
                     f'{html.escape(s.name)}</span>')
    return f'<div class="legend">{"".join(items)}</div>'


def line_chart(series: list[Series], *, label: str, x_label: str = "time (s)", y_label: str = "",
               bands: list[tuple[float, float, str]] | None = None,
               limits: list[tuple[float, str, str]] | None = None, include_y: tuple = (),
               x_range: tuple[float, float] | None = None, height: int = 250, width: int = 640) -> str:
    """A multi-series line chart. ``limits`` are (value, label, status) threshold lines.

    ``width`` is in drawing units. A chart that fills a full-width card should be drawn about
    twice as wide, so its text is not scaled up with it.
    """
    series = [s for s in series if len(s.x) and np.isfinite(np.asarray(s.y, dtype=float)).any()]
    if not series:
        return '<p class="empty">No data for this chart in the log.</p>'
    xr = x_range or _range([np.asarray(s.x, dtype=float) for s in series], pad=0.0)
    yr = _range([np.asarray(s.y, dtype=float) for s in series], include=include_y)
    plot = Plot(xr, yr, width=width, height=height, x_label=x_label, y_label=y_label)
    plot.frame()
    for start, end, text in bands or []:
        plot.band(start, end, text)
    for value, text, status in limits or []:
        plot.hline(value, text, status)
    for s in series:
        plot.polyline(s)
    return legend(series) + plot.render(label)


def xy_chart(x: np.ndarray, y: np.ndarray, *, label: str, x_label: str, y_label: str,
             fit: tuple[float, float] | None = None, markers: list[tuple[float, float, str]] | None = None,
             fit_name: str = "fit") -> str:
    """A scatter of samples with an optional fitted line (slope, intercept) and labelled markers."""
    keep = np.isfinite(x) & np.isfinite(y)
    x, y = x[keep], y[keep]
    if len(x) < 2:
        return '<p class="empty">No data for this chart in the log.</p>'
    if len(x) > 420:
        index = np.linspace(0, len(x) - 1, 420).astype(int)
        x, y = x[index], y[index]
    plot = Plot(_range([x], pad=0.04), _range([y]), x_label=x_label, y_label=y_label)
    plot.frame()
    dots = "".join(f'<circle cx="{plot.px(a):.1f}" cy="{plot.py(b):.1f}" r="1.6"/>' for a, b in zip(x, y))
    plot.parts.append(f'<g class="cloud" fill="{SERIES_COLORS[0]}">{dots}</g>')
    if fit is not None:
        slope, intercept = fit
        xa, xb = float(x.min()), float(x.max())
        plot.parts.append(f'<line stroke="{SERIES_COLORS[1]}" stroke-width="2" stroke-dasharray="7 4" '
                          f'x1="{plot.px(xa):.1f}" y1="{plot.py(intercept + slope * xa):.1f}" '
                          f'x2="{plot.px(xb):.1f}" y2="{plot.py(intercept + slope * xb):.1f}"/>')
    for mx, my, text in markers or []:
        plot.parts.append(f'<circle class="marker" cx="{plot.px(mx):.1f}" cy="{plot.py(my):.1f}" r="4.5" '
                          f'fill="{SERIES_COLORS[2]}"><title>{html.escape(text)}</title></circle>')
    keys = [f'<span class="key"><svg viewBox="0 0 28 8" width="28" height="8" aria-hidden="true"><circle cx="14" '
            f'cy="4" r="2.2" fill="{SERIES_COLORS[0]}"/></svg>samples</span>']
    if fit is not None:
        keys.append(f'<span class="key"><svg viewBox="0 0 28 8" width="28" height="8" aria-hidden="true"><line x1="1" '
                    f'y1="4" x2="27" y2="4" stroke="{SERIES_COLORS[1]}" stroke-width="2" stroke-dasharray="7 4"/>'
                    f'</svg>{html.escape(fit_name)}</span>')
    if markers:
        keys.append(f'<span class="key"><svg viewBox="0 0 28 8" width="28" height="8" aria-hidden="true"><circle '
                    f'cx="14" cy="4" r="3.6" fill="{SERIES_COLORS[2]}"/></svg>bin means</span>')
    return f'<div class="legend">{"".join(keys)}</div>' + plot.render(label, hover=False)


def landing_scatter(points: list[dict], *, warn_cm: float, fail_cm: float, label: str) -> str:
    """Touchdown points around the reference at the origin, with the warn and fail radii as rings.

    Each point is {"north_m", "east_m", "name"}. East is to the right, north is up.
    """
    points = [p for p in points if _is_real(p.get("north_m")) and _is_real(p.get("east_m"))]
    warn_cm, fail_cm = (v if _is_real(v) else 0.0 for v in (warn_cm, fail_cm))
    if not points:
        return '<p class="empty">No touchdown position in the log.</p>'
    reach = max([abs(p["north_m"]) for p in points] + [abs(p["east_m"]) for p in points]) * 100.0
    extent = max(reach * 1.5, min(warn_cm * 1.25, max(reach * 6.0, 12.0)), 6.0)
    size, pad = 320, 34
    centre, scale = size / 2, (size / 2 - pad) / extent
    parts = [f'<line class="grid" x1="{pad}" y1="{centre}" x2="{size - pad}" y2="{centre}"/>',
             f'<line class="grid" x1="{centre}" y1="{pad}" x2="{centre}" y2="{size - pad}"/>']
    for radius, status, name in ((warn_cm, "WARN", "warn"), (fail_cm, "FAIL", "fail")):
        if radius <= extent:
            parts.append(f'<circle class="ring" cx="{centre}" cy="{centre}" r="{radius * scale:.1f}" '
                         f'stroke="{STATUS_COLORS[status]}"/>')
            parts.append(f'<text class="limit-label" x="{centre + radius * scale * 0.71 + 4:.1f}" '
                         f'y="{centre - radius * scale * 0.71:.1f}">{name} {radius:g} cm</text>')
    ring = nice_ticks(0, extent, 3)
    for radius in ring[1:]:
        if radius < extent:
            parts.append(f'<circle class="range" cx="{centre}" cy="{centre}" r="{radius * scale:.1f}"/>')
            parts.append(f'<text class="tick" x="{centre + 3}" y="{centre - radius * scale - 3:.1f}">'
                         f'{fmt(radius)} cm</text>')
    parts.append(f'<path class="target" d="M{centre - 7} {centre}H{centre + 7}M{centre} {centre - 7}V{centre + 7}"/>')
    parts.append(f'<text class="tick" x="{centre}" y="{pad - 12}" text-anchor="middle">north</text>')
    parts.append(f'<text class="tick" x="{size - pad + 4}" y="{centre + 4}">east</text>')
    for i, p in enumerate(points):
        cx = centre + p["east_m"] * 100.0 * scale
        cy = centre - p["north_m"] * 100.0 * scale
        radial = math.hypot(p["north_m"], p["east_m"]) * 100.0
        color = SERIES_COLORS[i % 3]
        parts.append(f'<circle class="marker" cx="{cx:.1f}" cy="{cy:.1f}" r="5" fill="{color}"><title>'
                     f'{html.escape(p["name"])}: {radial:.1f} cm (north {p["north_m"] * 100:.1f} cm, east '
                     f'{p["east_m"] * 100:.1f} cm)</title></circle>')
    keys = "".join(f'<span class="key"><svg viewBox="0 0 12 12" width="12" height="12" aria-hidden="true"><circle '
                   f'cx="6" cy="6" r="4.5" fill="{SERIES_COLORS[i % 3]}"/></svg>{html.escape(p["name"])}</span>'
                   for i, p in enumerate(points))
    legend_html = f'<div class="legend">{keys}</div>' if len(points) > 1 else ""
    return (legend_html + f'<svg class="chart square" viewBox="0 0 {size} {size}" role="img" '
            f'aria-label="{html.escape(label, quote=True)}">{"".join(parts)}</svg>')


def status_icon(status: str) -> str:
    """A small glyph so a status never depends on colour alone."""
    color = STATUS_COLORS.get(status, STATUS_COLORS["NA"])
    shapes = {
        "PASS": '<path d="M4 8.5l2.6 2.6L12 5.4" fill="none" stroke-width="2" stroke-linecap="round" '
                'stroke-linejoin="round"/>',
        "WARN": '<path d="M8 3.2L13.5 13h-11z" fill="none" stroke-width="1.6" stroke-linejoin="round"/>'
                '<path d="M8 7v3M8 11.6v.4" stroke-width="1.6" stroke-linecap="round"/>',
        "FAIL": '<path d="M4.5 4.5l7 7M11.5 4.5l-7 7" stroke-width="2" stroke-linecap="round"/>',
        "NA": '<path d="M4.5 8h7" stroke-width="2" stroke-linecap="round"/>',
    }
    return (f'<svg class="icon" viewBox="0 0 16 16" width="16" height="16" aria-hidden="true" stroke="{color}">'
            f'{shapes.get(status, shapes["NA"])}</svg>')
