"""The Flight Review page: one offline HTML file with the barometer traces, the finding and a replay scrubber."""
from __future__ import annotations

import json
from pathlib import Path

from ..report.page import card, esc, fact, fnum, page, table
from ..report.svg import Series, line_chart, status_icon
from .replay import FlightReplay
from .report import Review

ICON = {"DRIFT": "FAIL", "CLEAR": "PASS"}

SCRUBBER = """
(function(){
var data=JSON.parse(document.getElementById('ftm-frames').textContent);
var slider=document.getElementById('ftm-scrub'),out=document.getElementById('ftm-frame');
if(!slider||!data.frames.length){return;}
slider.max=data.frames.length-1;
function fmt(v){return v===null||v===undefined?'n/a':Number(v).toFixed(3);}
function rows(obj){var keys=Object.keys(obj).sort(function(a,b){return a-b;});
return keys.length?keys.map(function(k){return k+': '+fmt(obj[k]);}).join(', '):'none';}
function show(){var f=data.frames[Number(slider.value)];
var ev=f.events.map(function(e){return e.kind+(e.detail?' '+e.detail:'');}).join('; ');
out.textContent='t '+f.t.toFixed(1)+' s'+(f.t_since_arm===null?'':' ('+f.t_since_arm.toFixed(1)+' s after arming)')+
'\\nstate '+f.state+(f.armed?', armed':', disarmed')+(f.mode?', mode '+f.mode:'')+
'\\nbarometer altitude (m) '+rows(f.baro_alt_m)+
'\\ndifference from reference (m) '+rows(f.baro_diff_m)+
'\\nsmoothed change from baseline (m) '+rows(f.excursion_m)+
'\\nfindings open '+(f.findings.length?f.findings.join(', '):'none')+
(ev?'\\nevents since last frame '+ev:'');
out.className='mono frame '+f.state;}
slider.addEventListener('input',show);show();
})();
"""

STYLE = """<style>
.frame{white-space:pre-wrap;background:var(--raised);border:1px solid var(--border);border-radius:10px;padding:12px 14px;
margin-top:10px;border-left:4px solid var(--na)}
.frame.nominal{border-left-color:var(--good)}.frame.watch{border-left-color:var(--warn)}
.frame.drift{border-left-color:var(--fail)}
#ftm-scrub{width:100%;margin-top:6px}
.finding{background:var(--surface);border:1px solid rgba(220,60,61,.55);border-radius:12px;padding:14px 18px;
margin-top:16px}
.finding .ev{color:var(--ink2);font-size:13px;margin-top:6px}
</style>"""


def _script_json(value) -> str:
    """JSON that is safe inside a script element: no sequence in it can close the element."""
    return json.dumps(value, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c").replace(">", "\\u003e")


def _span(review: Review) -> tuple[float, float]:
    flight = review.document["flight"]
    if flight["t_arm"] is not None and flight["t_disarm"] is not None:
        return flight["t_arm"] - 5.0, flight["t_disarm"] + 5.0
    return review.log.t_start, review.log.t_end


def _baro_chart(review: Review) -> str:
    lo, hi = _span(review)
    series = []
    for slot, sensor in enumerate(review.baro.instances):
        stream = review.log.get(f"baro{sensor}")
        keep = (stream["t"] >= lo) & (stream["t"] <= hi)
        series.append(Series(f"barometer {sensor}", stream["t"][keep], stream["alt"][keep], slot=slot % 4, unit="m"))
    return line_chart(series, label="Barometer altitude by sensor", y_label="altitude (m)", width=1280)


def _diff_charts(review: Review) -> list[str]:
    cards = []
    for pair in review.baro.pairs:
        if len(pair.trace_t) == 0:
            continue
        t = pair.trace_t
        series = [Series(f"barometer {pair.instance} minus {pair.reference}", t, pair.trace_diff - pair.baseline_offset_m,
                         slot=0, unit="m"),
                  Series(f"{review.options.smooth_s:g} s trailing mean", t, pair.trace_excursion, slot=1, unit="m")]
        bands = []
        if pair.onset_t is not None and pair.ramp_end_t is not None:
            bands.append((pair.onset_t, max(pair.ramp_end_t, pair.onset_t + 0.2), "fitted ramp"))
        limits = [(pair.threshold_m, "threshold", "FAIL"), (-pair.threshold_m, "threshold", "FAIL")]
        chart = line_chart(series, label=f"Barometer {pair.instance} against barometer {pair.reference}",
                           y_label="change from baseline (m)", bands=bands, limits=limits, include_y=(0.0,),
                           width=1280)
        cards.append(card(f"Barometer {pair.instance} against barometer {pair.reference}", chart,
                          subtitle=pair.reason, wide=True))
    return cards


def _pairs_table(review: Review) -> str:
    rows = []
    for pair in review.document["checks"][0]["pairs"]:
        rows.append([esc(pair["instance"]), esc(pair["reference"]), esc(pair["status"]), str(pair["samples"]),
                     fnum(pair["baseline_offset_m"], "+.3f"), fnum(pair["noise_sd_m"], ".3f"),
                     fnum(pair["threshold_m"], ".3f"), fnum(pair["peak_shift_m"], "+.3f"),
                     fnum(pair["final_shift_m"], "+.3f"), fnum(pair["onset_t"], ".1f"),
                     fnum(pair["ramp_rate_m_s"], "+.3f"), esc(pair["shape"] or "n/a")])
    if not rows:
        return '<p class="empty">No barometer pair could be compared.</p>'
    return table(["Sensor", "Against", "Status", "Samples", "Baseline (m)", "Spread (m)", "Threshold (m)",
                  "Peak change (m)", "Final change (m)", "Onset (s)", "Ramp (m/s)", "Shape"], rows,
                 numeric=(3, 4, 5, 6, 7, 8, 9, 10))


def build(review: Review, step_s: float = 1.0) -> str:
    doc = review.document
    flight, check = doc["flight"], doc["checks"][0]
    title = f"Flight Review: {flight['file']}"
    head = (
        '<header class="top"><div>'
        f'<h1>Flight Review</h1><div class="mono">{esc(flight["file"])}</div>'
        f'<div class="meta"><span>{esc(flight["autopilot"])}</span>'
        f'<span>{esc(flight["firmware"] or "firmware unknown")}</span>'
        f'<span>log span {fnum(flight["duration_s"], ".1f")} s</span>'
        f'<span>{len(doc["sensors"]["baro"]["instances"])} barometer(s)</span></div></div>'
        f'<div class="verdict">{status_icon(ICON.get(doc["verdict"], "NA"))}<div><div class="lab">Barometer check</div>'
        f'<div class="big">{esc(doc["verdict"])}</div></div></div></header>'
    )
    findings = "".join(f'<div class="finding"><div>{esc(f["text"])}</div><div class="ev">{esc(f["evidence"])}</div></div>'
                       for f in doc["findings"])
    summary = f'<p class="sub">{esc(check["summary"])}</p>'
    first = next((p for p in check["pairs"] if p["status"] == "drift"), None)
    facts = ""
    if first:
        facts = '<div class="facts">' + "".join([
            fact("Onset", fnum(first["onset_t"], ".1f"), "s"),
            fact("After arming", fnum(first["onset_after_arm_s"], ".1f"), "s"),
            fact("Peak change", fnum(first["peak_shift_m"], "+.2f"), "m"),
            fact("Ramp", fnum(first["ramp_rate_m_s"], "+.3f"), "m/s"),
            fact("Detected", fnum(first["detected_t"], ".1f"), "s"),
            fact("Moved", f"baro {check['drifting_instance']}" if check["drifting_instance"] is not None else "not named"),
        ]) + "</div>"
    frames = FlightReplay(review).document(step_s)
    scrubber = ('<input type="range" id="ftm-scrub" min="0" value="0" step="1" aria-label="replay time">'
                '<div id="ftm-frame" class="mono frame"></div>'
                f'<script type="application/json" id="ftm-frames">{_script_json(frames)}</script>')
    sections = [
        STYLE, head, summary, findings, facts,
        "<h2>Barometers</h2>", '<div class="grid">' + card("Altitude from each sensor", _baro_chart(review), wide=True)
        + "".join(_diff_charts(review)) + "</div>",
        "<h2>Replay</h2>", '<div class="grid">' + card(
            f"Frame by frame, every {step_s:g} s", scrubber,
            subtitle="Each frame shows only what the check knew at that time.", wide=True) + "</div>",
        "<h2>Pairs</h2>", '<div class="grid">' + card("Every barometer against the reference", _pairs_table(review),
                                                      wide=True) + "</div>",
        f'<footer>Generated by flight-time-machine {esc(doc["version"])}, schema {esc(doc["schema"])}. Times are '
        f'seconds on the autopilot boot clock. Log SHA-256 <span class="mono">{esc(flight["sha256"] or "n/a")}</span>. '
        'This file is self-contained: it loads nothing from the network.</footer>',
        f"<script>{SCRUBBER}</script>",
    ]
    return page(title, "\n".join(s for s in sections if s))


def write(review: Review, path: str | Path, step_s: float = 1.0) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(build(review, step_s), encoding="utf-8", newline="\n")
    return path

