"""The shared HTML shell: one self-contained file, inline CSS and script, nothing fetched."""
from __future__ import annotations

import html
import math
import numbers

from .svg import status_icon

CSS = """
:root{color-scheme:dark;--page:#0b0b0b;--surface:#191919;--raised:#212121;--ink:#efefef;--ink2:#9c9c9c;
--grid:#303030;--axis:#474747;--border:rgba(255,255,255,.10);--good:#0aac23;--warn:#fbb315;--fail:#dc3c3d;
--na:#9c9c9c;--accent:#338ced}
*{box-sizing:border-box}
html{-webkit-text-size-adjust:100%}
body{margin:0;background:var(--page);color:var(--ink);font:15px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif}
main{max-width:1320px;margin:0 auto;padding:28px 24px 56px}
h1{font-size:26px;line-height:1.2;margin:0 0 6px;font-weight:650;letter-spacing:-.01em}
h2{font-size:18px;margin:38px 0 14px;font-weight:650;display:flex;align-items:center;gap:10px}
h3{font-size:14px;margin:0 0 2px;font-weight:600}
p{margin:0 0 10px}
.sub{color:var(--ink2);font-size:13px;margin:0 0 10px}
.mono{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:12.5px;overflow-wrap:anywhere}
header.top{display:flex;flex-wrap:wrap;gap:20px;align-items:flex-start;justify-content:space-between;
padding-bottom:22px;border-bottom:1px solid var(--border)}
header.top .meta{color:var(--ink2);font-size:13px;display:flex;flex-wrap:wrap;gap:4px 18px;margin-top:8px}
.verdict{display:flex;align-items:center;gap:14px;background:var(--surface);border:1px solid var(--border);
border-radius:12px;padding:14px 18px;min-width:230px}
.verdict .big{font-size:30px;font-weight:700;line-height:1}
.verdict .lab{font-size:12px;color:var(--ink2);text-transform:uppercase;letter-spacing:.06em}
.verdict .icon{width:34px;height:34px}
.badge{display:inline-flex;align-items:center;gap:6px;font-size:12px;font-weight:650;letter-spacing:.04em;
padding:3px 9px 3px 6px;border-radius:999px;border:1px solid var(--border);background:var(--raised);white-space:nowrap}
.badge.PASS{border-color:rgba(10,172,35,.55)}.badge.WARN{border-color:rgba(251,179,21,.6)}
.badge.FAIL{border-color:rgba(220,60,61,.7)}
.tiles{display:grid;grid-template-columns:repeat(auto-fit,minmax(196px,1fr));gap:12px;margin-top:22px}
.tile{background:var(--surface);border:1px solid var(--border);border-radius:12px;padding:14px 16px;
border-top:3px solid var(--na)}
.tile.PASS{border-top-color:var(--good)}.tile.WARN{border-top-color:var(--warn)}.tile.FAIL{border-top-color:var(--fail)}
.tile .name{font-size:12px;color:var(--ink2);text-transform:uppercase;letter-spacing:.06em}
.tile .row{display:flex;align-items:baseline;justify-content:space-between;gap:8px;margin:6px 0 8px}
.tile .score{font-size:28px;font-weight:700;line-height:1}
.tile .score small{font-size:12px;color:var(--ink2);font-weight:500}
.tile .text{font-size:12.5px;color:var(--ink2);line-height:1.4}
.facts{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;margin-top:14px}
.fact{background:var(--surface);border:1px solid var(--border);border-radius:10px;padding:10px 14px}
.fact .k{font-size:11.5px;color:var(--ink2);text-transform:uppercase;letter-spacing:.05em}
.fact .v{font-size:19px;font-weight:650}
.fact .v small{font-size:12px;color:var(--ink2);font-weight:500}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,430px),1fr));gap:14px}
.card{background:var(--surface);border:1px solid var(--border);border-radius:12px;padding:16px 16px 12px;min-width:0}
.card.wide{grid-column:1/-1}
svg.chart{display:block;width:100%;height:auto;touch-action:pan-y;margin-top:6px}
svg.chart.square{max-width:380px;margin:6px auto 0}
svg .grid{stroke:var(--grid);stroke-width:1}svg .axis{stroke:var(--axis);stroke-width:1}
svg .tick{fill:var(--ink2);font-size:11px;font-variant-numeric:tabular-nums}
svg .axis-title{fill:var(--ink2);font-size:11.5px}
svg .band{fill:rgba(220,60,61,.13)}svg .band-label{fill:#f0a0a0;font-size:10.5px}
svg .limit{stroke-width:1.2;stroke-dasharray:3 4}svg .limit-label{fill:var(--ink2);font-size:10.5px}
svg .xh{stroke:var(--ink2);stroke-width:1}
svg .cloud{opacity:.5}svg .marker{stroke:var(--surface);stroke-width:2}
svg .ring{fill:none;stroke-width:1.4;stroke-dasharray:4 4}svg .range{fill:none;stroke:var(--grid)}
svg .target{stroke:var(--ink);stroke-width:1.6;fill:none}
svg.icon{flex:none;fill:none}
.legend{display:flex;flex-wrap:wrap;gap:4px 16px;font-size:12px;color:var(--ink2);margin-top:6px}
.key{display:inline-flex;align-items:center;gap:6px}
.scroll{overflow-x:auto;-webkit-overflow-scrolling:touch}
table{border-collapse:collapse;width:100%;font-size:13px;font-variant-numeric:tabular-nums}
th,td{text-align:left;padding:7px 10px;border-bottom:1px solid var(--border);vertical-align:top}
th{color:var(--ink2);font-weight:600;font-size:11.5px;text-transform:uppercase;letter-spacing:.05em;white-space:nowrap}
td.n,th.n{text-align:right;white-space:nowrap}
tr:last-child td{border-bottom:0}
.empty{color:var(--ink2);font-size:13px;margin:14px 0}
.note{color:var(--ink2);font-size:12.5px;margin:8px 0 0}
.tip{position:fixed;z-index:9;pointer-events:none;background:#262626;border:1px solid var(--border);
border-radius:8px;padding:7px 10px;font-size:12px;box-shadow:0 6px 18px rgba(0,0,0,.5);display:none;
font-variant-numeric:tabular-nums;max-width:260px}
.tip b{font-weight:600}.tip .r{display:flex;align-items:center;gap:7px;white-space:nowrap}
.tip i{width:10px;height:3px;border-radius:2px;display:inline-block}
footer{margin-top:44px;padding-top:16px;border-top:1px solid var(--border);color:var(--ink2);font-size:12px}
@media (max-width:700px){main{padding:18px 14px 40px}h1{font-size:21px}.verdict{width:100%}}
@media print{body{background:#fff;color:#000}.card,.tile,.fact,.verdict{break-inside:avoid}}
"""

# Crosshair and value readout for the line charts. It reads the plot geometry from data attributes and
# the points from the polylines already in the page, so no chart data is duplicated.
SCRIPT = """
(function(){
var tip=document.createElement('div');tip.className='tip';document.body.appendChild(tip);
function num(v){var a=Math.abs(v);return a>=1000?v.toFixed(0):a>=100?v.toFixed(1):a>=1?v.toFixed(2):v.toFixed(3)}
function hide(svg){tip.style.display='none';var x=svg.querySelector('.xh');if(x)x.setAttribute('visibility','hidden')}
document.querySelectorAll('svg.chart.hover').forEach(function(svg){
var d=svg.dataset,x0=+d.x0,x1=+d.x1,y0=+d.y0,y1=+d.y1,l=+d.l,r=+d.r,t=+d.t,b=+d.b;
var lines=[].map.call(svg.querySelectorAll('polyline.s'),function(p){
return{name:p.dataset.name,unit:p.dataset.unit,color:p.getAttribute('stroke'),
pts:p.getAttribute('points').trim().split(/\\s+/).map(function(s){var a=s.split(',');return[+a[0],+a[1]]})}});
var xh=svg.querySelector('.xh');
function move(e){
var box=svg.getBoundingClientRect(),vb=svg.viewBox.baseVal,px=(e.clientX-box.left)/box.width*vb.width;
if(px<l||px>r){hide(svg);return}
var rows={},order=[];
lines.forEach(function(s){var best=null,bd=1e9;
for(var i=0;i<s.pts.length;i++){var dd=Math.abs(s.pts[i][0]-px);if(dd<bd){bd=dd;best=s.pts[i]}}
if(best&&bd<14){if(!(s.name in rows))order.push(s.name);
if(!(s.name in rows)||bd<rows[s.name].d)rows[s.name]={d:bd,v:y0+(b-best[1])/(b-t)*(y1-y0),unit:s.unit,color:s.color}}});
if(!order.length){hide(svg);return}
xh.setAttribute('x1',px);xh.setAttribute('x2',px);xh.setAttribute('y1',t);xh.setAttribute('y2',b);
xh.setAttribute('visibility','visible');
tip.textContent='';
var head=document.createElement('b');head.textContent=num(x0+(px-l)/(r-l)*(x1-x0));tip.appendChild(head);
order.forEach(function(n){var row=document.createElement('div');row.className='r';
var sw=document.createElement('i');sw.style.background=rows[n].color;row.appendChild(sw);
row.appendChild(document.createTextNode(n+': '+num(rows[n].v)+(rows[n].unit?' '+rows[n].unit:'')));tip.appendChild(row)});
tip.style.display='block';
var w=tip.offsetWidth,h=tip.offsetHeight,x=e.clientX+14,y=e.clientY+14;
if(x+w>window.innerWidth-8)x=e.clientX-w-14;if(y+h>window.innerHeight-8)y=e.clientY-h-14;
tip.style.left=Math.max(4,x)+'px';tip.style.top=Math.max(4,y)+'px'}
svg.addEventListener('pointermove',move);svg.addEventListener('pointerdown',move);
svg.addEventListener('pointerleave',function(){hide(svg)});
});
})();
"""


def esc(value) -> str:
    return html.escape(str(value))


def badge(status: str) -> str:
    label = {"NA": "N/A"}.get(status, status)
    return f'<span class="badge {esc(status)}">{status_icon(status)}{esc(label)}</span>'


def _real(value) -> float | None:
    """``value`` as a finite float, or None. A scorecard holds null where a metric was NaN."""
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        return None
    try:
        number = float(value)
    except (OverflowError, ValueError):
        return None
    return number if math.isfinite(number) else None


def fnum(value, spec: str = ".2f") -> str:
    """``format(value, spec)`` for a real number and "n/a" for a missing one.

    Report text is built from scorecard values, and any of them can be null: a metric that came
    out as NaN is stored as null. Formatting null with a number format raises, which used to
    lose the whole report.
    """
    return "n/a" if _real(value) is None else format(value, spec)


def scaled(value, factor: float):
    """``value * factor``, or None when the value is missing."""
    number = _real(value)
    return None if number is None else number * factor


def num(value, digits: int = 2, unit: str = "") -> str:
    if value is None:
        return "n/a"
    if isinstance(value, (int, float)):
        if not isinstance(value, bool) and _real(value) is None:
            return "n/a"
        text = f"{value:.{digits}f}"
        return f"{text} {unit}".strip()
    return esc(value)


def table(headers: list[str], rows: list[list], numeric: tuple[int, ...] = ()) -> str:
    """An HTML table. ``rows`` hold ready HTML fragments. ``numeric`` lists right-aligned columns."""
    if not rows:
        return '<p class="empty">Nothing to list.</p>'
    head = "".join(f'<th class="{"n" if i in numeric else ""}">{esc(h)}</th>' for i, h in enumerate(headers))
    body = "".join("<tr>" + "".join(f'<td class="{"n" if i in numeric else ""}">{cell}</td>'
                                    for i, cell in enumerate(row)) + "</tr>" for row in rows)
    return f'<div class="scroll"><table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>'


def card(title: str, body: str, subtitle: str = "", wide: bool = False) -> str:
    sub = f'<p class="sub">{esc(subtitle)}</p>' if subtitle else ""
    return f'<section class="card{" wide" if wide else ""}"><h3>{esc(title)}</h3>{sub}{body}</section>'


def fact(key: str, value: str, unit: str = "") -> str:
    small = f" <small>{esc(unit)}</small>" if unit else ""
    return f'<div class="fact"><div class="k">{esc(key)}</div><div class="v">{esc(value)}{small}</div></div>'


def page(title: str, body: str) -> str:
    """Wrap ``body`` in the full document. No external script, stylesheet, font or image."""
    return ("<!doctype html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\">\n"
            "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n"
            f"<title>{esc(title)}</title>\n<style>{CSS}</style>\n</head>\n<body>\n<main>\n{body}\n</main>\n"
            f"<script>{SCRIPT}</script>\n</body>\n</html>\n")
