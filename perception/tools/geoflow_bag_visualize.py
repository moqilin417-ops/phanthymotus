#!/usr/bin/env python3
"""Run the gait gate over a recorded bag and draw what it decided.

Reads the same sqlite3 parts as geoflow_card_replay, feeds the real inertial
stream through `GaitGate`, and renders one self-contained HTML file: vertical
specific force and angular speed with the detected stance windows shaded, the
odometry height beside them, and a top-down trajectory.

Nothing here is simulated except the gate's own advice. A bag with no camera
IMU still has a body IMU, and the gate is frame-agnostic: it needs an up vector
in the same frame as the acceleration, which the recorded attitude provides.
"""
import argparse
import json
import math
import sys
from html import escape
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from plugins.rgbd_gait_gate import GaitGate  # noqa: E402
from tools.geoflow_card_replay import decode_string, discover, read_topic  # noqa: E402

G = 9.80665
IMU_TOPIC = '/ubuntu/state/imu'
ODOM_TOPIC = '/ubuntu/bumi_leg_odometry/state/odom'


def rotation(quaternion):
    """xyzw -> rotation matrix. Same convention as the perception stack."""
    x, y, z, w = quaternion
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def load_imu(files, topic):
    rows = []
    for row in read_topic(files, topic):
        try:
            value = json.loads(decode_string(row['data']))
            stamp = value.get('stamp_ns')
            rate = value.get('angular_vel')
            force = value.get('linear_acc')
            attitude = value.get('quaternion')
        except (ValueError, TypeError):
            continue
        if (type(stamp) is not int or not isinstance(rate, list) or not isinstance(force, list)
                or not isinstance(attitude, list) or len(rate) != 3 or len(force) != 3
                or len(attitude) != 4):
            continue
        rows.append(dict(stamp_ns=stamp, rate=np.asarray(rate, float),
                         force=np.asarray(force, float),
                         rotation=rotation(np.asarray(attitude, float))))
    rows.sort(key=lambda row: row['stamp_ns'])
    return rows


def load_odometry(files, topic):
    rows = []
    for row in read_topic(files, topic):
        try:
            value = json.loads(decode_string(row['data']))
            pose = value.get('pose') or {}
            position = pose.get('position')
            stamp = value.get('stamp_ms')
        except (ValueError, TypeError):
            continue
        if type(stamp) is not int or not isinstance(position, list) or len(position) != 3:
            continue
        rows.append(dict(stamp_ns=stamp*1_000_000, position=np.asarray(position, float)))
    rows.sort(key=lambda row: row['stamp_ns'])
    return rows


def analyse(imu, odom):
    """Feed the gate exactly as the filter does, then read what it decided."""
    gate = GaitGate()
    stamps, vertical, speed = [], [], []
    for row in imu:
        up = row['rotation'].T @ np.array([0., 0., 1.])
        value = gate.observe_imu(row['stamp_ns'], row['rate'], row['force'], up)
        if value is None:
            continue
        stamps.append(row['stamp_ns'])
        vertical.append(value)
        speed.append(float(np.linalg.norm(row['rate'])))
    if not stamps:
        raise SystemExit('no usable IMU samples on this topic')
    stamps = np.asarray(stamps, dtype='int64')
    vertical = np.asarray(vertical, float)
    speed = np.asarray(speed, float)
    phases = [gate.window(int(stamp)).phase for stamp in stamps]
    spans = gate.stance_windows(int(stamps[0]), int(stamps[-1])) or []
    impacts = [int(stamp) for stamp, phase in zip(stamps, phases) if phase == 'impact']
    stances = [int(stamp) for stamp, phase in zip(stamps, phases) if phase == 'stance']
    center = float(np.median(vertical))
    spread = float(np.median(np.abs(vertical-center)))
    return dict(stamps=stamps, vertical=vertical, speed=speed, phases=phases,
                spans=spans, impacts=impacts, stances=stances,
                center=center, scale=max(1.4826*spread, .35), gate=gate,
                odom=odom, counts=dict(gate.counts))


# -- rendering ---------------------------------------------------------------

WIDTH, HEIGHT = 940, 190
MARGIN = dict(left=64, right=18, top=18, bottom=34)


def _scale(values, lo, hi, size):
    span = (hi-lo) or 1.
    return [size*(v-lo)/span for v in values]


def _panel(title, unit, x, y, t0, *, shade=None, marks=None, band=None, colour='var(--series-1)'):
    inner_w = WIDTH-MARGIN['left']-MARGIN['right']
    inner_h = HEIGHT-MARGIN['top']-MARGIN['bottom']
    lo, hi = float(np.min(y)), float(np.max(y))
    if band is not None:
        lo, hi = min(lo, band[0]), max(hi, band[1])
    pad = (hi-lo)*.08 or 1.
    lo, hi = lo-pad, hi+pad
    t_lo, t_hi = float(x[0]), float(x[-1])
    px = _scale((x-t_lo)/((t_hi-t_lo) or 1.), 0., 1., inner_w)
    py = [inner_h-_scale([v], lo, hi, inner_h)[0] for v in y]

    def sx(value):
        return MARGIN['left']+inner_w*((value-t_lo)/((t_hi-t_lo) or 1.))

    def sy(value):
        return MARGIN['top']+inner_h-inner_h*(value-lo)/((hi-lo) or 1.)

    parts = [f'<svg viewBox="0 0 {WIDTH} {HEIGHT}" role="img" aria-label="{escape(title)}" '
             f'class="panel" data-x0="{t_lo}" data-x1="{t_hi}">']
    if shade:
        for start, end in shade:
            left, right = sx(start), sx(end)
            parts.append(f'<rect x="{left:.1f}" y="{MARGIN["top"]}" width="{max(right-left, 1):.1f}" '
                         f'height="{inner_h}" class="stance" />')
    for value in (lo, (lo+hi)/2., hi):
        parts.append(f'<line x1="{MARGIN["left"]}" x2="{MARGIN["left"]+inner_w}" '
                     f'y1="{sy(value):.1f}" y2="{sy(value):.1f}" class="grid" />')
        parts.append(f'<text x="{MARGIN["left"]-8}" y="{sy(value)+4:.1f}" class="tick" '
                     f'text-anchor="end">{value:.2f}</text>')
    if band is not None:
        for value in band:
            parts.append(f'<line x1="{MARGIN["left"]}" x2="{MARGIN["left"]+inner_w}" '
                         f'y1="{sy(value):.1f}" y2="{sy(value):.1f}" class="band" />')
    points = ' '.join(f'{MARGIN["left"]+a:.1f},{MARGIN["top"]+b:.1f}' for a, b in zip(px, py))
    parts.append(f'<polyline points="{points}" class="line" stroke="{colour}" />')
    for stamp in marks or ():
        cx = sx(stamp)
        if MARGIN['left'] <= cx <= MARGIN['left']+inner_w:
            parts.append(f'<circle cx="{cx:.1f}" cy="{sy(float(y[np.argmin(np.abs(x-stamp))])):.1f}" '
                         f'r="4" class="impact" />')
    parts.append(f'<text x="{MARGIN["left"]}" y="{HEIGHT-10}" class="tick">0 s</text>')
    parts.append(f'<text x="{MARGIN["left"]+inner_w}" y="{HEIGHT-10}" class="tick" '
                 f'text-anchor="end">{(t_hi-t_lo)/1e9:.1f} s</text>')
    parts.append(f'<text x="{MARGIN["left"]}" y="{MARGIN["top"]-4}" class="title">'
                 f'{escape(title)} <tspan class="unit">({escape(unit)})</tspan></text>')
    parts.append('</svg>')
    return ''.join(parts)


def _trajectory(odom):
    if not odom:
        return '<p class="empty">no odometry on the selected topic</p>'
    positions = np.array([row['position'] for row in odom])
    xy = positions[:, :2]
    lo, hi = xy.min(axis=0), xy.max(axis=0)
    span = float(max(hi-lo)) or 1.
    size, pad = 360., 26.
    def point(value):
        return (pad+size*(value[0]-lo[0])/span, pad+size*(value[1]-lo[1])/span)
    path = ' '.join('%.1f,%.1f' % point(value) for value in xy)
    start, end = point(xy[0]), point(xy[-1])
    return (f'<svg viewBox="0 0 {size+2*pad} {size+2*pad}" class="panel" role="img" '
            f'aria-label="top-down trajectory">'
            f'<rect x="{pad}" y="{pad}" width="{size}" height="{size}" class="plotbox" />'
            f'<polyline points="{path}" class="line" stroke="var(--series-1)" />'
            f'<circle cx="{start[0]:.1f}" cy="{start[1]:.1f}" r="5" class="start" />'
            f'<circle cx="{end[0]:.1f}" cy="{end[1]:.1f}" r="5" class="impact" />'
            f'<text x="{start[0]+9:.1f}" y="{start[1]+4:.1f}" class="tick">起点</text>'
            f'<text x="{end[0]+9:.1f}" y="{end[1]+4:.1f}" class="tick">终点</text>'
            f'</svg>')


def render(analysis, *, bag, imu_topic, odom_topic):
    t0 = int(analysis['stamps'][0])
    seconds = (analysis['stamps']-t0).astype(float)/1e9
    spans = [((start-t0)/1e9, (end-t0)/1e9) for start, end in analysis['spans']]
    impacts = [(stamp-t0)/1e9 for stamp in analysis['impacts']]
    band = (analysis['center']-analysis['scale'], analysis['center']+analysis['scale'])
    odom = analysis['odom']
    odom_t = np.array([(row['stamp_ns']-t0)/1e9 for row in odom]) if odom else np.array([])
    odom_z = np.array([row['position'][2] for row in odom]) if odom else np.array([])
    coverage = sum(end-start for start, end in spans)/((analysis['stamps'][-1]-t0)/1e9 or 1.)*100.
    span_rows = ''.join(
        '<tr><td>%.2f</td><td>%.2f</td><td>%.0f</td></tr>' % (start, end, (end-start)*1000)
        for start, end in spans) or '<tr><td colspan="3">no stance detected</td></tr>'
    panels = []
    panels.append(_panel('竖向比力（扣除重力）', 'm/s²', seconds, analysis['vertical'], t0,
                         shade=spans, marks=impacts, band=band))
    panels.append(_panel('角速度模长', 'rad/s', seconds, analysis['speed'], t0,
                         shade=spans, marks=impacts, colour='var(--series-2)'))
    if odom:
        panels.append(_panel('腿式里程计高度', 'm', odom_t, odom_z, t0,
                             shade=spans, marks=[], colour='var(--series-3)'))
    stats = [
        ('采样', '%d' % len(analysis['stamps'])),
        ('时长', '%.1f s' % seconds[-1]),
        ('支撑段', '%d' % len(spans)),
        ('冲击', '%d' % len(impacts)),
        ('支撑占比', '%.1f %%' % coverage),
        ('竖向中位数', '%.2f m/s²' % analysis['center']),
        ('稳健尺度', '%.2f m/s²' % analysis['scale']),
    ]
    tiles = ''.join('<div class="tile"><span class="k">%s</span><span class="v">%s</span></div>'
                    % (escape(k), escape(v)) for k, v in stats)
    return f'''<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>GeoFlow 数据包回放 · 步态门控</title>
<style>
.viz-root {{ color-scheme: light; --surface-1:#ffffff; --surface-2:#f5f6f8;
  --text-primary:#191919; --text-secondary:#666666; --grid:#e3e5e9;
  --series-1:#257de0; --series-2:#f47230; --series-3:#00b894;
  --stance:rgba(0,138,23,.12); --impact:#ec4647; }}
@media (prefers-color-scheme: dark) {{
  :root:where(:not([data-theme="light"])) .viz-root {{ color-scheme: dark;
    --surface-1:#191919; --surface-2:#232323; --text-primary:#efefef;
    --text-secondary:#9c9c9c; --grid:#333; --series-1:#338ced; --series-2:#e76624;
    --series-3:#00a888; --stance:rgba(10,172,35,.18); --impact:#eb6263; }} }}
:root[data-theme="dark"] .viz-root {{ color-scheme: dark; --surface-1:#191919;
  --surface-2:#232323; --text-primary:#efefef; --text-secondary:#9c9c9c;
  --grid:#333; --series-1:#338ced; --series-2:#e76624; --series-3:#00a888;
  --stance:rgba(10,172,35,.18); --impact:#eb6263; }}
body {{ margin:0; }}
.viz-root {{ background:var(--surface-1); color:var(--text-primary);
  font:14px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif; padding:28px; }}
h1 {{ font-size:20px; margin:0 0 4px; }}
.sub {{ color:var(--text-secondary); margin:0 0 18px; font-size:13px; }}
.tiles {{ display:flex; flex-wrap:wrap; gap:10px; margin-bottom:18px; }}
.tile {{ background:var(--surface-2); border-radius:8px; padding:8px 12px;
  display:flex; flex-direction:column; min-width:96px; }}
.tile .k {{ color:var(--text-secondary); font-size:12px; }}
.tile .v {{ font-size:18px; font-variant-numeric:tabular-nums; }}
.legend {{ display:flex; gap:18px; margin:6px 0 14px; color:var(--text-secondary); font-size:12px; }}
.legend i {{ display:inline-block; width:12px; height:12px; border-radius:3px; margin-right:6px;
  vertical-align:-2px; }}
.panel {{ width:100%; height:auto; display:block; margin-bottom:6px; }}
.grid {{ stroke:var(--grid); stroke-width:1; }}
.band {{ stroke:var(--text-secondary); stroke-width:1; stroke-dasharray:4 4; opacity:.7; }}
.line {{ fill:none; stroke-width:2; stroke-linejoin:round; stroke-linecap:round; }}
.stance {{ fill:var(--stance); }}
.impact {{ fill:var(--impact); stroke:var(--surface-1); stroke-width:2; }}
.start {{ fill:var(--text-secondary); stroke:var(--surface-1); stroke-width:2; }}
.plotbox {{ fill:none; stroke:var(--grid); }}
.tick {{ fill:var(--text-secondary); font-size:11px; }}
.title {{ fill:var(--text-primary); font-size:12px; }}
.unit {{ fill:var(--text-secondary); }}
details {{ margin-top:18px; color:var(--text-secondary); }}
table {{ border-collapse:collapse; font-size:12px; margin-top:8px; }}
th,td {{ text-align:right; padding:3px 12px; border-bottom:1px solid var(--grid); }}
th:first-child,td:first-child {{ text-align:left; }}
.empty {{ color:var(--text-secondary); }}
</style></head>
<body><div class="viz-root">
<h1>GeoFlow 数据包回放 · 步态门控判据</h1>
<p class="sub">包 {escape(bag)} · IMU {escape(imu_topic)} · 里程计 {escape(odom_topic)}</p>
<div class="tiles">{tiles}</div>
<div class="legend">
  <span><i style="background:var(--stance)"></i>检测到的支撑段</span>
  <span><i style="background:var(--impact)"></i>冲击</span>
  <span><i style="background:var(--text-secondary);height:2px;border-radius:0"></i>静默带（中位数 ± 稳健尺度）</span>
</div>
{''.join(panels)}
{_trajectory(odom)}
<details><summary>表格视图：检测到的支撑段</summary>
<table><thead><tr><th>开始 (s)</th><th>结束 (s)</th><th>时长 (ms)</th></tr></thead>
<tbody>{span_rows}</tbody></table></details>
</div></body></html>
'''


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--root', default='.')
    parser.add_argument('--bag', default='bag')
    parser.add_argument('--imu-topic', default=IMU_TOPIC)
    parser.add_argument('--odom-topic', default=ODOM_TOPIC)
    parser.add_argument('--out', default='bumi_replay.html')
    args = parser.parse_args(argv)

    groups = discover(args.root)
    if args.bag not in groups:
        raise SystemExit('bag %r not found; available: %s' % (args.bag, ', '.join(sorted(groups))))
    files = groups[args.bag]
    imu = load_imu(files, args.imu_topic)
    odom = load_odometry(files, args.odom_topic)
    if not imu:
        raise SystemExit('no usable IMU samples on %s' % args.imu_topic)
    analysis = analyse(imu, odom)
    Path(args.out).write_text(render(analysis, bag=args.bag, imu_topic=args.imu_topic,
                                     odom_topic=args.odom_topic), encoding='utf-8')
    print('IMU samples   : %d' % len(analysis['stamps']))
    print('stance spans  : %d' % len(analysis['spans']))
    print('impacts       : %d' % len(analysis['impacts']))
    print('odom samples  : %d' % len(odom))
    print('written       : %s' % args.out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
