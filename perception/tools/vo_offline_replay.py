#!/usr/bin/env python3
"""Run both VO paths over a recorded bag, offline, and compare them.

What actually executes here is the perception stack's own Python layer:

  fused    EstimateGate's sibling — ShortTermFusion (ESKF), the gait gate,
           the visual covariance limits and the sample contract
  bridge   the GeoFlow card's conversion, verbatim from
           plugins/geoflow_slam_contract.py

What is replayed rather than executed: the native RGB-D estimator. Its output
is read from the bag as `nav_msgs/Odometry` — the same message a GeoFlow
container would publish. There is no aarch64 RTAB-Map binary and no GeoFlow
build on a Windows laptop, and pretending otherwise would make the numbers
meaningless.

So the comparison answers one honest question: given the same measured poses,
what does each downstream path do with them — and does the gait gate change the
height estimate. It does not answer whether GeoFlow's own tracking is better
than RTAB-Map's; that needs both binaries on the robot.
"""
import argparse
import json
import math
import sys
from collections import deque
from html import escape
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from plugins.geoflow_slam_contract import sample as bridge_sample  # noqa: E402
from plugins.rgbd_fusion import (SIGMA_LIMIT_M, ShortTermFusion,  # noqa: E402
                                 observation_covariance, pose_values)
from tools.geoflow_card_replay import decode_odometry, decode_string, discover, read_topic  # noqa: E402

IMU_TOPIC = '/ubuntu/state/imu_calibrated'
VISUAL_TOPIC = '/rgbd_11cc3096ddd3/visual'
FRAME = 'camera_optical'
SEGMENT = 'offline_vo'
# CaptureObservations.IMU_JOIN_GRACE_NS; mirrored so this tool needs no ROS.
IMU_JOIN_GRACE_NS = 150_000_000

# observation_quality() with the image heuristics already satisfied: no images
# are decoded here, and inventing a quality score would be worse than stating
# that the bag carries no usable pixels for this offline path.
_USABLE = dict(visual_usable=True, weight=1., depth_fraction=.5,
               contrast=30., sharpness=100., reason='usable')


def load_imu(files, topic):
    packets = []
    for row in read_topic(files, topic):
        try:
            packet = json.loads(decode_string(row['data']))
        except (ValueError, TypeError):
            continue
        if not isinstance(packet, dict) or packet.get('schema') != 'motus.imu/1':
            continue
        packets.append(packet)
    return packets


def load_visual(files, topic):
    poses = []
    for row in read_topic(files, topic):
        try:
            value = decode_odometry(row['data'])
        except (ValueError, TypeError, IndexError):
            continue
        poses.append(value)
    return poses


def pose_sample(decoded):
    """The recorded native pose in the shape ShortTermFusion accepts."""
    return dict(position=list(decoded['position']),
                quaternion=list(decoded['rotation']),
                frame_id=SEGMENT+'_odom', child_frame_id=FRAME,
                covariance=list(decoded['covariance']), quality_weight=1.)


def fused_branch(imu, visual, K):
    """ESKF + gait gate, fed the recorded IMU and measured poses."""
    fusion = ShortTermFusion(SEGMENT, FRAME, 'offline', K)
    events = [(row['stamp_ns'], 0, row) for row in imu]
    events += [(row['stamp_ns'], 1, row) for row in visual]
    events.sort(key=lambda item: (item[0], item[1]))
    samples, faults = [], []
    # A 4x4 placeholder costs nothing and keeps `depth.copy()` valid when the
    # filter records a visual reference; geometry assistance is disabled.
    color = np.zeros((4, 4, 3), np.uint8)
    depth = np.zeros((4, 4), np.uint16)
    # Like CaptureObservations, a frame is handed over only once an IMU sample
    # at or after its stamp has arrived (or the join grace has passed): the
    # ESKF needs the IMU to bracket every visual stamp. Feeding frames in pure
    # stamp order would leave every frame one IMU sample short.
    pending = deque()
    # The runtime feeds the measured native result cadence to the fusion
    # (median of the last 32 intervals, after 5); without it the frame
    # silence bound falls back to 500 ms and a normal 3 Hz gap resets evidence.
    intervals, previous = deque(maxlen=32), None

    def release(frame_stamp, row, now_ns):
        visual, reason = _runtime_visual(pose_sample(row))
        samples.append(fusion.observe_frame(
            frame_stamp, color, depth, visual, now_ns, reason=reason,
            image_quality=_USABLE))

    for stamp, kind, row in events:
        try:
            if kind == 0:
                fusion.observe_imu(row, stamp+1_000_000)
            else:
                pending.append((stamp, row))
                if previous is not None and stamp > previous:
                    intervals.append(stamp-previous)
                    if len(intervals) >= 5:
                        fusion.result_period_ns = int(np.median(intervals))
                previous = stamp
            while pending and (kind == 0 and stamp >= pending[0][0] or
                               stamp-pending[0][0] > IMU_JOIN_GRACE_NS):
                frame_stamp, frame_row = pending.popleft()
                release(frame_stamp, frame_row, max(stamp, frame_stamp)+1_000_000)
        except (ValueError, TypeError, KeyError, np.linalg.LinAlgError) as error:
            faults.append(dict(stamp_ns=stamp, kind=kind, error=str(error)[:120]))
            if len(faults) > 20:
                break
    for frame_stamp, frame_row in pending:
        try:
            release(frame_stamp, frame_row, frame_stamp+IMU_JOIN_GRACE_NS)
        except (ValueError, TypeError, KeyError, np.linalg.LinAlgError) as error:
            faults.append(dict(stamp_ns=frame_stamp, kind=1, error=str(error)[:120]))
    return samples, fusion, faults


def _runtime_visual(pose):
    """The runtime's `_visual`: an unusable native pose is no observation."""
    try:
        pose_values(pose)
        observation_covariance(pose)
    except (ValueError, TypeError, AttributeError, np.linalg.LinAlgError):
        return None, 'invalid visual pose or covariance'
    return pose, None


def bridge_branch(visual):
    """The GeoFlow card's conversion over the same measured poses."""
    samples = []
    for row in visual:
        segment = 'geoflow_offline'
        converted = bridge_sample(row['stamp_ns'], SEGMENT+'_odom', FRAME,
                                  row['position'], row['rotation'], row['covariance'],
                                  segment, segment)
        if converted is not None:
            samples.append(converted)
    return samples


def metrics(samples, *, label):
    poses = [(item['vendor']['motus_slam']['stamp_ns'], item['pose'])
             for item in samples if item.get('pose')]
    if not poses:
        return dict(label=label, tracked=0, total=len(samples), reason='no tracking pose')
    stamps = np.array([stamp for stamp, _ in poses], dtype='int64')
    xyz = np.array([pose['position'] for _, pose in poses], float)
    z = xyz[:, 2]
    steps = np.linalg.norm(np.diff(xyz, axis=0), axis=1) if len(xyz) > 1 else np.array([0.])
    return dict(label=label, tracked=len(poses), total=len(samples),
                duration_s=round((stamps[-1]-stamps[0])/1e9, 2),
                z_std_m=round(float(z.std()), 4),
                z_range_m=round(float(z.max()-z.min()), 4),
                path_m=round(float(steps.sum()), 3),
                max_step_m=round(float(steps.max()), 3),
                jump_count=int((steps > 1.).sum()),
                first_ns=int(stamps[0]), last_ns=int(stamps[-1]),
                series=dict(stamp_ns=[int(s) for s in stamps],
                            position=[[round(float(v), 4) for v in row] for row in xyz]))


# -- rendering ---------------------------------------------------------------

WIDTH, HEIGHT = 940, 240
MARGIN = dict(left=66, right=18, top=16, bottom=34)


def _line(series, t0, t1, colour, value, lo, hi):
    inner_w = WIDTH-MARGIN['left']-MARGIN['right']
    inner_h = HEIGHT-MARGIN['top']-MARGIN['bottom']
    stamps = np.array(series['stamp_ns'], float)
    values = np.array([value(row) for row in series['position']], float)
    xy = []
    for stamp, v in zip(stamps, values):
        x = MARGIN['left']+inner_w*((stamp-t0)/((t1-t0) or 1.))
        y = MARGIN['top']+inner_h-inner_h*((v-lo)/((hi-lo) or 1.))
        xy.append('%.1f,%.1f' % (x, y))
    return '<polyline points="%s" class="line" stroke="%s" />' % (' '.join(xy), colour)


def _panel(title, unit, series_list, value):
    values = [value(row) for item in series_list for row in item['position']]
    lo, hi = float(min(values)), float(max(values))
    pad = (hi-lo)*.12 or .01
    lo, hi = lo-pad, hi+pad
    t0 = min(item['stamp_ns'][0] for item in series_list)
    t1 = max(item['stamp_ns'][-1] for item in series_list)
    inner_w = WIDTH-MARGIN['left']-MARGIN['right']
    inner_h = HEIGHT-MARGIN['top']-MARGIN['bottom']
    parts = ['<svg viewBox="0 0 %d %d" class="panel" role="img" aria-label="%s">'
             % (WIDTH, HEIGHT, escape(title))]
    for v in (lo, (lo+hi)/2., hi):
        y = MARGIN['top']+inner_h-inner_h*((v-lo)/((hi-lo) or 1.))
        parts.append('<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" class="grid" />'
                     % (MARGIN['left'], MARGIN['left']+inner_w, y, y))
        parts.append('<text x="%d" y="%.1f" class="tick" text-anchor="end">%.3f</text>'
                     % (MARGIN['left']-8, y+4, v))
    colours = ('var(--series-1)', 'var(--series-2)')
    for item, colour in zip(series_list, colours):
        parts.append(_line(item, t0, t1, colour, value, lo, hi))
    parts.append('<text x="%d" y="%d" class="title">%s <tspan class="unit">(%s)</tspan></text>'
                 % (MARGIN['left'], MARGIN['top']-3, escape(title), escape(unit)))
    parts.append('<text x="%d" y="%d" class="tick">0 s</text>'
                 % (MARGIN['left'], HEIGHT-10))
    parts.append('<text x="%d" y="%d" class="tick" text-anchor="end">%.1f s</text>'
                 % (MARGIN['left']+inner_w, HEIGHT-10, (t1-t0)/1e9))
    parts.append('</svg>')
    return ''.join(parts)


def _trajectories(series_list):
    size, pad = 330., 28.
    points = [np.array(item['position'], float)[:, :2] for item in series_list]
    allxy = np.concatenate(points)
    lo, hi = allxy.min(axis=0), allxy.max(axis=0)
    span = float(max(hi-lo)) or 1.

    def project(xy):
        return [(pad+size*(x-lo[0])/span, pad+size*(y-lo[1])/span) for x, y in xy]

    parts = ['<svg viewBox="0 0 %d %d" class="panel" role="img" aria-label="trajectories">'
             % (size+2*pad, size+2*pad),
             '<rect x="%d" y="%d" width="%d" height="%d" class="plotbox" />'
             % (pad, pad, size, size)]
    colours = ('var(--series-1)', 'var(--series-2)')
    for xy, colour in zip(points, colours):
        path = ' '.join('%.1f,%.1f' % p for p in project(xy))
        parts.append('<polyline points="%s" class="line" stroke="%s" />' % (path, colour))
    parts.append('</svg>')
    return ''.join(parts)


def render(fused, bridge, *, bag):
    tiles = []
    for item in (fused, bridge):
        tiles.append('<div class="tile"><span class="k">%s</span><span class="v">%d/%d</span>'
                     '<span class="k">tracking</span></div>'
                     % (escape(item['label']), item.get('tracked', 0), item.get('total', 0)))
        if 'z_std_m' in item:
            tiles.append('<div class="tile"><span class="k">%s 高度标准差</span><span class="v">%.3f m</span></div>'
                         % (escape(item['label']), item['z_std_m']))
            tiles.append('<div class="tile"><span class="k">%s 轨迹长度</span><span class="v">%.2f m</span></div>'
                         % (escape(item['label']), item['path_m']))
            tiles.append('<div class="tile"><span class="k">%s 跳变</span><span class="v">%d</span></div>'
                         % (escape(item['label']), item['jump_count']))
    series = [item['series'] for item in (fused, bridge) if 'series' in item]
    panels = ''
    if series:
        panels += _panel('高度 z', 'm', series, lambda row: row[2])
        panels += _distance_panel(series)
        panels += _trajectories(series)
    rows = ''.join('<tr><td>%s</td><td>%d</td><td>%d</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td></tr>'
                   % (escape(item['label']), item.get('tracked', 0), item.get('total', 0),
                      item.get('duration_s', '—'), item.get('z_std_m', '—'),
                      item.get('path_m', '—'), item.get('jump_count', '—'))
                   for item in (fused, bridge))
    return f'''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<title>离线 VO 回放 · RTAB 融合 vs GeoFlow 桥接</title>
<style>
.viz-root {{ color-scheme: light; --surface-1:#fff; --surface-2:#f5f6f8; --text-primary:#191919;
  --text-secondary:#666; --grid:#e3e5e9; --series-1:#257de0; --series-2:#f47230; }}
@media (prefers-color-scheme: dark) {{ :root:where(:not([data-theme="light"])) .viz-root {{
  color-scheme: dark; --surface-1:#191919; --surface-2:#232323; --text-primary:#efefef;
  --text-secondary:#9c9c9c; --grid:#333; --series-1:#338ced; --series-2:#e76624; }} }}
:root[data-theme="dark"] .viz-root {{ color-scheme: dark; --surface-1:#191919; --surface-2:#232323;
  --text-primary:#efefef; --text-secondary:#9c9c9c; --grid:#333; --series-1:#338ced; --series-2:#e76624; }}
body {{ margin:0; }} .viz-root {{ background:var(--surface-1); color:var(--text-primary);
  font:14px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif; padding:28px; }}
h1 {{ font-size:20px; margin:0 0 4px; }} .sub {{ color:var(--text-secondary); margin:0 0 18px; font-size:13px; }}
.tiles {{ display:flex; flex-wrap:wrap; gap:10px; margin-bottom:18px; }}
.tile {{ background:var(--surface-2); border-radius:8px; padding:8px 12px; display:flex;
  flex-direction:column; min-width:110px; }}
.tile .k {{ color:var(--text-secondary); font-size:12px; }} .tile .v {{ font-size:18px; font-variant-numeric:tabular-nums; }}
.legend {{ display:flex; gap:18px; margin:6px 0 14px; color:var(--text-secondary); font-size:12px; }}
.legend i {{ display:inline-block; width:12px; height:12px; border-radius:3px; margin-right:6px; vertical-align:-2px; }}
.panel {{ width:100%; height:auto; display:block; margin-bottom:6px; }}
.grid {{ stroke:var(--grid); }} .line {{ fill:none; stroke-width:2; stroke-linejoin:round; stroke-linecap:round; }}
.plotbox {{ fill:none; stroke:var(--grid); }} .tick {{ fill:var(--text-secondary); font-size:11px; }}
.title {{ fill:var(--text-primary); font-size:12px; }} .unit {{ fill:var(--text-secondary); }}
table {{ border-collapse:collapse; font-size:12px; margin-top:14px; }}
th,td {{ text-align:right; padding:3px 14px; border-bottom:1px solid var(--grid); }}
th:first-child,td:first-child {{ text-align:left; }}
</style></head><body><div class="viz-root">
<h1>离线 VO 回放：RTAB 融合路径 vs GeoFlow 桥接路径</h1>
<p class="sub">包 {escape(bag)} · 位姿源为录包中的原生 RGB-D 里程计；本地不运行 aarch64 二进制</p>
<div class="tiles">{''.join(tiles)}</div>
<div class="legend">
  <span><i style="background:var(--series-1)"></i>融合路径（ESKF + 步态门控）</span>
  <span><i style="background:var(--series-2)"></i>桥接路径（GeoFlow 卡片转换）</span>
</div>
{panels}
<table><thead><tr><th>路径</th><th>tracking 帧</th><th>总帧</th><th>时长 (s)</th>
<th>z 标准差 (m)</th><th>路程 (m)</th><th>跳变</th></tr></thead><tbody>{rows}</tbody></table>
</div></body></html>
'''


def _distance_panel(series_list):
    """Cumulative path length, computed per series rather than per sample."""
    prepared = []
    for item in series_list:
        xyz = np.array(item['position'], float)
        travelled = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xyz, axis=0), axis=1))]
        prepared.append(dict(stamp_ns=item['stamp_ns'],
                             position=[[float(v)] for v in travelled]))
    return _panel('累计路程', 'm', prepared, lambda row: row[0])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--root', default='.')
    parser.add_argument('--bag', default='bag')
    parser.add_argument('--imu-topic', default=IMU_TOPIC)
    parser.add_argument('--visual-topic', default=VISUAL_TOPIC)
    parser.add_argument('--out', default='vo_offline.html')
    parser.add_argument('--json-out', default=None)
    args = parser.parse_args(argv)

    groups = discover(args.root)
    if args.bag not in groups:
        raise SystemExit('bag %r not found; available: %s' % (args.bag, ', '.join(sorted(groups))))
    files = groups[args.bag]
    imu = load_imu(files, args.imu_topic)
    visual = load_visual(files, args.visual_topic)
    if not visual:
        raise SystemExit('no visual poses on %s' % args.visual_topic)
    K = np.array([[500., 0., 319.5], [0., 500., 239.5], [0., 0., 1.]])

    samples, fusion, faults = fused_branch(imu, visual, K)
    fused = metrics(samples, label='融合路径')
    fused['fusion_state'] = fusion.state
    fused['fusion_reason'] = fusion.reason
    fused['faults'] = faults[:10]
    bridge = metrics(bridge_branch(visual), label='桥接路径')

    report = dict(bag=args.bag, imu_samples=len(imu), visual_samples=len(visual),
                  fused=fused, bridge=bridge)
    Path(args.out).write_text(render(fused, bridge, bag=args.bag), encoding='utf-8')
    if args.json_out:
        Path(args.json_out).write_text(json.dumps(report, ensure_ascii=False, indent=2),
                                       encoding='utf-8')
    print('视觉位姿     : %d' % len(visual))
    print('IMU 包       : %d' % len(imu))
    print('融合路径     : %d/%d tracking, z σ %.4f m, 状态 %s'
          % (fused.get('tracked', 0), fused.get('total', len(samples)),
             fused.get('z_std_m', float('nan')), fusion.state))
    print('桥接路径     : %d/%d tracking' % (bridge.get('tracked', 0), bridge.get('total', 0)))
    if faults:
        print('融合故障     : %d（首个：%s）' % (len(faults), faults[0]['error']))
    print('written      : %s' % args.out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
