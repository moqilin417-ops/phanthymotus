"""Bridge the leg odometry across the gap between two consecutive bags.

The robot recorded continuously but the bag files are split, with tens of
seconds between them that contain no message at all. The fusion only
integrates leg motion between samples <= 1.5 s apart, so a turn made during
that gap is dropped and the next bag starts rotated (here: 51 deg).

When the leg odometry is the *same segment* on both sides, its last pose
before and first pose after the gap are two measurements in one frame. This
publishes, at the recorded leg rate, poses interpolated between exactly those
two measurements (linear in position, slerp in rotation), stamped across the
gap, then exits. The endpoints are measured; how the motion was distributed
inside the gap is not, which is why every sample carries
vendor.reason = 'replay gap bridge (interpolated)'. No images are sent during
the gap, so nothing is mapped at these poses; they only carry the heading.

Refuses to bridge when the segments differ (the driver reset its origin) or
when the gap is longer than --max-gap.

    python3 perception/sim/bridge_gap.py --before ~/data/bumi/bag-main \\
        --after ~/data/bumi/bag-resumed --offset-ns <replay offset>
"""
import argparse
import json
import sqlite3
import time
from pathlib import Path

LEG = '/ubuntu/bumi_leg_odometry/state/odom'
REASON = 'replay gap bridge (interpolated)'


def leg_samples(bag):
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    out = []
    for path in sorted(Path(bag).glob('*.db3')):
        con = sqlite3.connect(f'file:{path}?mode=ro', uri=True)
        try:
            row = con.execute('SELECT id FROM topics WHERE name=?', (LEG,)).fetchone()
            if row:
                for _, data in con.execute('SELECT timestamp, data FROM messages WHERE topic_id=?', (row[0],)):
                    v = json.loads(deserialize_message(data, String).data)
                    if isinstance(v.get('pose'), dict) and type(v.get('stamp_ms')) is int:
                        out.append(v)
        finally:
            con.close()
    out.sort(key=lambda v: v['stamp_ms'])
    return out


def slerp(q0, q1, f):
    import numpy as np
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dot = float(q0 @ q1)
    if dot < 0:
        q1, dot = -q1, -dot
    if dot > .9995:
        q = q0 + f*(q1-q0)
    else:
        th = np.arccos(dot)
        q = (np.sin((1-f)*th)*q0 + np.sin(f*th)*q1) / np.sin(th)
    return (q/np.linalg.norm(q)).tolist()


def plan(before, after, max_gap_s=120.):
    """The bridge packets (bag time), or (None, reason)."""
    import numpy as np
    a, b = leg_samples(before), leg_samples(after)
    if not a or not b:
        return None, 'no leg odometry on one side'
    last, first = a[-1], b[0]
    seg_a, seg_b = last['vendor'].get('segment_id'), first['vendor'].get('segment_id')
    if seg_a != seg_b:
        return None, f'leg odometry segment changed across the gap ({seg_a} -> {seg_b}): not one frame'
    gap_ms = first['stamp_ms'] - last['stamp_ms']
    if not 0 < gap_ms <= max_gap_s*1000:
        return None, f'gap {gap_ms/1000:.1f} s outside 0..{max_gap_s:g} s'
    period_ms = int(np.median(np.diff([v['stamp_ms'] for v in a[-200:]])))
    packets = []
    for stamp in range(last['stamp_ms'] + period_ms, first['stamp_ms'], period_ms):
        f = (stamp - last['stamp_ms']) / gap_ms
        p = dict(last, stamp_ms=stamp)
        p['pose'] = dict(last['pose'],
                         position=[(1-f)*x + f*y for x, y in zip(last['pose']['position'], first['pose']['position'])],
                         quaternion=slerp(last['pose']['quaternion'], first['pose']['quaternion'], f))
        p['twist'] = [None]*6          # unknown inside the gap; do not invent a velocity
        p['vendor'] = dict(last['vendor'], reason=REASON)
        packets.append(p)
    yaw = lambda q: np.degrees(np.arctan2(2*(q[3]*q[2]+q[0]*q[1]), 1-2*(q[1]**2+q[2]**2)))
    summary = dict(gap_s=gap_ms/1000, samples=len(packets), period_ms=period_ms, segment=seg_a,
                   moved_m=float(np.linalg.norm(np.subtract(first['pose']['position'], last['pose']['position']))),
                   turned_deg=float((yaw(first['pose']['quaternion'])-yaw(last['pose']['quaternion'])+180) % 360-180))
    return packets, summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--before', required=True)
    parser.add_argument('--after', required=True)
    parser.add_argument('--offset-ns', type=int, required=True,
                        help='the stamp offset the next replay will apply (whole ms)')
    parser.add_argument('--max-gap', type=float, default=120.)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args(argv)
    if args.offset_ns % 1_000_000:
        raise SystemExit('--offset-ns must be whole milliseconds')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    if not rclpy.ok():
        rclpy.init()
    packets, summary = plan(args.before, args.after, args.max_gap)
    if packets is None:
        print('[bridge] not bridging:', summary, flush=True)
        return 1
    print('[bridge]', json.dumps(summary), flush=True)
    if args.dry_run:
        return 0
    node = Node('sim_gap_bridge')
    pub = node.create_publisher(String, LEG, QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
    time.sleep(.5)
    shift = args.offset_ns // 1_000_000
    # Pace on the shared timeline: each sample goes out when host time reaches
    # its bag stamp plus the offset, exactly where the gap sits between bags.
    sent = 0
    for p in packets:
        host_ms = p['stamp_ms'] + shift
        delay = host_ms/1000 - time.time()
        if delay > 0:
            time.sleep(delay)
        elif delay < -.5:
            continue          # already stale for a real-time consumer
        pub.publish(String(data=json.dumps(dict(p, stamp_ms=host_ms))))
        sent += 1
    packets = packets[:sent] if sent < len(packets) else packets
    print(f'[bridge] sent {len(packets)} interpolated leg samples', flush=True)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
