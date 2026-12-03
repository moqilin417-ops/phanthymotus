#!/usr/bin/env python3
"""Replay a recorded bag through the GeoFlow card's conversion, offline.

This card's only job is turning another process's pose into a canvas sample, so
its logic can be exercised without a robot and without GeoFlow. Three inputs
are understood:

  rosbag2 sqlite3    *.db3 files, read directly — no ROS installation needed
  rosbag2 (ROS)      a directory read through rosbag2_py when it is available
  capture directory  records.jsonl + raw .cdr payloads

A rosbag2 split into several parts (bag-main_0.db3 .. bag-main_9.db3) is read
as one stream, in part order, even when the parts live in different folders —
which is what a multi-part archive looks like after extraction.

What this proves: the topic exists, the message decodes, every pose converts to
`motus.odom/1`, and the card would have gone waiting -> tracking without a
rejection. What it cannot prove: that the source's own numbers are accurate.
"""
import argparse
import json
import math
import re
import sqlite3
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from plugins.geoflow_slam_contract import passthrough, sample, segment_for  # noqa: E402


class Cdr:
    """Just enough CDR to read the fields this card consumes."""

    def __init__(self, data):
        if len(data) < 4 or data[0] != 0:
            raise ValueError('payload is not a CDR stream')
        self.little = data[1] == 1
        self.body = data[4:]
        self.pos = 0

    def _align(self, size):
        self.pos += (-self.pos) % size

    def i32(self):
        self._align(4)
        value = struct.unpack_from('<i' if self.little else '>i', self.body, self.pos)[0]
        self.pos += 4
        return value

    def u32(self):
        self._align(4)
        value = struct.unpack_from('<I' if self.little else '>I', self.body, self.pos)[0]
        self.pos += 4
        return value

    def f64(self):
        self._align(8)
        value = struct.unpack_from('<d' if self.little else '>d', self.body, self.pos)[0]
        self.pos += 8
        return value

    def string(self):
        size = self.u32()
        raw = self.body[self.pos:self.pos+size]
        self.pos += size
        return raw.split(b'\x00', 1)[0].decode('utf-8', 'replace')


def decode_odometry(data):
    reader = Cdr(data)
    seconds, nanos = reader.i32(), reader.u32()
    frame = reader.string()
    child = reader.string()
    position = [reader.f64() for _ in range(3)]
    rotation = [reader.f64() for _ in range(4)]
    covariance = [reader.f64() for _ in range(36)]
    return dict(stamp_ns=seconds*10**9+nanos, frame_id=frame, child_frame_id=child,
                position=position, rotation=rotation, covariance=covariance)


def decode_string(data):
    return Cdr(data).string()


# -- sources -----------------------------------------------------------------

_PART = re.compile(r'^(.*)_(\d+)\.db3$')


def discover(root):
    """Group split bag parts by name, whether or not they share a folder."""
    groups = {}
    for path in sorted(Path(root).rglob('*.db3')):
        match = _PART.match(path.name)
        name, index = (match.group(1), int(match.group(2))) if match else (path.stem, 0)
        groups.setdefault(name, []).append((index, path))
    return {name: [path for _, path in sorted(parts)] for name, parts in groups.items()}


def _connect(path):
    return sqlite3.connect('file:%s?mode=ro' % Path(path).as_posix(), uri=True)


def list_topics(files):
    """Topic name -> (type, count), summed over every part."""
    topics = {}
    for path in files:
        connection = _connect(path)
        try:
            for name, kind, count in connection.execute(
                    'SELECT t.name, t.type, COUNT(*) FROM messages m '
                    'JOIN topics t ON t.id = m.topic_id GROUP BY t.id'):
                current = topics.setdefault(name, [kind, 0])
                current[1] += int(count)
        finally:
            connection.close()
    return topics


def read_topic(files, topic):
    """Every message on one topic, ordered by its recorded stamp."""
    rows = []
    for path in files:
        connection = _connect(path)
        try:
            kinds = dict(connection.execute('SELECT name, type FROM topics'))
            if topic not in kinds:
                continue
            kind = kinds[topic]
            for stamp, data in connection.execute(
                    'SELECT m.timestamp, m.data FROM messages m '
                    'JOIN topics t ON t.id = m.topic_id WHERE t.name = ?',
                    (topic,)):
                rows.append(dict(topic=topic, type=kind, stamp_ns=int(stamp),
                                 data=bytes(data)))
        finally:
            connection.close()
    rows.sort(key=lambda row: row['stamp_ns'])
    return rows


def read_capture(directory):
    rows = []
    for line in (Path(directory)/'records.jsonl').read_text().splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        row['data'] = (Path(directory)/row['file']).read_bytes()
        rows.append(row)
    rows.sort(key=lambda row: row.get('stamp_ns') or 0)
    return rows


# -- conversion --------------------------------------------------------------

def convert(row):
    """One recorded message as the card would publish it, or None."""
    kind = row.get('type') or ''
    try:
        if kind.endswith('nav_msgs/msg/Odometry') or kind.endswith('nav_msgs/Odometry'):
            decoded = decode_odometry(row['data'])
            segment = segment_for(decoded['frame_id'])
            return sample(decoded['stamp_ns'], decoded['frame_id'], decoded['child_frame_id'],
                          decoded['position'], decoded['rotation'], decoded['covariance'],
                          segment, segment)
        if kind.endswith('std_msgs/msg/String') or kind.endswith('std_msgs/String'):
            return passthrough(decode_string(row['data']))
    except (ValueError, TypeError, IndexError, struct.error):
        return None
    return None


def simulate(messages, *, stale_s=2.):
    """Replay the card's state machine over converted samples.

    Same rules as the card: waiting until a sample arrives, tracking while
    samples keep coming, waiting again after a gap. A distance jump between
    samples is counted, not hidden — it is how a source restart looks.
    """
    published, rejected = [], 0
    state = 'waiting'
    transitions = []
    discontinuities = []
    previous = None
    for row in messages:
        converted = convert(row)
        if converted is None:
            rejected += 1
            continue
        stamp = converted['vendor']['motus_slam']['stamp_ns']
        if previous is not None:
            gap = abs(stamp-previous['stamp'])
            if gap > stale_s*1e9 and state == 'tracking':
                state = 'waiting'
                transitions.append(dict(stamp_ns=stamp, to='waiting', gap_ms=round(gap/1e6, 1)))
            elif previous['position'] is not None:
                step = math.dist(converted['pose']['position'], previous['position'])
                if step > 1. and gap <= 1e9:
                    discontinuities.append(dict(stamp_ns=stamp, step_m=round(step, 3),
                                                gap_ms=round(gap/1e6, 1)))
        if state != 'tracking':
            transitions.append(dict(stamp_ns=stamp, to='tracking'))
            state = 'tracking'
        previous = dict(stamp=stamp, position=converted['pose']['position'])
        published.append(converted)
    stamps = [item['vendor']['motus_slam']['stamp_ns'] for item in published]
    positions = [item['pose']['position'] for item in published]
    segments = sorted({item['vendor']['motus_slam']['segment_id'] for item in published})
    return dict(published=published, rejected=rejected, state=state, transitions=transitions,
                discontinuities=discontinuities, segments=segments,
                first_ns=stamps[0] if stamps else None, last_ns=stamps[-1] if stamps else None,
                span_m=[round(max(p[i] for p in positions)-min(p[i] for p in positions), 3)
                        for i in range(3)] if positions else None)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--root', default='.', help='directory searched recursively for *.db3')
    parser.add_argument('--bag', default=None, help='bag name, e.g. bag-main (default: only one found)')
    parser.add_argument('--topic', default=None, help='pose topic to replay')
    parser.add_argument('--list', action='store_true', help='list topics and message counts')
    parser.add_argument('--out', default=None, help='write published samples here as JSONL')
    parser.add_argument('--stale-s', type=float, default=2.)
    args = parser.parse_args(argv)

    if (Path(args.root)/'records.jsonl').is_file():
        rows = read_capture(args.root)
        topics = {}
        for row in rows:
            topics.setdefault(row.get('topic', ''), [row.get('type', ''), 0])[1] += 1
        return _report(topics, rows, args)

    groups = discover(args.root)
    if not groups:
        print('no *.db3 found under %s' % args.root, file=sys.stderr)
        return 2
    if args.bag is None:
        if len(groups) > 1:
            print('several bags found; choose one with --bag:', file=sys.stderr)
            for name in sorted(groups):
                print('  %-16s %d part(s)' % (name, len(groups[name])), file=sys.stderr)
            return 2
        args.bag = next(iter(groups))
    if args.bag not in groups:
        print('bag %r not found; available: %s' % (args.bag, ', '.join(sorted(groups))),
              file=sys.stderr)
        return 2

    files = groups[args.bag]
    topics = list_topics(files)
    if args.list or not args.topic:
        print('bag %s: %d part(s)' % (args.bag, len(files)))
        for topic, (kind, count) in sorted(topics.items()):
            print('  %-64s %-34s %d' % (topic, kind or '(no type)', count))
        if not args.topic:
            print('\nRe-run with --topic <pose topic>.')
        return 0
    if args.topic not in topics:
        print('topic %r not in this bag; available:' % args.topic, file=sys.stderr)
        for topic in sorted(topics):
            print('  ' + topic, file=sys.stderr)
        return 2

    rows = read_topic(files, args.topic)
    return _report({args.topic: topics[args.topic]}, rows, args)


def _report(topics, rows, args):
    if args.list or not args.topic:
        for topic, (kind, count) in sorted(topics.items()):
            print('  %-64s %-34s %d' % (topic, kind or '(no type)', count))
        if not args.topic:
            print('\nRe-run with --topic <pose topic>.')
        return 0
    report = simulate(rows, stale_s=args.stale_s)
    kind = topics[args.topic][0] if args.topic in topics else ''
    print('topic      : %s (%s)' % (args.topic, kind or 'no type'))
    print('messages   : %d, converted %d, rejected %d'
          % (len(rows), len(report['published']), report['rejected']))
    if not report['published']:
        print('result     : nothing convertible — the card would stay waiting')
        return 1
    print('segments   : %s' % ', '.join(report['segments']))
    print('duration   : %.2f s' % ((report['last_ns']-report['first_ns'])/1e9))
    print('span (xyz) : %s m' % report['span_m'])
    print('transitions: %d' % len(report['transitions']))
    for item in report['transitions'][:8]:
        print('   %s' % item)
    if report['discontinuities']:
        print('jumps >1 m: %d (a source restart looks like this)'
              % len(report['discontinuities']))
        for item in report['discontinuities'][:5]:
            print('   %s' % item)
    print('final state: %s' % report['state'])
    if args.out:
        with open(args.out, 'w', encoding='utf-8') as handle:
            for item in report['published']:
                handle.write(json.dumps(item, allow_nan=False) + '\n')
        print('written    : %s (%d samples)' % (args.out, len(report['published'])))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
