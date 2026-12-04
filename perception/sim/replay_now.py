"""Publish a Bumi bag's card inputs with every timestamp moved to now.

Why not `ros2 bag play`: the card judges input age against the host wall clock
(`time.time_ns()`, e.g. frames older than 1 s are stale), and the bag carries
hours-old capture stamps. Playing them unchanged makes every frame expire.
The card and native code must not be edited for a replay, so instead one
constant offset (now - first recorded stamp) is added to every capture stamp:

  sensor_msgs/CompressedImage, CameraInfo   header.stamp
  motus.imu/1 JSON (imu_calibrated)         stamp_ns, accel_stamp_ns
  motus.camera_mount/1 JSON (body_mount)    stamp_ns
  motus.odom/1 JSON (bumi_leg_odometry)     stamp_ms   (--leg, the robot's leg odometry)

--planar-gravity (experiment, flat test floor only) additionally declares the
leg odometry `motion_model: "planar"` and attaches `vendor.body_gravity`: the
body-frame up vector R(q)^T [0,0,1] from the nearest recorded body IMU sample
(/ubuntu/state/imu quaternion; same attitude as the leg odometry, measured
residual p95 0.31 deg), stamped with that IMU sample's own shifted capture
time. These are the two fields the fusion needs to enable the repo's
GroundHeight correction; the robot's driver does not send them today.

The offset is a whole number of milliseconds so the ms-stamped leg odometry
moves by exactly the same amount as everything else. A single offset keeps every relative timing (image/IMU skew, gaps, jitter)
bit-exact. Messages go out in recorded receive order, paced by receive time,
so arrival latency also matches the robot. No other field is touched.

    . perception/sim/env.sh
    python3 perception/sim/replay_now.py --bag ~/data/bumi/bag [--rate 1.0]
        [--start 0] [--duration 0] [--no-imu] [--leg [--planar-gravity]]
"""
import argparse
import json
import sqlite3
import sys
import time
from pathlib import Path

import numpy as np

TOPICS = {
    '/ubuntu/camera/color': 'sensor_msgs/msg/CompressedImage',
    '/ubuntu/camera/depth': 'sensor_msgs/msg/CompressedImage',
    '/ubuntu/odometry_input/info': 'sensor_msgs/msg/CameraInfo',
    '/ubuntu/state/imu_calibrated': 'std_msgs/msg/String',
    '/ubuntu/camera/rgbd/body_mount': 'std_msgs/msg/String',
}
LEG = '/ubuntu/bumi_leg_odometry/state/odom'
BODY_IMU = '/ubuntu/state/imu'
# Up-vector bound: measured IMU-vs-leg up residual p95 0.31 deg (~3e-5 rad^2), rounded up.
GRAVITY_VARIANCE_RAD2 = 1e-4
GRAVITY_MAX_SKEW_NS = 50_000_000   # the fusion's own capture-match window
LATE_DROP_S = .5                   # shared timeline: drop messages later than this
JSON_STAMPS = ('stamp_ns', 'accel_stamp_ns')


def rows(shards, topics):
    """(receive_ns, topic, data) for `topics`, merged across shards in receive order."""
    out = []
    for path in shards:
        con = sqlite3.connect(f'file:{path}?mode=ro', uri=True)
        try:
            ids = {i: n for i, n in con.execute('SELECT id, name FROM topics') if n in topics}
            if ids:
                marks = ','.join('?'*len(ids))
                out += [(t, ids[i], d) for i, t, d in con.execute(
                    f'SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN ({marks})', list(ids))]
        finally:
            con.close()
    out.sort(key=lambda r: r[0])
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--bag', required=True)
    parser.add_argument('--rate', type=float, default=1.)
    parser.add_argument('--start', type=float, default=0., help='skip this many seconds of the bag')
    parser.add_argument('--duration', type=float, default=0., help='stop after this many bag seconds; 0 = all')
    parser.add_argument('--lead', type=float, default=2., help='seconds to wait for subscribers before sending')
    parser.add_argument('--start-file', help='load everything, then send once this file exists (no sleep)')
    parser.add_argument('--no-imu', action='store_true')
    parser.add_argument('--leg', action='store_true', help='also replay the recorded leg odometry')
    parser.add_argument('--offset-ns', type=int, default=None,
                        help='fixed bag->host offset (whole ms); several bags then share one timeline')
    parser.add_argument('--from-ns', type=int, default=None,
                        help='skip messages received before this bag time (overlap with a previous bag)')
    parser.add_argument('--mount-rotation', help='JSON from calibrate_mount.py: replace the body_mount rotation with "corrected"')
    parser.add_argument('--mount-pitch-deg', type=float, default=0.,
                        help='calibration: camera pitch relative to body, degrees; rotates the body_mount matrix')
    parser.add_argument('--planar-gravity', action='store_true',
                        help='experiment: declare leg odometry planar and attach body_gravity from the body IMU')
    args = parser.parse_args(argv)
    mount_matrix = None
    if args.mount_rotation:
        mount_matrix = np.asarray(json.loads(Path(args.mount_rotation).read_text())['corrected'], float)
    if args.planar_gravity and not args.leg:
        raise SystemExit('--planar-gravity needs --leg')
    if not args.rate > 0:
        raise SystemExit('--rate must be positive')

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage, CameraInfo
    from std_msgs.msg import String
    classes = {'sensor_msgs/msg/CompressedImage': CompressedImage,
               'sensor_msgs/msg/CameraInfo': CameraInfo, 'std_msgs/msg/String': String}

    topics = dict(TOPICS)
    if args.no_imu:
        topics.pop('/ubuntu/state/imu_calibrated')
    if args.leg:
        topics[LEG] = 'std_msgs/msg/String'
    shards = sorted(Path(args.bag).glob('*.db3'))
    if not shards:
        raise SystemExit(f'no .db3 shards in {args.bag}')
    data = rows(shards, topics)
    if not data:
        raise SystemExit('bag has none of the input topics')
    gravity = None
    if args.planar_gravity:
        from rclpy.serialization import deserialize_message as _de
        from std_msgs.msg import String as _S
        samples = []
        for _, _, raw in rows(shards, {BODY_IMU: None}):
            v = json.loads(_de(raw, _S).data)
            q = v.get('quaternion')
            if type(v.get('stamp_ns')) is int and isinstance(q, list) and len(q) == 4:
                samples.append((v['stamp_ns'], q))
        samples.sort()
        if not samples:
            raise SystemExit('--planar-gravity: bag has no body IMU quaternions')
        imu_t = np.array([t for t, _ in samples])

        def up_at(stamp_ns):
            i = int(np.clip(np.searchsorted(imu_t, stamp_ns), 1, len(imu_t)-1))
            i = i if abs(imu_t[i]-stamp_ns) < abs(imu_t[i-1]-stamp_ns) else i-1
            if abs(imu_t[i]-stamp_ns) > GRAVITY_MAX_SKEW_NS:
                return None
            x, y, z, w = samples[i][1]
            n = (x*x+y*y+z*z+w*w) ** .5
            x, y, z, w = x/n, y/n, z/n, w/n
            # Third row of R(q): world z expressed in the body frame.
            return int(imu_t[i]), [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
        gravity = up_at
    t0 = data[0][0] + int(args.start*1e9)
    t1 = t0 + int(args.duration*1e9) if args.duration > 0 else None
    data = [r for r in data if r[0] >= t0 and (t1 is None or r[0] <= t1)]
    if args.from_ns is not None:
        data = [r for r in data if r[0] >= args.from_ns]
        if not data:
            raise SystemExit('nothing left after --from-ns')

    rclpy.init()
    node = Node('sim_replay_now')
    # Images: reliable, matching what the robot's camera bridge offers; the
    # card's reader accepts reliable writers. IMU/mount: depth-100 reliable.
    reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
    pubs = {t: node.create_publisher(classes[k], t, reliable if k != 'std_msgs/msg/String' else
                                     QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
            for t, k in topics.items()}
    print(f'[replay] {len(data)} messages, {(data[-1][0]-data[0][0])/1e9:.1f} s of bag, rate {args.rate}'
          + (f', waiting for {args.start_file}' if args.start_file else ''), flush=True)
    if args.start_file:
        # The card's ESKF gets a fixed startup budget after its session starts;
        # a cold replay that spends that budget importing and reading SQLite
        # makes every mapping session fall back to visual-only. Load first,
        # then wait for the driver's go signal so frames start immediately.
        deadline = time.monotonic() + 120.
        while not Path(args.start_file).exists():
            if time.monotonic() > deadline:
                raise SystemExit('start-file did not appear')
            time.sleep(.005)
    else:
        time.sleep(args.lead)

    wall0 = time.time_ns()
    # Whole milliseconds: the leg odometry carries only stamp_ms.
    if args.offset_ns is not None:
        if args.offset_ns % 1_000_000:
            raise SystemExit('--offset-ns must be whole milliseconds')
        offset = args.offset_ns
    else:
        offset = (wall0 - t0) // 1_000_000 * 1_000_000   # bag time -> host wall time
    # Pace on the shared timeline: a message is due when host time reaches
    # its bag receive time plus the offset (so a late start does not compress gaps).
    first_due = data[0][0] + offset
    mono0 = time.monotonic_ns() + max(0, first_due - wall0)
    t0 = data[0][0]
    sent, last_report = 0, time.monotonic()
    gravity_sent = [0]
    late_dropped = [0]
    try:
        for receive_ns, topic, raw in data:
            due = mono0 + int((receive_ns - t0) / args.rate)
            delay = (due - time.monotonic_ns()) / 1e9
            if delay > 0:
                time.sleep(delay)
            elif args.offset_ns is not None and delay < -LATE_DROP_S:
                # Shared timeline: a message this far behind its stamp is stale
                # to every real-time consumer. Drop it and catch up, rather than
                # replaying the rest of the bag permanently behind.
                late_dropped[0] += 1
                continue
            kind = topics[topic]
            msg = deserialize_message(raw, classes[kind])
            if kind == 'std_msgs/msg/String':
                packet = json.loads(msg.data)
                for key in JSON_STAMPS:
                    if type(packet.get(key)) is int:
                        packet[key] += offset
                if mount_matrix is not None and topic == '/ubuntu/camera/rgbd/body_mount':
                    packet['matrix'] = mount_matrix.tolist()
                elif args.mount_pitch_deg and topic == '/ubuntu/camera/rgbd/body_mount':
                    # The recorded mount is a pure axis swap: its camera pitch
                    # is uncalibrated, so the measured floor sits ~10 deg off
                    # body level. Rotate the mount about body +y.
                    import numpy as _np
                    t = _np.radians(args.mount_pitch_deg); c_, s_ = _np.cos(t), _np.sin(t)
                    rot = _np.array([[c_, 0., s_, 0.], [0., 1., 0., 0.], [-s_, 0., c_, 0.], [0., 0., 0., 1.]])
                    packet['matrix'] = (rot @ _np.asarray(packet['matrix'], float)).tolist()
                if type(packet.get('stamp_ms')) is int:
                    if gravity is not None and topic == LEG and isinstance(packet.get('pose'), dict):
                        found = gravity(packet['stamp_ms'] * 1_000_000)
                        packet['motion_model'] = 'planar'
                        if found is not None:
                            packet.setdefault('vendor', {})['body_gravity'] = dict(
                                frame_id=packet['pose'].get('child_frame_id', 'base_link'),
                                stamp_ns=found[0] + offset, up=found[1],
                                variance_bound_rad2=GRAVITY_VARIANCE_RAD2)
                            gravity_sent[0] += 1
                    packet['stamp_ms'] += offset // 1_000_000
                msg.data = json.dumps(packet)
            else:
                stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec + offset
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            pubs[topic].publish(msg)
            sent += 1
            if time.monotonic() - last_report > 5:
                last_report = time.monotonic()
                print(f'[replay] bag t={(receive_ns-t0)/1e9:6.1f}s sent={sent}', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'[replay] done, sent {sent}; stamp offset {offset} ns'
              + (f'; leg packets with body_gravity {gravity_sent[0]}' if gravity else '')
              + (f'; dropped late {late_dropped[0]}' if late_dropped[0] else ''), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
