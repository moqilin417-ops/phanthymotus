"""Build `rgbd_odometry` start arguments from what a Bumi bag measured.

Every geometry value is read from a recorded topic, never typed in:

  K, D, width, height, distortion  <- /ubuntu/odometry_input/info (CameraInfo)
  frame_id                         <- CameraInfo header / image headers
  depth scale                      <- /ubuntu/odometry_input/camera_meta
  body_from_camera                 <- /ubuntu/camera/rgbd/body_mount
  image formats                    <- CompressedImage.format of the first frames

Fields the bag does not carry are omitted, not guessed. The output is the
argument dict `RgbdOdometryPlugin.dispatch('rgbd_odometry', ...)` takes, and it
is validated with the card's own `validate_start_inputs` before it is written.

    python3 perception/sim/make_start_args.py --bag ~/data/bumi/bag \
        --out ~/data/bumi/bag.start.json [--no-imu]
"""
import argparse
import json
import sqlite3
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

COLOR, DEPTH = '/ubuntu/camera/color', '/ubuntu/camera/depth'
INFO, META, MOUNT = ('/ubuntu/odometry_input/info', '/ubuntu/odometry_input/camera_meta',
                     '/ubuntu/camera/rgbd/body_mount')
IMU = '/ubuntu/state/imu_calibrated'
LEG = '/ubuntu/bumi_leg_odometry/state/odom'


def first(paths, topic, cls=None):
    """First message on `topic` across shards (deserialized, or raw String data)."""
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    for path in sorted(paths):
        con = sqlite3.connect(f'file:{path}?mode=ro', uri=True)
        try:
            row = con.execute('SELECT id FROM topics WHERE name=?', (topic,)).fetchone()
            if row is None:
                continue
            hit = con.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp LIMIT 1',
                              (row[0],)).fetchone()
        finally:
            con.close()
        if hit is not None:
            msg = deserialize_message(hit[0], cls or String)
            return msg if cls else json.loads(msg.data)
    return None


def build(bag, imu=True, leg=False, mount_pitch_deg=0.):
    from sensor_msgs.msg import CameraInfo, CompressedImage
    shards = sorted(Path(bag).glob('*.db3'))
    if not shards:
        raise SystemExit(f'no .db3 shards in {bag}')
    info, meta, mount = first(shards, INFO, CameraInfo), first(shards, META), first(shards, MOUNT)
    color, depth = first(shards, COLOR, CompressedImage), first(shards, DEPTH, CompressedImage)
    if info is None or color is None or depth is None:
        raise SystemExit('bag lacks CameraInfo or RGB-D images')
    if 'jpeg' not in color.format.lower():
        raise SystemExit(f'color is {color.format!r}, card needs image/jpeg')
    if '16uc1' not in depth.format.lower() or 'zlib' not in depth.format.lower():
        raise SystemExit(f'depth is {depth.format!r}, card needs 16-bit zlib depth')
    if bytes(depth.data[:1]) != b'\x78':
        raise SystemExit('depth payload is not a bare zlib stream (compressedDepth header?)')
    frames = {info.header.frame_id, color.header.frame_id, depth.header.frame_id}
    if len(frames) != 1:
        raise SystemExit(f'color/depth/info frames differ {frames}: depth is not registered to color')
    frame = frames.pop()
    sources = {'K/D/size': INFO, 'frame_id': 'CameraInfo/CompressedImage headers'}
    vendor = dict(frame_id=frame, registration='registered_rectified')
    shared = dict(schema='motus.camera/1', id='/ubuntu/camera/rgbd/rectified',
                  width=int(info.width), height=int(info.height),
                  K=[float(v) for v in info.k], D=[float(v) for v in info.d],
                  distortion_model=info.distortion_model or 'plumb_bob')
    if mount and mount.get('status') == 'available' and mount.get('child_frame') == frame:
        matrix = np.asarray(mount['matrix'], float)
        if mount_pitch_deg:
            # The recorded mount is a pure axis swap: its camera pitch is not
            # calibrated, so the measured floor sits ~10 deg off body level.
            # Correct it by rotating about body +y (right-handed, z up).
            import numpy as _np
            t = _np.radians(mount_pitch_deg); c, s_ = _np.cos(t), _np.sin(t)
            rot = _np.array([[c, 0., s_, 0.], [0., 1., 0., 0.], [-s_, 0., c, 0.], [0., 0., 0., 1.]])
            matrix = rot @ matrix
            sources['mount_pitch_deg'] = mount_pitch_deg
        shared['body_from_camera'] = matrix.tolist()
        sources['body_from_camera'] = MOUNT
        # As on the robot: declare the live mount stream, so the VO card
        # reports body poses (rgbd_body_* segments, pose_reference body),
        # which is what the mapping card consumed when the bag was recorded.
        # Every field is the first recorded mount packet, plus its topic.
        vendor['body_mount'] = {k: v for k, v in mount.items()
                                if k not in ('matrix', 'stamp_ns')} | {'topic': MOUNT}
        sources['vendor.body_mount'] = MOUNT
    declarations = {COLOR: dict(shared, topic=COLOR, format='image/jpeg', vendor=dict(vendor)),
                    DEPTH: dict(shared, topic=DEPTH, format='image/depth-zlib',
                                vendor=dict(vendor, depth_source='measured'))}
    if meta and isinstance(meta.get('depth_scale'), (int, float)):
        declarations[DEPTH]['depth_scale_m'] = float(meta['depth_scale'])
        sources['depth_scale_m'] = META
    # Same inputs the robot connected: depth, colour, camera IMU and (with
    # leg=True) the leg odometry as external state/odom, which the card fuses.
    topics = [COLOR, DEPTH] + ([IMU] if imu else []) + ([LEG] if leg else [])
    bindings = ({IMU: 'sensor/imu'} if imu else {}) | ({LEG: 'state/odom'} if leg else {})
    if leg:
        sources['external odometry'] = LEG
    args = dict(action='start', instance_id='sim', input_topics=topics, input_topic=COLOR,
                camera_info=declarations, input_bindings=bindings)
    from plugins.rgbd_odometry_contract import validate_start_inputs
    calibration = validate_start_inputs(declarations, topics, imu, bindings=args['input_bindings'])
    return args, sources, calibration


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--bag', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--no-imu', action='store_true', help='visual-only start (standard Bumi)')
    parser.add_argument('--leg', action='store_true', help='also connect the recorded leg odometry')
    parser.add_argument('--mount-pitch-deg', type=float, default=0.,
                        help='calibration correction: camera pitch relative to body, degrees')
    args = parser.parse_args(argv)
    start, sources, calibration = build(args.bag, imu=not args.no_imu, leg=args.leg,
                                        mount_pitch_deg=args.mount_pitch_deg)
    Path(args.out).write_text(json.dumps(dict(start=start, sources=sources), indent=1))
    print('written', args.out)
    for key, topic in sources.items():
        print(f'  {key:<17} <- {topic}')
    print('  validated: color', calibration['color_topic'], 'depth', calibration['depth_topic'],
          'imu', calibration.get('imu_topic'), 'external', calibration.get('external_topic'),
          'frame', calibration['frame_id'])


if __name__ == '__main__':
    main()
