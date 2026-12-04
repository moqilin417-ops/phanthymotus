"""Give a saved map its recorded colours and write a coloured PLY.

For every graph node of a saved map, match the node's capture stamp to the
replayed colour and depth frames, back-project one depth frame, place it in the
map with the node's *optimized* pose, and voxel-downsample. The geometry is the
same map the viewer shows; only colour is added, so a wall drawn twice keeps
both colours and the double surface is visible at once.

The image data comes from the bag (colour + depth are compressed). Node stamps
were shifted onto the replay timeline, so pass the shift the mapping run used:

    . perception/sim/env.sh
    python3 perception/sim/colorize_map.py \
        --map ~/data/bumi/maps/maps/<id>/revisions/1/0.db \
        --bags ~/data/bumi/bag ~/data/bumi/bag-main ~/data/bumi/bag-resumed \
        --offset-ns <from the run log: "stamp offset ... ns"> \
        --mount ~/data/bumi/mount.json \
        --out ~/data/bumi/map-colour.ply
"""
import argparse
import json
import sqlite3
import sys
import zlib
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

COLOR = '/ubuntu/camera/color'
DEPTH = '/ubuntu/camera/depth'


def bag_frames(bags, topic, cls):
    from rclpy.serialization import deserialize_message
    out = []
    for bag in bags:
        for path in sorted(Path(bag).glob('*.db3')):
            con = sqlite3.connect(f'file:{path}?mode=ro', uri=True)
            try:
                row = con.execute('SELECT id FROM topics WHERE name=?', (topic,)).fetchone()
                if row:
                    out += con.execute('SELECT timestamp, data FROM messages WHERE topic_id=?', (row[0],)).fetchall()
            finally:
                con.close()
    out.sort(key=lambda r: r[0])
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--map', required=True, help='saved 0.db of one map segment')
    parser.add_argument('--bags', nargs='+', required=True)
    parser.add_argument('--offset-ns', type=int, required=True)
    parser.add_argument('--mount', required=True, help='mount JSON used for this map (calibrate_mount.py)')
    parser.add_argument('--start', help='VO start JSON for K and depth scale (default: bag.start-leg.json beside the first bag)')
    parser.add_argument('--out', required=True)
    parser.add_argument('--voxel', type=float, default=.03)
    parser.add_argument('--stride', type=int, default=2)
    parser.add_argument('--max-range', type=float, default=6.)
    parser.add_argument('--max-skew-ms', type=float, default=30.)
    args = parser.parse_args(argv)

    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage
    import cv2
    from plugins.pointcloud_slam_snapshot import _optimized_poses, _matrix

    start_file = Path(args.start) if args.start else Path(args.bags[0]).parent / (Path(args.bags[0]).name + '.start-leg.json')
    decl = json.loads(start_file.read_text())['start']['camera_info']
    depth_decl = next(d for d in decl.values() if d['format'].startswith('image/depth'))
    K = np.asarray(depth_decl['K'], float).reshape(3, 3)
    h, w = int(depth_decl['height']), int(depth_decl['width'])
    scale = float(depth_decl.get('depth_scale_m', .001))
    mount = np.asarray(json.loads(Path(args.mount).read_text())['corrected'], float)
    vs, us = np.mgrid[0:h:args.stride, 0:w:args.stride]
    rays = np.stack([(us - K[0, 2]) / K[0, 0], (vs - K[1, 2]) / K[1, 1]], -1)

    colour = bag_frames(args.bags, COLOR, None)
    depth = bag_frames(args.bags, DEPTH, None)
    # Node stamps are seconds on the replay timeline; bag frames are ns.
    c_t = np.array([r[0] for r in colour]) / 1e9; d_t = np.array([r[0] for r in depth]) / 1e9

    db = Path(args.map)
    con = sqlite3.connect(db.resolve().as_uri() + '?mode=ro', uri=True)
    poses = _optimized_poses(con) or {}
    stamps = dict(con.execute('select id,stamp from Node where id>0'))
    con.close()
    nodes = [i for i in sorted(poses) if i in stamps]
    print(f'[colour] {len(nodes)} optimized nodes, {len(colour)} colour and {len(depth)} depth frames')

    offset_s = args.offset_ns / 1e9
    max_skew = args.max_skew_ms / 1e3
    voxels = {}
    matched = skipped = 0
    for n, i in enumerate(nodes):
        t = stamps[i] - offset_s
        ci = int(np.clip(np.searchsorted(c_t, t), 1, len(c_t) - 1))
        ci = ci if abs(c_t[ci] - t) < abs(c_t[ci-1] - t) else ci - 1
        di = int(np.clip(np.searchsorted(d_t, t), 1, len(d_t) - 1))
        di = di if abs(d_t[di] - t) < abs(d_t[di-1] - t) else di - 1
        if abs(c_t[ci] - t) > max_skew or abs(d_t[di] - t) > max_skew:
            skipped += 1
            continue
        try:
            raw = zlib.decompress(bytes(deserialize_message(depth[di][1], CompressedImage).data))
            z = np.frombuffer(raw, '<u2').reshape(h, w)[vs, us].astype(np.float32) * scale
        except (zlib.error, ValueError):
            skipped += 1
            continue
        img = cv2.imdecode(np.frombuffer(bytes(deserialize_message(colour[ci][1], CompressedImage).data), np.uint8),
                           cv2.IMREAD_COLOR)
        if img is None or img.shape[:2] != (h, w):
            skipped += 1
            continue
        ok = (z > .2) & (z < args.max_range)
        if not ok.any():
            skipped += 1
            continue
        r, zz = rays[ok], z[ok]
        cam = np.column_stack([r[:, 0] * zz, r[:, 1] * zz, zz])
        node_pts = cam @ mount[:3, :3].T + mount[:3, 3]
        pose = np.asarray(poses[i])
        world = node_pts @ pose[:3, :3].T + pose[:3, 3]
        bgr = img[vs, us][ok].astype(np.uint32)
        packed = (bgr[:, 2] << 16) | (bgr[:, 1] << 8) | bgr[:, 0]
        keys = np.floor(world / args.voxel).astype(np.int64)
        _, first = np.unique(keys, axis=0, return_index=True)
        for key, value in zip(map(tuple, keys[first]), packed[first]):
            voxels[key] = value
        matched += 1
        if n % 100 == 0:
            print(f'  {n}/{len(nodes)} nodes, {len(voxels)} voxels', flush=True)

    if not voxels:
        raise SystemExit('no coloured voxels; check the offset and frames')
    xyz = (np.array(list(voxels.keys()), np.int64) + .5) * args.voxel
    rgb = np.fromiter(voxels.values(), np.uint32, len(voxels))
    rec = np.zeros(len(xyz), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('r', 'u1'), ('g', 'u1'), ('b', 'u1')])
    rec['x'], rec['y'], rec['z'] = xyz.T
    rec['r'], rec['g'], rec['b'] = (rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255
    out = Path(args.out)
    with open(out, 'wb') as f:
        f.write(('ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n'
                 'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n' % len(xyz)).encode())
        f.write(rec.tobytes())
    print(f'[colour] matched {matched} nodes, skipped {skipped}; {len(xyz)} points -> {out}')


if __name__ == '__main__':
    main()
