"""Show a map the robot saved (RTAB-Map `0.db`) in rviz2, or export it.

Uses the card's own reader, plugins/pointcloud_slam_snapshot.py (the code the
robot runs when it saves a map): graph-attached nodes only, the database's
optimized poses when present, each node's obstacle/ground cells or its scan.
So what you see is the saved map, not a re-run.

    . perception/sim/env.sh
    python3 perception/sim/show_saved_map.py --list
    python3 perception/sim/show_saved_map.py --map 3f            # publish for rviz2
    python3 perception/sim/show_saved_map.py --map 3f --ply ~/data/bumi/map-3f.ply
    rviz2 -d perception/sim/saved_map.rviz

Publishes (latched) /sim_view/saved_map (PointCloud2, coloured by height) and
/sim_view/saved_graph (nav_msgs/Path through the optimized node poses) in
frame `sim_map`.
"""
import argparse
import sqlite3
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
DATA = Path.home() / 'bumi数据'


def maps():
    found = {}
    for db in sorted(DATA.glob('*/*/data/map-*-rev1/revisions/*/0.db')):
        folder = db.parents[2].name                    # map-<name>-rev1
        found[folder[len('map-'):-len('-rev1')]] = db
    return found


def load(db):
    from plugins.pointcloud_slam_snapshot import _graph_nodes, _plan, _load, _matrix
    import numpy as np
    con = sqlite3.connect(Path(db).resolve().as_uri() + '?mode=ro', uri=True)
    try:
        graph = _graph_nodes(con)
        sources, stride, optimized = _plan(con, graph, max_points=2_000_000)
        clouds = _load(sources, stride)
        loops = con.execute('SELECT count(*) FROM Link WHERE type=1').fetchone()[0]
        poses = {}
        for node_id, pose, *_ in sources:
            m = _matrix(pose)
            if m is not None:
                poses[node_id] = m
    finally:
        con.close()
    points = np.concatenate(clouds) if clouds else np.zeros((0, 3))
    return dict(points=points, poses=dict(sorted(poses.items())), graph=len(graph),
                used=len(sources), optimized=optimized is not None, loops=loops, stride=stride)


def colours(z):
    import numpy as np
    lo, hi = np.percentile(z, [2, 98]) if len(z) else (0, 1)
    t = np.clip((z-lo)/max(hi-lo, 1e-6), 0, 1)
    r = (255*np.clip(1.5-abs(4*t-3), 0, 1)).astype(np.uint32)
    g = (255*np.clip(1.5-abs(4*t-2), 0, 1)).astype(np.uint32)
    b = (255*np.clip(1.5-abs(4*t-1), 0, 1)).astype(np.uint32)
    return (r << 16) | (g << 8) | b


def write_ply(path, points, rgb):
    import numpy as np
    with open(path, 'wb') as f:
        f.write(('ply\nformat binary_little_endian 1.0\nelement vertex %d\n'
                 'property float x\nproperty float y\nproperty float z\n'
                 'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n' % len(points)).encode())
        rec = np.zeros(len(points), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                           ('r', 'u1'), ('g', 'u1'), ('b', 'u1')])
        rec['x'], rec['y'], rec['z'] = points.T
        rec['r'], rec['g'], rec['b'] = (rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255
        f.write(rec.tobytes())


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--map', help='map name (1, 2, 3, 3f) or a path to 0.db')
    parser.add_argument('--ply', help='also write a binary PLY here')
    parser.add_argument('--no-publish', action='store_true')
    args = parser.parse_args(argv)
    found = maps()
    if args.list or not args.map:
        for name, db in found.items():
            info = load(db)
            print(f'map {name:<3} nodes in graph {info["graph"]:>4}  with geometry {info["used"]:>4}  '
                  f'points {len(info["points"]):>8}  loop closures {info["loops"]}  '
                  f'optimized {"yes" if info["optimized"] else "no"}  {db}')
        return
    db = found.get(args.map) or Path(args.map)
    if not Path(db).is_file():
        raise SystemExit(f'unknown map {args.map!r}; have {", ".join(found)}')
    info = load(db)
    points = info['points']
    if not len(points):
        raise SystemExit('map has no geometry')
    import numpy as np
    rgb = colours(points[:, 2])
    span = np.ptp(points, axis=0)
    print(f'[map] {db}\n      {len(points)} points from {info["used"]}/{info["graph"]} graph nodes, '
          f'extent {span[0]:.1f} x {span[1]:.1f} x {span[2]:.1f} m, loop closures {info["loops"]}, '
          f'optimized poses {"yes" if info["optimized"] else "no (raw odometry)"}')
    if args.ply:
        write_ply(args.ply, points, rgb)
        print('[map] wrote', args.ply)
    if args.no_publish:
        return

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2, PointField
    from nav_msgs.msg import Path as PathMsg
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
    rclpy.init()
    node = Node('sim_saved_map')
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    stamp = node.get_clock().now().to_msg()
    msg = PointCloud2()
    msg.header.frame_id, msg.header.stamp = 'sim_map', stamp
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
    msg.fields.append(PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1))
    msg.point_step, msg.is_bigendian, msg.is_dense = 16, False, True
    msg.row_step = 16*len(points)
    msg.data = np.concatenate([points.astype(np.float32), rgb.view(np.float32)[:, None]], 1).tobytes()
    path = PathMsg()
    path.header.frame_id, path.header.stamp = 'sim_map', stamp
    for m in info['poses'].values():
        p = PoseStamped()
        p.header = path.header
        p.pose.position.x, p.pose.position.y, p.pose.position.z = map(float, m[:3, 3])
        p.pose.orientation.w = 1.
        path.poses.append(p)
    node.create_publisher(PointCloud2, '/sim_view/saved_map', latched).publish(msg)
    node.create_publisher(PathMsg, '/sim_view/saved_graph', latched).publish(path)
    anchor = TransformStamped()
    anchor.header.frame_id, anchor.child_frame_id, anchor.header.stamp = 'sim_map', 'sim_map_anchor', stamp
    anchor.transform.rotation.w = 1.
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(anchor)
    print('[map] published /sim_view/saved_map and /sim_view/saved_graph (latched); Ctrl-C to stop', flush=True)
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
