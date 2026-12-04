"""Live rviz2 view of mapping: the card's own map preview and native graph.

Read-only. Converts what the mapping card already publishes while it maps:

  /pointcloud_slam/map (sensor/mapping packet, ~1 Hz)  -> /sim_view/map_cloud  PointCloud2, coloured by height
                                                        -> /sim_view/map_robot PoseStamped (last mapped pose)
  <session>/segment_N/mapGraph (rtabmap_msgs/MapGraph)  -> /sim_view/map_graph  Path through optimized nodes
                                                        -> /sim_view/map_loops MarkerArray (loop / proximity links)

With --start (the VO start JSON: K, depth scale, body_from_camera):

  <segment>/info (ref_id + capture stamp) + replayed colour/depth
                                                        -> /sim_view/map_colour PointCloud2 XYZRGB

  Each new native node is matched by its capture stamp to the replayed
  colour+depth pair, back-projected once, and kept in the node's body frame.
  Every mapGraph rebuilds the coloured map from those clouds at the *current
  optimized* node poses, so colours follow loop-closure corrections.
  world = T_node(body) * body_from_camera * p_camera.

The preview is what the canvas shows: the card's down-sampled cloud of the
current optimized graph. Colour by height makes vertical drift (one floor
drawn as two layers) visible as it happens. Frame: sim_map.

Two map layers are published side by side:

  /sim_view/map_cloud    the card's own preview (what the web canvas shows),
                         uncoloured grey by default; --height-colour restores
                         the height ramp.
  /sim_view/map_colour   the same graph with the recorded colours.

Live on the robot (no start JSON): intrinsics come from
/ubuntu/odometry_input/info, the depth scale from
/ubuntu/odometry_input/camera_meta, and the mount from
/ubuntu/camera/rgbd/body_mount (or --mount with a calibrated rotation):

    . perception/sim/env.sh
    python3 perception/sim/view_mapping.py --mount ~/data/bumi/mount.json &
    rviz2 -d perception/sim/mapping.rviz

Offline replay can still pass --start.
"""
import math
import struct

FIXED = 'sim_map'
HEADER = struct.Struct('<fffBI')


def main(argv=None):
    import argparse
    import json
    import zlib
    from collections import OrderedDict
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--start', help='VO start JSON; enables the true-colour map')
    parser.add_argument('--mount', help='calibrated mount JSON; overrides the camera mount used for colouring')
    parser.add_argument('--voxel', type=float, default=.04)
    parser.add_argument('--max-range', type=float, default=4.)
    parser.add_argument('--stride', type=int, default=4)
    parser.add_argument('--max-points', type=int, default=600_000)
    parser.add_argument('--height-colour', action='store_true',
                        help='colour the raw preview by height instead of flat grey')
    parser.add_argument('--info-topic', default='/ubuntu/odometry_input/info')
    parser.add_argument('--meta-topic', default='/ubuntu/odometry_input/camera_meta')
    parser.add_argument('--mount-topic', default='/ubuntu/camera/rgbd/body_mount')
    parser.add_argument('--live-timeout', type=float, default=15.,
                        help='seconds to wait for live camera info when --start is absent')
    args = parser.parse_args(argv)
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import UInt8MultiArray, ColorRGBA
    from sensor_msgs.msg import PointCloud2, PointField
    from nav_msgs.msg import Path
    from geometry_msgs.msg import PoseStamped, Point, TransformStamped
    from visualization_msgs.msg import Marker, MarkerArray
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
    from tf2_ros import TransformBroadcaster
    from rtabmap_msgs.msg import MapGraph, Info
    from sensor_msgs.msg import CompressedImage
    import cv2

    rclpy.init()
    node = Node('sim_view_mapping')
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_cloud = node.create_publisher(PointCloud2, '/sim_view/map_cloud', latched)
    pub_robot = node.create_publisher(PoseStamped, '/sim_view/map_robot', 10)
    pub_graph = node.create_publisher(Path, '/sim_view/map_graph', latched)
    pub_loops = node.create_publisher(MarkerArray, '/sim_view/map_loops', latched)
    pub_colour = node.create_publisher(PointCloud2, '/sim_view/map_colour', latched)
    state = {'packets': 0, 'graphs': 0, 'graph_topics': set(), 'points': 0, 'nodes': 0, 'loops': 0, 'z': (0., 0.),
             'coloured_nodes': 0, 'unmatched_nodes': 0, 'colour_points': 0}

    camera = None
    if args.start:
        decl = json.loads(open(args.start).read())['start']['camera_info']
        depth_decl = next(d for d in decl.values() if d['format'].startswith('image/depth'))
        K = np.asarray(depth_decl['K'], float).reshape(3, 3)
        h, w = depth_decl['height'], depth_decl['width']
        vs, us = np.mgrid[0:h:args.stride, 0:w:args.stride]
        mount = depth_decl.get('body_from_camera') or next(
            (d.get('body_from_camera') for d in decl.values() if d.get('body_from_camera')), None)
        camera = dict(scale=float(depth_decl.get('depth_scale_m', .001)), shape=(h, w), us=us, vs=vs,
                      rays=np.stack([(us-K[0, 2])/K[0, 0], (vs-K[1, 2])/K[1, 1]], -1),
                      mount=np.asarray(mount, float) if mount is not None else np.eye(4))
        if args.mount:
            camera['mount'] = np.asarray(json.loads(open(args.mount).read())['corrected'], float)
    else:
        # Live robot: learn the camera from the running system before using it.
        import time
        from sensor_msgs.msg import CameraInfo
        from std_msgs.msg import String
        seen = {}

        def on_info(msg):
            seen['K'] = np.asarray(msg.k, float).reshape(3, 3)
            seen['shape'] = (int(msg.height), int(msg.width))

        def on_meta(msg):
            try:
                value = json.loads(msg.data).get('depth_scale')
            except ValueError:
                return
            if isinstance(value, (int, float)) and 0 < value < 1:
                seen['scale'] = float(value)

        def on_mount(msg):
            try:
                packet = json.loads(msg.data)
            except ValueError:
                return
            if isinstance(packet.get('matrix'), list) and len(packet['matrix']) == 4:
                seen.setdefault('mount', np.asarray(packet['matrix'], float))

        node.create_subscription(CameraInfo, args.info_topic, on_info, qos_profile_sensor_data)
        node.create_subscription(String, args.meta_topic, on_meta, qos_profile_sensor_data)
        node.create_subscription(String, args.mount_topic, on_mount, qos_profile_sensor_data)
        deadline = time.monotonic() + args.live_timeout
        while time.monotonic() < deadline and 'K' not in seen:
            rclpy.spin_once(node, timeout_sec=.2)
        if 'K' in seen:
            h, w = seen['shape']
            K = seen['K']
            vs, us = np.mgrid[0:h:args.stride, 0:w:args.stride]
            mount = (np.asarray(json.loads(open(args.mount).read())['corrected'], float)
                     if args.mount else seen.get('mount', np.eye(4)))
            camera = dict(scale=seen.get('scale', .001), shape=(h, w), us=us, vs=vs,
                          rays=np.stack([(us-K[0, 2])/K[0, 0], (vs-K[1, 2])/K[1, 1]], -1),
                          mount=np.asarray(mount, float))
            node.get_logger().info(f'camera {w}x{h}, depth scale {camera["scale"]}, '
                                   f'mount {"calibrated file" if args.mount else "from topic"}')
        else:
            node.get_logger().warn(f'no CameraInfo on {args.info_topic}; true-colour map disabled')
    frames = OrderedDict()    # capture stamp -> {'color': bytes, 'depth': bytes}
    node_clouds = {}          # (segment, node id) -> (body-frame xyz float32, packed rgb uint32)
    last_graph = {}           # segment -> {node id: 4x4}

    def remember(kind, msg):
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        frames.setdefault(stamp, {})[kind] = bytes(msg.data)
        while len(frames) > 200:
            frames.popitem(last=False)

    def nearest(kind, stamp):
        best = min((s for s, f in frames.items() if kind in f), key=lambda s: abs(s-stamp), default=None)
        return frames[best][kind] if best is not None and abs(best-stamp) <= 30_000_000 else None

    def node_cloud(stamp):
        colour, depth = nearest('color', stamp), nearest('depth', stamp)
        if colour is None or depth is None:
            return None
        try:
            z = np.frombuffer(zlib.decompress(depth), '<u2').reshape(camera['shape'])
        except (zlib.error, ValueError):
            return None
        image = cv2.imdecode(np.frombuffer(colour, np.uint8), cv2.IMREAD_COLOR)
        if image is None or image.shape[:2] != camera['shape']:
            return None
        d = z[camera['vs'], camera['us']].astype(np.float32)*camera['scale']
        ok = (d > .2) & (d < args.max_range)
        rays, d = camera['rays'][ok], d[ok]
        cam = np.column_stack([rays[:, 0]*d, rays[:, 1]*d, d])
        body = cam@camera['mount'][:3, :3].T + camera['mount'][:3, 3]
        bgr = image[camera['vs'], camera['us']][ok].astype(np.uint32)
        return body.astype(np.float32), (bgr[:, 2] << 16) | (bgr[:, 1] << 8) | bgr[:, 0]

    def segment_of(topic):
        return topic.rsplit('/', 1)[0]

    def on_info(msg, segment):
        if camera is None or msg.ref_id <= 0 or (segment, msg.ref_id) in node_clouds:
            return
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        cloud = node_cloud(stamp)
        if cloud is None:
            state['unmatched_nodes'] += 1
            return
        node_clouds[(segment, msg.ref_id)] = cloud
        state['coloured_nodes'] += 1

    def matrix(pose):
        q, p = pose.orientation, pose.position
        x, y, z, w = q.x, q.y, q.z, q.w
        m = np.eye(4)
        m[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
        m[:3, 3] = p.x, p.y, p.z
        return m

    def rebuild_colour():
        voxels = {}
        for segment, poses in last_graph.items():
            for node_id, pose in poses.items():
                cloud = node_clouds.get((segment, node_id))
                if cloud is None:
                    continue
                world = cloud[0]@pose[:3, :3].T.astype(np.float32) + pose[:3, 3].astype(np.float32)
                keys = np.floor(world/args.voxel).astype(np.int64)
                _, first = np.unique(keys, axis=0, return_index=True)
                for key, value in zip(map(tuple, keys[first]), cloud[1][first]):
                    voxels[key] = value
        if not voxels:
            return
        if len(voxels) > args.max_points:
            voxels = dict(list(voxels.items())[-args.max_points:])
        xyz = (np.array(list(voxels.keys()), np.float32)+.5)*args.voxel
        rgb = np.fromiter(voxels.values(), np.uint32, len(voxels))
        msg = PointCloud2()
        msg.header.frame_id, msg.header.stamp = FIXED, node.get_clock().now().to_msg()
        msg.height, msg.width = 1, len(xyz)
        msg.fields = [PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
        msg.fields.append(PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1))
        msg.point_step, msg.row_step, msg.is_bigendian, msg.is_dense = 16, 16*len(xyz), False, True
        msg.data = np.concatenate([xyz, rgb.view(np.float32)[:, None]], 1).tobytes()
        pub_colour.publish(msg)
        state['colour_points'] = len(xyz)

    def colours(z):
        lo, hi = (np.percentile(z, 2), np.percentile(z, 98)) if len(z) else (0., 1.)
        t = np.clip((z-lo)/max(hi-lo, 1e-6), 0, 1)
        r = (255*np.clip(1.5-abs(4*t-3), 0, 1)).astype(np.uint32)
        g = (255*np.clip(1.5-abs(4*t-2), 0, 1)).astype(np.uint32)
        b = (255*np.clip(1.5-abs(4*t-1), 0, 1)).astype(np.uint32)
        return (r << 16) | (g << 8) | b

    def on_map(msg):
        data = bytes(msg.data)
        if len(data) < HEADER.size:
            return
        x, y, display_yaw, _flags, count = HEADER.unpack_from(data)
        body = data[HEADER.size:HEADER.size + 12*count]
        if len(body) != 12*count or count == 0:
            return
        points = np.frombuffer(body, '<f4').reshape(-1, 3)
        cloud = PointCloud2()
        cloud.header.frame_id = FIXED
        cloud.header.stamp = node.get_clock().now().to_msg()
        cloud.height, cloud.width = 1, count
        cloud.fields = [PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
        cloud.fields.append(PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1))
        cloud.point_step, cloud.row_step, cloud.is_bigendian, cloud.is_dense = 16, 16*count, False, True
        rgb = (np.full(count, (170 << 16) | (170 << 8) | 170, np.uint32) if not args.height_colour
               else colours(points[:, 2]))
        cloud.data = np.concatenate([points, rgb.view(np.float32)[:, None]], 1).astype(np.float32).tobytes()
        pub_cloud.publish(cloud)
        robot = PoseStamped()
        robot.header = cloud.header
        robot.pose.position.x, robot.pose.position.y = float(x), float(y)
        yaw = -display_yaw  # the packet stores the renderer's negated yaw
        robot.pose.orientation.z, robot.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        pub_robot.publish(robot)
        # A moving frame for rviz2's follower view: the camera tracks the
        # robot, so new map parts never drift out of the window.
        follow = TransformStamped()
        follow.header = cloud.header
        follow.child_frame_id = 'sim_map_robot'
        follow.transform.translation.x, follow.transform.translation.y = float(x), float(y)
        follow.transform.translation.z = float(np.median(points[-2000:, 2])) if count else 0.
        follow.transform.rotation = robot.pose.orientation
        mover.sendTransform(follow)
        state.update(packets=state['packets']+1, points=count, z=(float(np.percentile(points[:, 2], 2)),
                                                                 float(np.percentile(points[:, 2], 98))))

    def on_graph(msg, segment=None):
        if not msg.poses_id:
            return
        if segment is not None:
            last_graph[segment] = {i: matrix(p) for i, p in zip(msg.poses_id, msg.poses) if i > 0}
        path = Path()
        path.header.frame_id = FIXED
        path.header.stamp = node.get_clock().now().to_msg()
        where = {}
        for node_id, pose in sorted(zip(msg.poses_id, msg.poses), key=lambda item: item[0]):
            if node_id <= 0:
                continue
            p = PoseStamped()
            p.header = path.header
            p.pose = pose
            path.poses.append(p)
            where[node_id] = pose.position
        pub_graph.publish(path)
        lines = {1: Marker(), 2: Marker()}   # RTAB-Map Link.type 1 loop closure, 2 proximity
        colour = {1: ColorRGBA(r=1., g=.2, b=.2, a=.9), 2: ColorRGBA(r=.2, g=.8, b=1., a=.6)}
        for kind, marker in lines.items():
            marker.header = path.header
            marker.ns, marker.id, marker.type, marker.action = ('loop', 'proximity')[kind-1], kind, Marker.LINE_LIST, Marker.ADD
            marker.scale.x, marker.color = .02 if kind == 1 else .01, colour[kind]
            marker.pose.orientation.w = 1.
        loops = 0
        for link in msg.links:
            if link.type in lines and link.from_id in where and link.to_id in where:
                a, b = where[link.from_id], where[link.to_id]
                lines[link.type].points += [Point(x=a.x, y=a.y, z=a.z), Point(x=b.x, y=b.y, z=b.z)]
                loops += link.type == 1
        pub_loops.publish(MarkerArray(markers=list(lines.values())))
        state.update(graphs=state['graphs']+1, nodes=len(path.poses), loops=loops)
        if camera is not None:
            rebuild_colour()

    def discover():
        # Each mapping segment has its own namespace; follow new ones as they appear.
        for name, types in node.get_topic_names_and_types():
            if name.endswith('/mapGraph') and 'rtabmap_msgs/msg/MapGraph' in types and name not in state['graph_topics']:
                state['graph_topics'].add(name)
                segment = segment_of(name)
                node.create_subscription(MapGraph, name, lambda m, s=segment: on_graph(m, s), latched)
                node.create_subscription(Info, segment + '/info', lambda m, s=segment: on_info(m, s),
                                         qos_profile_sensor_data)
                node.get_logger().info(f'following {name} and {segment}/info')

    anchor = TransformStamped()
    anchor.header.frame_id, anchor.child_frame_id = FIXED, 'sim_map_anchor'
    anchor.header.stamp = node.get_clock().now().to_msg()
    anchor.transform.rotation.w = 1.
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(anchor)
    mover = TransformBroadcaster(node)
    node.create_subscription(UInt8MultiArray, '/pointcloud_slam/map', on_map, qos_profile_sensor_data)
    if camera is not None:
        node.create_subscription(CompressedImage, '/ubuntu/camera/color', lambda m: remember('color', m),
                                 qos_profile_sensor_data)
        node.create_subscription(CompressedImage, '/ubuntu/camera/depth', lambda m: remember('depth', m),
                                 qos_profile_sensor_data)
    node.create_timer(2., discover)
    node.create_timer(5., lambda: node.get_logger().info(
        f"previews {state['packets']} points {state['points']} height p2..p98 "
        f"{state['z'][0]:+.2f}..{state['z'][1]:+.2f} m | graph nodes {state['nodes']} loops {state['loops']} | "
        f"colour nodes {state['coloured_nodes']} (unmatched {state['unmatched_nodes']}) points {state['colour_points']}"))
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
