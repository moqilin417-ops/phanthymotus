"""Live rviz2 view of a replay: card trajectory, native trajectory, camera.

Read-only bridge. Subscribes to what the card and its native child already
publish and re-publishes it in types rviz2 shows without extra plugins:

  card  <root>/state/odom (motus.odom/1 JSON) -> /sim_view/card_path   nav_msgs/Path
                                              -> /sim_view/card_pose   geometry_msgs/PoseStamped
  native /<segment>/visual (nav_msgs/Odometry)-> /sim_view/native_path nav_msgs/Path
  /ubuntu/camera/color (JPEG)                 -> /sim_view/color       sensor_msgs/Image (every Nth)
  native /<segment>/odom_local_map            -> /sim_view/native_local_map  PointCloud2
         (the F2M feature map RTAB-Map tracks against; green = matched now)
  depth + colour at card poses                -> /sim_view/dense_map  PointCloud2 XYZRGB
         (keyframes back-projected with the card's own pose, voxel-filtered;
          a view of what the poses imply, not a SLAM map: no loop closure)

Subscribing to odom_local_map makes the native child build that cloud; it does
not change its estimate.

Everything is drawn in one fixed frame `sim_odom` (each card segment has its
own odom frame id; a restart starts a new path). Nothing feeds back into the
card. Run alongside run_card.py and replay_now.py:

    . perception/sim/env.sh
    python3 perception/sim/view_live.py &
    rviz2 -d perception/sim/replay.rviz
"""
import argparse
import json

FIXED = 'sim_odom'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--card', default='/rgbd_odometry/i_73696d/state/odom', help='card state/odom topic')
    parser.add_argument('--image-every', type=int, default=3, help='forward one colour frame in N')
    parser.add_argument('--start', help='start JSON (K, depth scale) from make_start_args.py; enables dense map')
    parser.add_argument('--voxel', type=float, default=.03, help='dense map voxel size, m')
    parser.add_argument('--max-range', type=float, default=4., help='dense map depth cut-off, m')
    parser.add_argument('--stride', type=int, default=4, help='use every Nth depth pixel')
    parser.add_argument('--max-points', type=int, default=400_000)
    args = parser.parse_args(argv)

    import numpy as np
    import cv2
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry, Path
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import CompressedImage, Image, PointCloud2, PointField
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    import zlib
    from collections import OrderedDict

    rclpy.init()
    node = Node('sim_view')
    card_path, native_path = Path(), Path()
    card_path.header.frame_id = native_path.header.frame_id = FIXED
    pub_card = node.create_publisher(Path, '/sim_view/card_path', 10)
    pub_pose = node.create_publisher(PoseStamped, '/sim_view/card_pose', 10)
    pub_native = node.create_publisher(Path, '/sim_view/native_path', 10)
    pub_image = node.create_publisher(Image, '/sim_view/color', qos_profile_sensor_data)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_local = node.create_publisher(PointCloud2, '/sim_view/native_local_map', latched)
    pub_dense = node.create_publisher(PointCloud2, '/sim_view/dense_map', latched)

    camera = None
    if args.start:
        decl = json.loads(open(args.start).read())['start']['camera_info']
        depth_decl = next(d for d in decl.values() if d['format'].startswith('image/depth'))
        K = np.asarray(depth_decl['K'], float).reshape(3, 3)
        h, w = depth_decl['height'], depth_decl['width']
        vs, us = np.mgrid[0:h:args.stride, 0:w:args.stride]
        camera = dict(scale=float(depth_decl.get('depth_scale_m', .001)), shape=(h, w), us=us, vs=vs,
                      rays=np.stack([(us-K[0, 2])/K[0, 0], (vs-K[1, 2])/K[1, 1]], -1))
    frames = OrderedDict()          # capture stamp -> {'color': bytes, 'depth': bytes}
    voxels = {}                     # voxel index -> packed rgb
    last_key = {'stamp': None, 'p': None, 'R': None}
    state = {'segment': None, 'native_topic': None, 'frames': 0, 'native': 0, 'card': 0, 'images': 0,
             'keyframes': 0, 'unmatched': 0}

    def cloud(points, rgb=None):
        msg = PointCloud2()
        msg.header.frame_id = FIXED
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.height, msg.width = 1, len(points)
        fields = [PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
        if rgb is None:
            data = np.asarray(points, np.float32)
        else:
            fields.append(PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1))
            data = np.concatenate([np.asarray(points, np.float32),
                                   np.asarray(rgb, np.uint32).view(np.float32)[:, None]], 1)
        msg.fields, msg.is_bigendian, msg.is_dense = fields, False, True
        msg.point_step = 4*len(fields); msg.row_step = msg.point_step*msg.width
        msg.data = np.ascontiguousarray(data, np.float32).tobytes()
        return msg

    def on_local_map(msg):
        # Native publishes in its segment odom frame, the same frame as the paths.
        msg.header.frame_id = FIXED
        pub_local.publish(msg)

    def rotation(q):
        x, y, z, w = q
        return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                         [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                         [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

    def frame_near(stamp):
        # The card stamps a pair with the later of its colour/depth captures,
        # so the two images usually sit on different stamps: match each kind.
        pair = {}
        for kind in ('color', 'depth'):
            best = min((s for s, f in frames.items() if kind in f), key=lambda s: abs(s-stamp), default=None)
            if best is None or abs(best-stamp) > 30_000_000:
                state['unmatched'] += 1
                return None
            pair[kind] = frames[best][kind]
        return pair

    def add_keyframe(stamp, p, R):
        f = frame_near(stamp)
        if f is None:
            return
        try:
            depth = np.frombuffer(zlib.decompress(f['depth']), '<u2').reshape(camera['shape'])
        except (zlib.error, ValueError):
            return
        color = cv2.imdecode(np.frombuffer(f['color'], np.uint8), cv2.IMREAD_COLOR)
        if color is None or color.shape[:2] != camera['shape']:
            return
        z = depth[camera['vs'], camera['us']].astype(np.float32)*camera['scale']
        ok = (z > .2) & (z < args.max_range)
        if not ok.any():
            return
        rays, z = camera['rays'][ok], z[ok]
        local = np.column_stack([rays[:, 0]*z, rays[:, 1]*z, z])
        world = local@R.T + p
        bgr = color[camera['vs'], camera['us']][ok].astype(np.uint32)
        packed = (bgr[:, 2] << 16) | (bgr[:, 1] << 8) | bgr[:, 0]
        keys = np.floor(world/args.voxel).astype(np.int64)
        for key, value in zip(map(tuple, keys), packed):
            voxels[key] = value
        while len(voxels) > args.max_points:
            voxels.pop(next(iter(voxels)))
        index = np.array(list(voxels.keys()), np.float32)
        pub_dense.publish(cloud((index+.5)*args.voxel, np.fromiter(voxels.values(), np.uint32, len(voxels))))
        state['keyframes'] += 1

    def maybe_keyframe(stamp, position, quaternion):
        if camera is None:
            return
        p, R = np.asarray(position, float), rotation(quaternion)
        k = last_key
        if k['p'] is not None:
            moved = np.linalg.norm(p-k['p'])
            turned = np.degrees(np.arccos(np.clip((np.trace(k['R'].T@R)-1)/2, -1, 1)))
            if moved < .08 and turned < 4. and stamp-k['stamp'] < 1_000_000_000:
                return
        k.update(stamp=stamp, p=p, R=R)
        add_keyframe(stamp, p, R)

    def stamped(stamp_ns, position, quaternion):
        msg = PoseStamped()
        msg.header.frame_id = FIXED
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(stamp_ns), 10**9)
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, position)
        q = msg.pose.orientation
        q.x, q.y, q.z, q.w = map(float, quaternion)
        return msg

    def on_native(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(np.isfinite([p.x, p.y, p.z, q.w])) or (q.x, q.y, q.z, q.w) == (0., 0., 0., 0.):
            return  # RTAB-Map's lost marker (zero quaternion, 9999 covariance)
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        state['native'] += 1
        native_path.poses.append(stamped(stamp, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))
        native_path.header.stamp = msg.header.stamp
        pub_native.publish(native_path)

    def on_card(msg):
        try:
            value = json.loads(msg.data)
        except ValueError:
            return
        pose = value.get('pose')
        slam = (value.get('vendor') or {}).get('motus_slam') or {}
        segment = slam.get('segment_id')
        if segment and segment != state['segment']:
            # New card segment: new origin, new native child. Start both paths.
            state['segment'] = segment
            card_path.poses.clear(); native_path.poses.clear()
            voxels.clear(); last_key.update(stamp=None, p=None, R=None)
            topic = '/' + segment + '/visual'
            if topic != state['native_topic']:
                state['native_topic'] = topic
                node.create_subscription(Odometry, topic, on_native, qos_profile_sensor_data)
                node.create_subscription(PointCloud2, '/' + segment + '/odom_local_map', on_local_map,
                                         qos_profile_sensor_data)
                node.get_logger().info(f'segment {segment}: following {topic} and its odom_local_map')
        if not pose:
            return
        stamp = slam.get('stamp_ns') or value.get('stamp_ms', 0)*10**6
        state['card'] += 1
        current = stamped(stamp, pose['position'], pose['quaternion'])
        card_path.poses.append(current)
        card_path.header.stamp = current.header.stamp
        pub_card.publish(card_path)
        pub_pose.publish(current)
        maybe_keyframe(int(stamp), pose['position'], pose['quaternion'])

    def remember(kind, msg):
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        frames.setdefault(stamp, {})[kind] = bytes(msg.data)
        while len(frames) > 60:
            frames.popitem(last=False)

    def on_depth(msg):
        if camera is not None:
            remember('depth', msg)

    def on_color(msg):
        if camera is not None:
            remember('color', msg)
        state['frames'] += 1
        if state['frames'] % max(1, args.image_every):
            return
        image = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return
        out = Image(header=msg.header, height=image.shape[0], width=image.shape[1],
                    encoding='bgr8', is_bigendian=0, step=image.shape[1]*3, data=image.tobytes())
        pub_image.publish(out)
        state['images'] += 1

    # rviz2 needs the fixed frame to exist in TF; nothing else publishes it.
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
    from geometry_msgs.msg import TransformStamped
    anchor = TransformStamped()
    anchor.header.frame_id, anchor.child_frame_id = FIXED, 'sim_view'
    anchor.header.stamp = node.get_clock().now().to_msg()
    anchor.transform.rotation.w = 1.
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(anchor)
    node.create_subscription(String, args.card, on_card, qos_profile_sensor_data)
    node.create_subscription(CompressedImage, '/ubuntu/camera/color', on_color, qos_profile_sensor_data)
    node.create_subscription(CompressedImage, '/ubuntu/camera/depth', on_depth, qos_profile_sensor_data)
    node.get_logger().info(f'viewing {args.card}; fixed frame {FIXED}')
    node.create_timer(5., lambda: node.get_logger().info(
        f"card poses {state['card']}  native poses {state['native']}  images {state['images']}  "
        f"keyframes {state['keyframes']}  unmatched {state['unmatched']}  map points {len(voxels)}"))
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
