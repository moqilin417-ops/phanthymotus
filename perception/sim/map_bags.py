"""Build one RTAB-Map map from Bumi bags, with the robot's own three cards.

Same chain as on the robot, all in one process (as perception/main.py):

  pointcloud      depth -> /ubuntu/camera/depth/pointcloud_metric   (2 Hz)
  rgbd_odometry   colour + depth (+ IMU) -> <root>/state/odom
  pointcloud_slam colour + state/odom + pointcloud_metric -> native RTAB-Map DB

The recorded pointcloud_metric is not used: the mapping card requires the cloud
and the pose to come from the same perception process (clock id, observation
parents), so the cloud is derived here from the replayed depth, as on the robot.

Bags are replayed one after another with replay_now.py while mapping stays
open, then `stop_mapping` saves. Every VO segment change (tracking lost, or
the gap between bags) starts a new map segment: segments are not stitched.

The card's map library path is fixed at /models/pointcloud_slam (a robot
volume). This driver points that module constant at --maps before starting;
no card code is edited.

    . perception/sim/env.sh
    python3 perception/sim/map_bags.py --name bumi_all \
        --bags ~/data/bumi/bag ~/data/bumi/bag-main ~/data/bumi/bag-resumed
"""
import argparse
import json
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
DEPTH, COLOR = '/ubuntu/camera/depth', '/ubuntu/camera/color'
CLOUD = DEPTH + '/pointcloud_metric'


def log(*parts):
    print('[map]', *parts, flush=True)


def wait_for(predicate, timeout, what):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(.2)
    raise RuntimeError(f'timed out waiting for {what}')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--name', required=True, help='map name in the library')
    parser.add_argument('--bags', nargs='+', required=True)
    parser.add_argument('--maps', default=str(Path.home() / 'data/bumi/maps'))
    parser.add_argument('--rate', type=float, default=1.)
    parser.add_argument('--no-imu', action='store_true')
    parser.add_argument('--no-leg', action='store_true', help='do not fuse the recorded leg odometry')
    parser.add_argument('--keep-logs', action='store_true',
                        help='copy each native rtabmap.log to <maps>/logs/ before the card deletes its session dir')
    parser.add_argument('--force-3dof', action='store_true',
                        help='experiment, flat floor only: RTAB-Map Reg/Force3DoF=true (x, y, yaw; z/roll/pitch = 0)')
    parser.add_argument('--bridge-gaps', action='store_true',
                        help='replay all bags on their real shared timeline, skip overlap, and bridge each gap '
                             'with leg odometry interpolated between the two measured poses (same leg segment only)')
    parser.add_argument('--split-at-gaps', action='store_true',
                        help='save before each next bag and resume_mapping into the same map: the native map '
                             'relocalizes visually instead of the fusion extrapolating across the recording gap')
    parser.add_argument('--mount-rotation', help='calibrated mount JSON (calibrate_mount.py --out)')
    parser.add_argument('--ground-height', action='store_true',
                        help='experiment: 6DoF mapping with the native GroundHeight correction '
                             '(RGBD/NeighborLinkRefining=false) instead of Reg/Force3DoF')
    parser.add_argument('--mount-pitch-deg', type=float, default=0.,
                        help='calibration: camera pitch relative to body, degrees (measured floor tilt)')
    parser.add_argument('--flat-floor', action='store_true',
                        help="enable pointcloud_slam.flat_floor (Reg/Force3DoF) like the robot deployment config")
    parser.add_argument('--planar-floor', action='store_true',
                        help='enable rgbd_odometry.planar_floor: the card declares the leg odometry planar and '
                             'attaches body gravity from its own IMU (no driver change)')
    parser.add_argument('--planar-gravity', action='store_true',
                        help='experiment: planar leg odometry + body_gravity (flat floor only), enables GroundHeight')
    parser.add_argument('--gap', type=float, default=3., help='seconds of silence between bags')
    parser.add_argument('--duration', type=float, default=0., help='per bag, seconds; 0 = whole bag')
    args = parser.parse_args(argv)

    # Two replays on one ROS domain interleave stamps and both VO cards read
    # the same topics: refuse to start next to another run.
    import os
    me = os.getpid()
    others = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit() or int(entry.name) == me:
            continue
        try:
            argv = (entry / 'cmdline').read_bytes().split(b'\0')
        except OSError:
            continue
        # Only interpreters running these scripts, not shells that mention them.
        if (argv and Path(argv[0].decode(errors='replace')).name.startswith('python') and len(argv) > 1 and
                Path(argv[1].decode(errors='replace')).name in ('replay_now.py', 'map_bags.py', 'run_card.py', 'bridge_gap.py')):
            others.append(f"{entry.name} {' '.join(a.decode(errors='replace') for a in argv[1:3])}")
    if others:
        raise SystemExit('another replay/mapping is running; stop it first:\n  ' + '\n  '.join(others))
    if args.bridge_gaps and (args.rate != 1. or args.duration or args.split_at_gaps):
        raise SystemExit('--bridge-gaps replays the real timeline: use --rate 1, no --duration, no --split-at-gaps')
    bags = [Path(b).expanduser().resolve() for b in args.bags]
    for b in bags:
        if not list(b.glob('*.db3')):
            raise SystemExit(f'no shards in {b}')
    maps = Path(args.maps).expanduser()
    maps.mkdir(parents=True, exist_ok=True)

    leg = not args.no_leg
    start_file = bags[0].parent / (bags[0].name + (('.start-leg' + (f'-p{args.mount_pitch_deg:g}' if args.mount_pitch_deg else '') + '.json') if leg else '.start.json'))
    subprocess.run([sys.executable, str(HERE / 'make_start_args.py'), '--bag', str(bags[0]),
                    '--out', str(start_file), *(['--leg'] if leg else []),
                    *(['--mount-pitch-deg', str(args.mount_pitch_deg)] if args.mount_pitch_deg else [])], check=True)
    vo_start = json.loads(start_file.read_text())['start']
    if args.no_imu:
        vo_start['input_topics'] = [t for t in vo_start['input_topics']
                                    if vo_start['input_bindings'].get(t) != 'sensor/imu']
        vo_start['input_bindings'] = {}
    cameras = vo_start['camera_info']

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    import plugins.pointcloud_slam_plugin as slam_module
    slam_module._ARCHIVE_DIR = str(maps)
    if args.keep_logs:
        # The card removes the session directory (native log included) after
        # a successful save. Copy the log when each native writer closes.
        import shutil
        import plugins.pointcloud_slam_rtabmap as native_module
        closing = native_module.RtabmapProcess.close
        keep = maps / 'logs'
        keep.mkdir(exist_ok=True)

        def close_and_keep(self, *a, **k):
            try:
                return closing(self, *a, **k)
            finally:
                source = self.database_path.with_suffix('.log')
                if source.is_file():
                    target = keep / f'{args.name}-{self.database_path.parent.parent.name[:8]}-{self.database_path.parent.name}.log'
                    shutil.copyfile(source, target)
                    log('native log kept ->', target)
        native_module.RtabmapProcess.close = close_and_keep
    if args.force_3dof or args.ground_height:
        # The card's native_parameters whitelist has none of these. Append them
        # to the parameters the card itself generates, for this replay only.
        import plugins.pointcloud_slam_rtabmap as native_module
        generated = native_module.mapping_parameters
        extra = {'Reg/Force3DoF': 'true'} if args.force_3dof else {}
        if args.ground_height:
            # VisualRecovery enables GroundHeight only when neighbor-link
            # refining is off; it then corrects map height from the measured
            # floor instead of pinning every pose to z=0.
            extra['RGBD/NeighborLinkRefining'] = 'false'

        def planar_parameters(*a, **k):
            return dict(generated(*a, **k), **extra)
        native_module.mapping_parameters = planar_parameters
    from plugins.spatial_input import InputAdapterRegistry
    from plugins.pointcloud import PointCloudPerceptionPlugin
    from plugins.rgbd_odometry import RgbdOdometryPlugin
    from plugins.pointcloud_slam_plugin import PointCloudSlamPlugin
    import yaml
    config = yaml.safe_load((ROOT / 'config.yaml').read_text())['plugins']
    if args.planar_floor:
        config['rgbd_odometry']['planar_floor'] = True
    if args.flat_floor:
        config['pointcloud_slam']['flat_floor'] = True

    rclpy.init()
    executor = MultiThreadedExecutor()
    registry = InputAdapterRegistry(executor)
    cloud_card = PointCloudPerceptionPlugin(config['pointcloud'], 'sim', executor, input_registry=registry)
    vo_card = RgbdOdometryPlugin(config['rgbd_odometry'], executor, input_registry=registry)
    slam_card = PointCloudSlamPlugin(config['pointcloud_slam'], executor, input_registry=registry)
    threading.Thread(target=executor.spin, name='sim-executor', daemon=True).start()

    def call(card, name, payload):
        result = card.dispatch(name, payload)
        if isinstance(result, dict) and result.get('state') == 'error':
            raise RuntimeError(f'{name} {payload.get("action")}: {result.get("message")}')
        return result

    replay = None
    live_workers = []
    try:
        call(cloud_card, 'pointcloud', dict(action='start', instance_id='sim_cloud', input_topic=DEPTH,
                                            camera_info={DEPTH: cameras[DEPTH]}))
                # The VO card must see its first frame within about a second of session
        # start, or its 5 s ESKF startup budget expires in cold-start latency.
        go_file = maps / f'.go-{os.getpid()}-{int(time.time())}'
        go_file.unlink(missing_ok=True)
        vo = call(vo_card, 'rgbd_odometry', vo_start)
        go_file.write_text('go')   # frames start as soon as the session exists
        odom_topic = next(o['topic'] for o in vo['topic_out'] if o['format'] == 'state/odom')
        log('VO card running ->', odom_topic)

        # First bag starts playing before mapping: the mapping card discovers
        # input types from live publishers, and the VO card needs frames to
        # start tracking.
        # One bag->host offset for every bag (whole ms), so the recorded gaps
        # between bags stay their real length and the leg odometry stays
        # monotonic across bags (bag and bag-main overlap by about 12 s).
        import sqlite3 as _sql

        def bag_span(bag):
            lo = hi = None
            for path in sorted(bag.glob('*.db3')):
                con = _sql.connect(f'file:{path}?mode=ro', uri=True)
                a, b = con.execute('SELECT min(timestamp), max(timestamp) FROM messages').fetchone()
                con.close()
                lo, hi = (a if lo is None else min(lo, a)), (b if hi is None else max(hi, b))
            return lo, hi
        spans = [bag_span(b) for b in bags]
        shared = (time.time_ns() + 3_000_000_000 - spans[0][0]) // 1_000_000 * 1_000_000 if args.bridge_gaps else None
        played_until = [None]

        def replay_cmd(bag):
            index = bags.index(bag)
            extra = []
            if shared is not None:
                extra = ['--offset-ns', str(shared)]
                if index and played_until[0] is not None and spans[index][0] <= played_until[0]:
                    extra += ['--from-ns', str(played_until[0] + 1)]
                played_until[0] = max(played_until[0] or 0, spans[index][1])
            return [sys.executable, str(HERE / 'replay_now.py'), '--bag', str(bag),
                                  '--rate', str(args.rate), '--lead', '1', *extra,
                                  *(['--duration', str(args.duration)] if args.duration else []),
                                  *(['--no-imu'] if args.no_imu else []),
                                  *(['--leg'] if leg else []),
                                  *(['--planar-gravity'] if args.planar_gravity else []),
                                  *(['--mount-pitch-deg', str(args.mount_pitch_deg)] if args.mount_pitch_deg else []),
                                  *(['--mount-rotation', args.mount_rotation] if args.mount_rotation else [])]
        replay = subprocess.Popen(replay_cmd(bags[0]))
        wait_for(lambda: (vo_card.dispatch('rgbd_odometry', {'action': 'info', 'instance_id': vo_start['instance_id']})
                          .get('status') == 'tracking'), 60, 'VO tracking')
        wait_for(lambda: bool(registry and cloud_card.dispatch('pointcloud', {'action': 'info'}).get('instances')),
                 10, 'point cloud card')
        vo_info = vo_card.dispatch('rgbd_odometry', {'action': 'info', 'instance_id': vo_start['instance_id']})
        topics = [COLOR, odom_topic, CLOUD]
        call(slam_card, 'pointcloud_slam', dict(
            action='start', instance_id='sim_map', input_topics=topics, input_topic=COLOR,
            camera_info={COLOR: cameras[COLOR], CLOUD: dict(cameras[DEPTH], topic=CLOUD, format='sensor/pointcloud2')},
            odom_interfaces={odom_topic: vo_info['odom_interface']}))
        mapping = call(slam_card, 'pointcloud_slam', dict(action='start_mapping', map_name=args.name,
                                                          input_topics=topics))
        log('mapping started:', json.dumps({k: mapping.get(k) for k in ('state', 'map_name')}, ensure_ascii=False))

        # The card publishes its live status on /pointcloud_slam/status; info()
        # does not carry these fields while mapping.
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        status = {}
        listener = Node('sim_map_status')
        listener.create_subscription(String, '/pointcloud_slam/status',
                                     lambda m: status.update(json.loads(m.data)), qos_profile_sensor_data)
        executor.add_node(listener)

        def report():
            vo_now = vo_card.dispatch('rgbd_odometry', {'action': 'info', 'instance_id': vo_start['instance_id']})
            reloc = status.get('relocalization') or {}
            fusion = vo_now.get('fusion') or {}
            gait = fusion.get('gait') or {}
            log(f"VO {vo_now.get('status') or '-':<11} {str((vo_now.get('mode') or {}).get('effective') or '-'):<10} "
                f"gait {str(gait.get('phase') or '-')[:7]:<7} impacts {gait.get('impacts', '-')} "
                f"stance {gait.get('stance_coverage', '-')} vzupt {gait.get('zero_velocity_updates', '-')} map {status.get('integration', '-'):<20} "
                f"nodes {status.get('connected_nodes', '-')}  native updates {status.get('native_updates', '-')}  "
                f"reloc {reloc.get('state', '-')}/{reloc.get('localized')}  {(status.get('reason') or '')[:60]}")

        def save():
            log('saving (stop_mapping) ...')
            saved = call(slam_card, 'pointcloud_slam', dict(action='stop_mapping', input_topics=topics))
            deadline = time.monotonic() + 300
            while time.monotonic() < deadline:
                info = slam_card.dispatch('pointcloud_slam', {'action': 'info'})
                if info.get('state') not in ('saving', 'working') and (info.get('operation') or {}).get('state') != 'working':
                    break
                time.sleep(1)
            log('save result:', json.dumps(saved, ensure_ascii=False, default=str)[:400])
            return saved

        map_id = mapping.get('map_id')
        if shared is not None:
            # Real timeline: start every remaining replay (and each gap bridge)
            # now. Each paces itself to its own first message, so bags hand
            # over without a stall and the gap keeps its recorded length.
            workers = live_workers
            workers.append(replay)
            for index in range(1, len(bags)):
                if spans[index][0] > spans[index-1][1] and leg:
                    plan = subprocess.run([sys.executable, str(HERE / 'bridge_gap.py'), '--before', str(bags[index-1]),
                                           '--after', str(bags[index]), '--offset-ns', str(shared), '--dry-run'],
                                          capture_output=True, text=True)
                    for line in (plan.stdout + plan.stderr).strip().splitlines():
                        log(line)
                    if plan.returncode == 0:
                        workers.append(subprocess.Popen([sys.executable, str(HERE / 'bridge_gap.py'),
                            '--before', str(bags[index-1]), '--after', str(bags[index]), '--offset-ns', str(shared)]))
                log('queued bag', bags[index].name, 'at timeline %+.1f s' % ((spans[index][0]-spans[0][0])/1e9))
                workers.append(subprocess.Popen(replay_cmd(bags[index])))
            while any(w.poll() is None for w in workers):
                time.sleep(5)
                report()
            replay = None
        for index, bag in enumerate(bags if shared is None else []):
            if index:
                if args.split_at_gaps:
                    map_id = save().get('map_id') or map_id
                time.sleep(args.gap)
                log('next bag', bag.name)
                replay = subprocess.Popen(replay_cmd(bag))
                if args.split_at_gaps:
                    # Frames must be live before resuming: the card relocalizes
                    # the new segment in the saved map from current RGB-D.
                    time.sleep(3)
                    resumed = call(slam_card, 'pointcloud_slam', dict(action='resume_mapping', map_id=map_id,
                                                                      input_topics=topics))
                    log('resumed:', json.dumps({k: resumed.get(k) for k in ('state', 'map_name', 'map_id')},
                                               ensure_ascii=False))
            while replay.poll() is None:
                time.sleep(5)
                report()
        time.sleep(3)
        report()
        save()
        listing = slam_card.dispatch('pointcloud_slam', {'action': 'list_maps'})
        log('library:', json.dumps(listing, ensure_ascii=False, default=str)[:800])
    finally:
        go_file.unlink(missing_ok=True)
        for worker in [replay, *live_workers]:
            if worker is not None and worker.poll() is None:
                worker.terminate()
        for card, name, payload in ((slam_card, 'pointcloud_slam', {'action': 'stop', 'instance_id': 'sim_map'}),
                                    (vo_card, 'rgbd_odometry', {'action': 'stop', 'instance_id': vo_start['instance_id']}),
                                    (cloud_card, 'pointcloud', {'action': 'stop', 'instance_id': 'sim_cloud'})):
            try:
                card.dispatch(name, payload)
            except Exception as error:  # report, keep shutting the rest down
                log('stop', name, 'failed:', error)
        for card in (slam_card, vo_card, cloud_card):
            getattr(card, 'shutdown', lambda: None)()
        executor.shutdown(timeout_sec=2.)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
