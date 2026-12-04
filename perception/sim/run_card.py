"""Run the real `rgbd_odometry` card against a bag playing on this host.

Builds the card exactly as perception/main.py does (rclpy executor, the
shared InputAdapterRegistry, RgbdOdometryPlugin), starts one instance with
the declarations make_start_args.py derived from the bag, and records every
`state/odom` and `status` message the card publishes. Nothing is published
by this script itself; inputs come only from `play_inputs.sh`.

    . perception/sim/env.sh
    python3 perception/sim/run_card.py --start ~/data/bumi/bag.start.json \
        --out ~/data/bumi/run_bag.jsonl [--seconds 100] [--no-imu]

Stops on Ctrl-C, after --seconds, or after --idle seconds without any card
output once output has started (the bag ended).
"""
import argparse
import json
import signal
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--start', required=True, help='JSON from make_start_args.py')
    parser.add_argument('--out', required=True, help='JSONL of card outputs')
    parser.add_argument('--seconds', type=float, default=0, help='hard stop; 0 = none')
    parser.add_argument('--idle', type=float, default=8., help='stop after this long without output')
    parser.add_argument('--no-imu', action='store_true', help='drop the IMU input (visual only)')
    parser.add_argument('--planar-floor', action='store_true', help='rgbd_odometry.planar_floor for this card')
    args = parser.parse_args(argv)

    start = json.loads(Path(args.start).read_text())['start']
    if args.no_imu:
        start['input_topics'] = [t for t in start['input_topics'] if start['input_bindings'].get(t) != 'sensor/imu']
        start['input_bindings'] = {}

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data
    from plugins.rgbd_odometry import RgbdOdometryPlugin
    from plugins.spatial_input import InputAdapterRegistry

    rclpy.init()
    executor = MultiThreadedExecutor()
    registry = InputAdapterRegistry(executor)
    plugin = RgbdOdometryPlugin({'enabled': True, 'planar_floor': bool(args.planar_floor)}, executor, input_registry=registry)
    spinner = threading.Thread(target=executor.spin, name='sim-executor', daemon=True)
    spinner.start()

    out = Path(args.out).open('w')
    lock = threading.Lock()
    counts = {'odom': 0, 'tracking': 0, 'status': 0}
    last = {'output': None, 'status': None}

    def record(kind, msg):
        now = time.time_ns()
        try:
            value = json.loads(msg.data)
        except ValueError:
            value = msg.data
        with lock:
            out.write(json.dumps({'kind': kind, 'recv_ns': now, 'value': value}) + '\n')
            counts[kind] += 1
            last['output'] = time.monotonic()
            if kind == 'odom' and isinstance(value, dict) and value.get('pose') is not None:
                counts['tracking'] += 1
            if kind == 'status':
                last['status'] = value

    result = plugin.dispatch('rgbd_odometry', start)
    print('[card] start ->', json.dumps({k: result.get(k) for k in ('state', 'status', 'reason', 'message', 'segment_id')},
                                       ensure_ascii=False), flush=True)
    if result.get('state') == 'error':
        plugin.shutdown(); rclpy.shutdown()
        raise SystemExit(1)
    topics = {o['format']: o['topic'] for o in result['topic_out']}
    listener = Node('sim_card_recorder')
    listener.create_subscription(String, topics['state/odom'], lambda m: record('odom', m), qos_profile_sensor_data)
    listener.create_subscription(String, topics['data/json'], lambda m: record('status', m), qos_profile_sensor_data)
    executor.add_node(listener)
    print('[card] recording', topics['state/odom'], 'and', topics['data/json'], '->', args.out, flush=True)

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    began = time.monotonic()
    while not stop.wait(1.):
        info = plugin.dispatch('rgbd_odometry', {'action': 'info', 'instance_id': start['instance_id']})
        with lock:
            c, idle = dict(counts), (time.monotonic()-last['output']) if last['output'] else None
        print('[card] t=%5.1fs status=%-12s odom=%d tracking=%d reason=%s' % (
            time.monotonic()-began, info.get('status') or info.get('state'), c['odom'], c['tracking'],
            (info.get('reason') or '')[:90]), flush=True)
        if args.seconds and time.monotonic()-began > args.seconds:
            break
        if idle is not None and idle > args.idle:
            print('[card] no output for %.0fs; bag finished' % idle, flush=True)
            break

    final = plugin.dispatch('rgbd_odometry', {'action': 'info', 'instance_id': start['instance_id']})
    with lock:
        out.write(json.dumps({'kind': 'final_info', 'recv_ns': time.time_ns(), 'value': final}, default=str) + '\n')
        out.close()
    # The session deletes its temporary directory (native log included) on stop.
    log = final.get('estimator_log')
    if log and Path(log).is_file():
        import shutil
        kept = Path(args.out).with_suffix('.estimator.log')
        shutil.copyfile(log, kept)
        print('[card] native log ->', kept, flush=True)
    plugin.dispatch('rgbd_odometry', {'action': 'stop', 'instance_id': start['instance_id']})
    plugin.shutdown()
    executor.shutdown(timeout_sec=2.)
    rclpy.shutdown()
    print('[card] done:', json.dumps(counts), flush=True)


if __name__ == '__main__':
    main()
