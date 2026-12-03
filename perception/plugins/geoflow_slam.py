"""GeoFlow-SLAM canvas card; the estimator runs in its own container.

This card owns no estimator. It restates the pose another container already
measured on this canvas, so the perception image never has to build GeoFlow's
CUDA code and the two can be upgraded independently.

Nothing here starts a process or touches a camera device. GeoFlow subscribes
to the driver's image topics in its own container; this card only listens to
what it publishes. When that container is absent the card still starts, still
registers, and reports `waiting` — it never blocks the rest of the stack.
"""
import json
import logging
import re
import threading
import time

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from utils.ros_lifecycle import dispose_node

from .geoflow_slam_contract import (POSE_INTERFACE, outputs, passthrough, sample,
                                    segment_for)


log = logging.getLogger(__name__)

DEFAULT_POSE_TOPIC = '/geoflow_slam/odometry'
# A pose older than this is not evidence of a live source.
STALE_S = 2.
_STATUS_INTERVAL_S = .2


def _safe(name):
    return re.sub(r'[^A-Za-z0-9_]+', '_', str(name)) or 'default'


class _BridgeNode(Node):
    """Publish one GeoFlow pose stream in the canvas odometry schema."""

    def __init__(self, instance, config, odom_topic, status_topic):
        super().__init__('geoflow_slam_' + _safe(instance))
        self._config = dict(config)
        self._lock = threading.RLock()
        self._closed = False
        self._subscriptions = []
        self.last_rx_mono = None
        self.last_stamp_ns = None
        self.last_pose = None
        self.last_publish_mono = None
        self.state, self.reason = 'waiting', 'no GeoFlow pose received yet'
        self.counts = dict(received=0, published=0, rejected=0, text=0, binary=0)
        self.publisher = self.create_publisher(String, odom_topic, qos_profile_sensor_data)
        self.status_publisher = self.create_publisher(String, status_topic, qos_profile_sensor_data)
        self._subscribe()

    def _subscribe(self):
        from nav_msgs.msg import Odometry
        topic = self._config['pose_topic']
        self._subscriptions.append(self.create_subscription(
            Odometry, topic, self._odometry, qos_profile_sensor_data))
        if self._config.get('text_fallback', True):
            # A source that already speaks motus.odom/1 is forwarded unchanged.
            # A topic carries one type in practice, so the subscription that
            # does not match simply never delivers; that is the point.
            self._subscriptions.append(self.create_subscription(
                String, topic, self._text, qos_profile_sensor_data))

    # -- ingress ---------------------------------------------------------

    def _odometry(self, msg):
        with self._lock:
            if self._closed:
                return
            self.counts['received'] += 1
            self.counts['binary'] += 1
            stamp_ns = int(msg.header.stamp.sec)*10**9 + int(msg.header.stamp.nanosec)
            stamp_source = 'source_capture'
            if stamp_ns <= 0:
                stamp_ns, stamp_source = time.time_ns(), 'receipt_estimated'
            pose = msg.pose.pose
            segment = segment_for(msg.header.frame_id)
            result = sample(
                stamp_ns, msg.header.frame_id, msg.child_frame_id,
                [pose.position.x, pose.position.y, pose.position.z],
                [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w],
                list(msg.pose.covariance), segment, segment,
                pose_reference=self._config.get('pose_reference', 'camera_optical'),
                stamp_source=stamp_source)
            if result is None:
                self.counts['rejected'] += 1
                self.reason = 'GeoFlow pose is not a usable numeric pose'
                return
            self._publish(result)

    def _text(self, msg):
        with self._lock:
            if self._closed:
                return
            self.counts['received'] += 1
            self.counts['text'] += 1
            result = passthrough(msg.data)
            if result is None:
                # Wrong type for this topic or a non-tracking sample. Neither
                # is an error worth faulting the card over.
                self.counts['rejected'] += 1
                return
            self._publish(result)

    def _publish(self, result):
        now = time.monotonic()
        try:
            self.publisher.publish(String(data=json.dumps(result, allow_nan=False)))
        except Exception as error:  # noqa: BLE001
            self.reason = 'GeoFlow pose could not be published: ' + str(error)[:80]
            return
        self.counts['published'] += 1
        self.last_rx_mono = now
        self.last_publish_mono = now
        self.last_stamp_ns = result['vendor']['motus_slam']['stamp_ns']
        self.last_pose = result['pose']
        self.state, self.reason = 'tracking', None
        self._publish_status(now)

    # -- status ----------------------------------------------------------

    def _publish_status(self, now):
        if self.last_publish_mono is not None and now-self.last_publish_mono < _STATUS_INTERVAL_S:
            return
        self.last_publish_mono = now
        stale = self.last_rx_mono is None or now-self.last_rx_mono > STALE_S
        status = 'waiting' if stale and self.state != 'waiting' else self.state
        position = self.last_pose['position'] if self.last_pose is not None and not stale else None
        summary = dict(status='waiting' if stale else self.state,
                       position_m=[round(v, 3) for v in position] if position is not None else None,
                       age_ms=round((time.time_ns()-self.last_stamp_ns)/1e6, 1)
                       if self.last_stamp_ns and not stale else None,
                       pose_reference=self._config.get('pose_reference', 'camera_optical'),
                       source_topic=self._config['pose_topic'],
                       reason=self.reason if not stale else 'no GeoFlow pose in the last %g s' % STALE_S,
                       counts=dict(self.counts))
        try:
            self.status_publisher.publish(String(data=json.dumps(summary, allow_nan=False)))
        except Exception as error:  # noqa: BLE001
            log.warning('[geoflow_slam] status publish failed: %s', error)

    # -- lifecycle -------------------------------------------------------

    def info(self):
        with self._lock:
            now = time.monotonic()
            stale = self.last_rx_mono is None or now-self.last_rx_mono > STALE_S
            return dict(state='running', status='waiting' if stale else self.state,
                        reason=self.reason if not stale else
                        'no GeoFlow pose in the last %g s' % STALE_S,
                        topic=self._config['pose_topic'],
                        count=self.counts['published'], counts=dict(self.counts),
                        last_stamp_ns=self.last_stamp_ns,
                        position_m=self.last_pose['position'] if self.last_pose else None)

    def close(self):
        with self._lock:
            self._closed = True
        for subscription in self._subscriptions:
            try:
                self.destroy_subscription(subscription)
            except Exception:  # noqa: BLE001
                pass
        self._subscriptions = []


class GeoFlowSlamPlugin:
    """One bridge instance per canvas card; no native runtime of its own."""

    PREFIX = 'geoflow_slam'
    _DEFAULT_INSTANCE = 'default'

    def __init__(self, config=None, executor=None, *, input_registry=None):
        self.config = dict(config or {})
        self.executor = executor
        self.instances = {}
        self.lock = threading.RLock()
        self.closed = False

    # -- card metadata ---------------------------------------------------

    def get_tools(self):
        return [{'name': 'geoflow_slam', 'type': 'processor', 'multiInstance': True,
                 'description': 'GeoFlow-SLAM 里程计桥接：订阅独立容器发布的位姿，转成画布里程计。'
                                '不编译、不启动 GeoFlow 本体。',
                 'inputSchema': {'type': 'object', 'properties': {
                     'action': {'type': 'string', 'enum': ['start', 'stop', 'info']}}},
                 'configSchema': {'type': 'object', 'properties': {
                     'pose_topic': {'type': 'string', 'scope': 'instance', 'title': 'GeoFlow 位姿话题',
                                    'description': 'GeoFlow 容器发布 nav_msgs/Odometry 的话题。',
                                    'default': DEFAULT_POSE_TOPIC},
                     'pose_reference': {'type': 'string', 'enum': ['camera_optical', 'body'],
                                        'scope': 'instance', 'title': '位姿参考系',
                                        'default': 'camera_optical'},
                     'text_fallback': {'type': 'boolean', 'scope': 'instance',
                                       'title': '同时接受 motus.odom/1 文本',
                                       'default': True},
                     'instance_id': {'type': 'string', 'scope': 'instance'}}},
                 'topic_in': [],
                 'topic_out': outputs(self._DEFAULT_INSTANCE),
                 'odom_interface': POSE_INTERFACE}]

    # -- dispatch --------------------------------------------------------

    def dispatch(self, name, args):
        if name != 'geoflow_slam' or not isinstance(args, dict):
            return None
        instance = args.get('instance_id') or self._DEFAULT_INSTANCE
        if not isinstance(instance, str) or not re.fullmatch(r'[A-Za-z0-9_-]+', instance):
            return {'state': 'error', 'message': 'invalid GeoFlow instance ID'}
        action = args.get('action', 'info')
        with self.lock:
            try:
                if action == 'start':
                    return self._start(instance, args)
                if action == 'stop':
                    return self._stop(instance)
                if action != 'info':
                    raise ValueError('unknown GeoFlow action')
                current = self.instances.get(instance)
                return (current[0].info() if current else {'state': 'idle'})
            except (ValueError, RuntimeError) as error:
                log.warning('[geoflow_slam] %s: %s', instance, error)
                return {'state': 'error', 'message': str(error)}

    def _settings(self, instance, args):
        config = dict(self.config)
        for key in ('pose_topic', 'pose_reference', 'text_fallback'):
            if args.get(key) is not None:
                config[key] = args[key]
        topic = config.get('pose_topic') or DEFAULT_POSE_TOPIC
        if not isinstance(topic, str) or not topic.startswith('/'):
            raise ValueError('pose_topic must be an absolute ROS topic')
        config['pose_topic'] = topic
        if config.get('pose_reference') not in ('camera_optical', 'body'):
            raise ValueError('pose_reference must be camera_optical or body')
        config['text_fallback'] = bool(config.get('text_fallback', True))
        config['odom_topic'] = outputs(instance)[0]['topic']
        config['status_topic'] = outputs(instance)[1]['topic']
        return config

    @staticmethod
    def _signature(config):
        return json.dumps({k: config[k] for k in ('pose_topic', 'pose_reference', 'text_fallback')},
                          sort_keys=True)

    def _start(self, instance, args):
        if self.closed:
            raise RuntimeError('GeoFlow card is shutting down')
        config = self._settings(instance, args)
        signature = self._signature(config)
        current = self.instances.get(instance)
        if current is not None:
            if current[1] == signature:
                return current[0].info()   # idempotent re-start
            self._dispose(instance, current[0])
        if self.executor is None:
            raise RuntimeError('GeoFlow card requires a ROS executor')
        node = _BridgeNode(instance, config, config['odom_topic'], config['status_topic'])
        try:
            self.executor.add_node(node)
        except Exception:
            node.close()
            raise
        self.instances[instance] = (node, signature)
        log.info('[geoflow_slam] %s listening on %s', instance, config['pose_topic'])
        return node.info()

    def _stop(self, instance):
        current = self.instances.pop(instance, None)
        if current is not None:
            self._dispose(instance, current[0])
        return {'state': 'idle'}

    def _dispose(self, instance, node):
        try:
            node.close()
        finally:
            dispose_node(self.executor, node, label=f'geoflow_slam/{instance}')

    def shutdown(self):
        with self.lock:
            self.closed = True
            failures = []
            for instance in list(self.instances):
                try:
                    self._stop(instance)
                except Exception as error:  # noqa: BLE001
                    failures.append(f'{instance}: {error}')
            if failures:
                raise RuntimeError('GeoFlow shutdown incomplete: ' + '; '.join(failures))
