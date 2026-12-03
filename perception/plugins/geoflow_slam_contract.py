"""GeoFlow bridge contracts: another process's pose, restated on this canvas.

GeoFlow-SLAM runs as its own container. This module holds everything that
turns what it publishes into the `motus.odom/1` sample the canvas expects, and
nothing that needs ROS — so the conversion is testable without a robot.

Two things are deliberately not invented here: a pose frame and a time base.
When the source omits them the sample says so (`receipt_estimated`) instead of
claiming a measurement, because the SLAM consumer treats the two differently.
"""
import math

import numpy as np

from .pointcloud_slam_contract import validate_tracking_pose


ODOM_SCHEMA = 'motus.odom/1'
SCHEMA = ODOM_SCHEMA

# What a downstream SLAM card may assume about this output. The pose is in the
# source camera's optical frame unless the operator says otherwise.
POSE_INTERFACE = {'schema': ODOM_SCHEMA, 'slam_pose': {
    'available': True, 'profile': 'motus_slam/1',
    'supported_profiles': ['motus_slam/1'],
    'time_bases': ['source_capture', 'receipt_estimated']}}


def outputs(instance):
    root = '/geoflow_slam/i_' + instance.encode('utf-8').hex()
    return [{'topic': root + '/state/odom', 'format': 'state/odom'},
            {'topic': root + '/status', 'format': 'data/json'}]


def finite_vector(value, length):
    """A numeric vector of exactly `length`, or None. Never raises."""
    try:
        vector = np.asarray(value, dtype=float)
    except (TypeError, ValueError):
        return None
    if vector.shape != (length,) or not np.isfinite(vector).all():
        return None
    return [float(v) for v in vector]


def normalize_covariance(values, length=36):
    """Pass a real covariance through; report unknown rather than all zeros.

    A zero matrix means 'not filled in', not 'certain': forwarding it would
    tell every consumer this pose has no uncertainty at all.
    """
    vector = finite_vector(values, length)
    if vector is None or not any(abs(v) > 0. for v in vector):
        return None
    return vector


def quaternion(rotation):
    """(x, y, z) + w -> normalized xyzw, or None when unusable."""
    vector = finite_vector(rotation, 4)
    if vector is None:
        return None
    scale = max(abs(v) for v in vector)
    if scale == 0.:
        return None
    scaled = [v/scale for v in vector]
    norm = math.hypot(*scaled)
    return [v/norm for v in scaled]


def sample(stamp_ns, frame_id, child_frame_id, position, rotation, covariance,
           segment, clock, pose_reference='camera_optical', stamp_source='source_capture'):
    """One tracking sample for a pose the other process measured.

    Returns None instead of raising when the numbers cannot form a pose: a
    malformed frame from a separate container must not take this card down.
    """
    if type(stamp_ns) is not int or stamp_ns <= 0:
        return None
    xyz, quat = finite_vector(position, 3), quaternion(rotation)
    if xyz is None or quat is None:
        return None
    if not isinstance(frame_id, str) or not frame_id.strip():
        return None
    if not isinstance(child_frame_id, str) or not child_frame_id.strip():
        return None
    if stamp_source not in ('source_capture', 'receipt_estimated'):
        stamp_source = 'receipt_estimated'
    result = {'schema': ODOM_SCHEMA, 'stamp_ms': stamp_ns//1_000_000,
              'units': {'length': 'm', 'linear': 'm/s', 'angular': 'rad/s'},
              'frame': 'body', 'twist': [None]*6,
              'pose': dict(position=xyz, quaternion=quat,
                           frame_id=frame_id, child_frame_id=child_frame_id,
                           covariance=normalize_covariance(covariance)),
              'vendor': {'source': 'geoflow_slam', 'pose_reference': pose_reference,
                         'accuracy_validated': False, 'reason': None,
                         'motus_slam': {'status': 'tracking', 'stamp_source': stamp_source,
                                        'segment_id': segment, 'clock_id': clock,
                                        'stamp_ns': stamp_ns}}}
    try:
        validate_tracking_pose(result)
    except (ValueError, TypeError):
        return None
    return result


def segment_for(frame_id):
    """A stable segment id for the source gauge, independent of arrival order."""
    text = ''.join(c if c.isalnum() else '_' for c in str(frame_id or ''))
    return 'geoflow_' + (text.strip('_') or 'odom')


def passthrough(text):
    """Accept a sample already in this schema; never trust it blindly.

    A source that already speaks `motus.odom/1` carries evidence this card
    cannot reconstruct, so it is forwarded unchanged — after the same numeric
    validation every consumer applies.
    """
    import json
    if not isinstance(text, str):
        return None
    try:
        value = json.loads(text)
    except (ValueError, TypeError):
        return None
    if not isinstance(value, dict) or value.get('schema') != ODOM_SCHEMA:
        return None
    if value.get('pose') is None:
        return None  # a non-tracking sample has nothing to forward as a pose
    try:
        validate_tracking_pose(value)
    except (ValueError, TypeError):
        return None
    vendor = value.get('vendor')
    if not isinstance(vendor, dict):
        vendor = value['vendor'] = {}
    # Say whose measurement this is, without touching the numbers.
    vendor.setdefault('source', 'geoflow_slam')
    quality = vendor.get('motus_slam')
    if not isinstance(quality, dict):
        quality = vendor['motus_slam'] = {}
    if type(quality.get('stamp_ns')) is not int:
        # A producer can speak motus.odom/1 and still omit the quality block —
        # Bumi's own leg odometry does. The canvas consumer needs a timestamp,
        # so take the one the sample already carries; never invent one when
        # there is none.
        stamp_ms = value['pose'].get('stamp_ms', value.get('stamp_ms'))
        if type(stamp_ms) is not int:
            return None
        quality['stamp_ns'] = stamp_ms*1_000_000
    status = quality.get('status')
    if not isinstance(status, str):
        status = vendor.get('status') if isinstance(vendor.get('status'), str) else 'tracking'
        quality['status'] = status
    if status != 'tracking':
        return None  # a non-tracking sample has no pose to forward
    if not isinstance(quality.get('segment_id'), str) or not quality['segment_id']:
        quality['segment_id'] = (vendor.get('segment_id')
                                 or segment_for(value['pose'].get('frame_id', '')))
    if not isinstance(quality.get('clock_id'), str) or not quality['clock_id']:
        quality['clock_id'] = quality['segment_id']
    if quality.get('stamp_source') not in ('source_capture', 'receipt_estimated'):
        quality['stamp_source'] = 'source_capture'
    return value
