"""GeoFlow bridge conversion, without ROS or a robot.

The card's only real logic is turning one process's pose into the canvas
schema and refusing what cannot be a pose. That is what these cover; the
subscription boilerplate is exercised on the robot.
"""
import json

import numpy as np
import pytest

from plugins.geoflow_slam_contract import (POSE_INTERFACE, outputs, passthrough,
                                           sample, segment_for)


def tracking(**changes):
    values = dict(stamp_ns=1_700_000_000_000_000_000, frame_id='geoflow_odom',
                  child_frame_id='camera_optical', position=[1., 2., 3.],
                  rotation=[0., 0., 0., 1.], covariance=(np.eye(6)*.001).ravel().tolist(),
                  segment='geoflow_geoflow_odom', clock='geoflow_geoflow_odom')
    values.update(changes)
    return sample(**values)


def test_outputs_are_per_instance_and_match_the_odometry_schema():
    topics = outputs('vo')
    assert [t['topic'] for t in topics] == [
        '/geoflow_slam/i_766f/state/odom', '/geoflow_slam/i_766f/status']
    assert [t['format'] for t in topics] == ['state/odom', 'data/json']
    assert POSE_INTERFACE['schema'] == 'motus.odom/1'
    assert POSE_INTERFACE['slam_pose']['available'] is True


def test_sample_is_a_tracking_measurement_not_an_estimate():
    result = tracking()
    assert result['schema'] == 'motus.odom/1'
    assert result['pose']['position'] == [1., 2., 3.]
    quality = result['vendor']['motus_slam']
    assert quality['status'] == 'tracking'
    assert quality['stamp_source'] == 'source_capture'
    assert quality['stamp_ns'] == result['stamp_ms']*1_000_000
    assert result['vendor']['source'] == 'geoflow_slam'


def test_sample_receipt_time_is_declared_when_the_source_has_none():
    result = sample(1_700_000_000_000_000_000, 'f', 'c', [0., 0., 0.], [0., 0., 0., 1.],
                    None, 's', 's', stamp_source='receipt_estimated')
    assert result['vendor']['motus_slam']['stamp_source'] == 'receipt_estimated'


@pytest.mark.parametrize('field,value', [
    ('position', [1., 2.]),            # wrong length
    ('position', [1., 2., float('nan')]),
    ('rotation', [0., 0., 0., 0.]),    # zero quaternion
    ('rotation', [0., 0., 1.]),
    ('frame_id', ''),
    ('child_frame_id', '  '),
    ('stamp_ns', 0),
    ('stamp_ns', 1.5),
])
def test_an_unusable_pose_is_refused_rather_than_raised(field, value):
    assert tracking(**{field: value}) is None


def test_unnormalized_quaternion_is_normalized_not_trusted():
    result = tracking(rotation=[0., 0., 0., 2.])
    assert result['pose']['quaternion'] == pytest.approx([0., 0., 0., 1.])


def test_all_zero_covariance_becomes_unknown_not_certain():
    assert tracking(covariance=[0.]*36)['pose']['covariance'] is None
    assert tracking(covariance=None)['pose']['covariance'] is None
    real = tracking()['pose']['covariance']
    assert real is not None and len(real) == 36


def test_quaternion_and_frames_survive_a_rotated_pose():
    half = 0.5*np.sqrt(2.)
    result = tracking(rotation=[0., 0., half, half])
    assert result['pose']['quaternion'] == pytest.approx([0., 0., half, half])
    assert result['pose']['frame_id'] == 'geoflow_odom'
    assert result['pose']['child_frame_id'] == 'camera_optical'


def test_passthrough_forwards_a_native_motus_odom_sample():
    native = tracking()
    forwarded = passthrough(json.dumps(native))
    assert forwarded['pose']['position'] == native['pose']['position']
    assert forwarded['vendor']['motus_slam']['stamp_ns'] == native['vendor']['motus_slam']['stamp_ns']


@pytest.mark.parametrize('payload', [
    '',
    'not json',
    json.dumps({'schema': 'motus.slam_input/2'}),
    json.dumps({'schema': 'motus.odom/1', 'pose': None}),
    json.dumps({'schema': 'motus.odom/1', 'pose': {'position': [1., 2., 3.]}}),
    None,
    42,
])
def test_passthrough_refuses_anything_that_is_not_a_pose(payload):
    assert passthrough(payload) is None


def test_segment_is_stable_for_one_source_gauge():
    assert segment_for('geoflow_odom') == segment_for('geoflow_odom')
    assert segment_for('geoflow_odom') != segment_for('other_odom')
    assert segment_for('camera/optical') == 'geoflow_camera_optical'
    assert segment_for('') == 'geoflow_odom'


def leg_sample(**changes):
    """Bumi's own leg odometry: motus.odom/1 without a quality block."""
    value = dict(schema='motus.odom/1', stamp_ms=1796240044949, frame='body',
                 units=dict(linear='m/s', angular='rad/s', length='m'),
                 twist=[0.]*6,
                 pose=dict(position=[.08, .32, .03], quaternion=[0., 0., -.59, .80],
                           frame_id='ubuntu_leg_odom_8ab9', child_frame_id='base_link',
                           covariance=[0.]*36),
                 vendor=dict(source='bumi_leg_kinematics', status='tracking', reason=None,
                             segment_id='8ab9b6ce7cc647e28657b2851f8c1d3a'))
    value.update(changes)
    return value


def test_passthrough_completes_a_sample_that_omits_the_quality_block():
    value = passthrough(json.dumps(leg_sample()))
    quality = value['vendor']['motus_slam']
    assert quality['status'] == 'tracking'
    assert quality['stamp_ns'] == 1796240044949*1_000_000
    assert quality['stamp_source'] == 'source_capture'
    assert quality['segment_id'] == '8ab9b6ce7cc647e28657b2851f8c1d3a'
    assert quality['clock_id'] == quality['segment_id']


def test_passthrough_says_whose_measurement_it_is_without_touching_it():
    value = passthrough(json.dumps(leg_sample()))
    assert value['vendor']['source'] == 'bumi_leg_kinematics'   # an existing claim stays
    assert value['pose']['position'] == [.08, .32, .03]


@pytest.mark.parametrize('vendor', [
    dict(status='lost', segment_id='s'),
    dict(status='idle', segment_id='s'),
])
def test_passthrough_refuses_a_source_that_is_not_tracking(vendor):
    assert passthrough(json.dumps(leg_sample(vendor=vendor))) is None


def test_passthrough_needs_a_timestamp_it_can_trust():
    value = leg_sample()
    del value['stamp_ms']
    assert passthrough(json.dumps(value)) is None
    value['stamp_ms'] = '1796240044949'
    assert passthrough(json.dumps(value)) is None
