"""The card may declare a planar floor and attach gravity from its own IMU.

This is what lets the fusion take heading from the leg odometry on Bumi
without changing the driver: the RGB-D card already subscribes to the camera
IMU and estimates its attitude; the external leg-odometry packet only lacks
the two fields the fusion checks.
"""
import numpy as np

from plugins.rgbd_external_input import PLANAR_GRAVITY_BOUND_RAD2, planar_gravity


def packet(**changes):
    value = {
        'schema': 'motus.odom/1', 'stamp_ms': 1_796_240_044_949,
        'pose': {'position': [0., 0., 0.], 'quaternion': [0., 0., 0., 1.],
                 'frame_id': 'leg_odom', 'child_frame_id': 'base_link'},
        'vendor': {'source': 'bumi_leg_kinematics', 'status': 'tracking'},
    }
    value.update(changes)
    return value


def level_quaternion():
    return [0., 0., 0., 1.]


def pitched_quaternion(degrees):
    half = np.radians(degrees) / 2.
    return [np.sin(half), 0., 0., np.cos(half)]


def test_missing_fields_are_filled_from_the_attitude():
    out = planar_gravity(packet(), pitched_quaternion(10.))
    assert out['motion_model'] == 'planar'
    gravity = out['vendor']['body_gravity']
    assert gravity['frame_id'] == 'base_link'
    assert gravity['stamp_ns'] == 1_796_240_044_949 * 1_000_000
    assert gravity['variance_bound_rad2'] == PLANAR_GRAVITY_BOUND_RAD2
    # R(q)^T [0,0,1] for a +10 deg pitch about x.
    assert np.allclose(gravity['up'], [0., np.sin(np.radians(10.)), np.cos(np.radians(10.))], atol=1e-9)


def test_level_attitude_states_up_is_z():
    out = planar_gravity(packet(), level_quaternion())
    assert np.allclose(out['vendor']['body_gravity']['up'], [0., 0., 1.], atol=1e-12)


def test_producer_declarations_are_never_overwritten():
    declared = {'body_gravity': dict(frame_id='base_link', stamp_ns=1, up=[0., 0., 1.], variance_bound_rad2=.5)}
    out = planar_gravity(packet(motion_model='pose', vendor=declared), pitched_quaternion(10.))
    assert out['motion_model'] == 'pose'
    assert out['vendor']['body_gravity'] == declared['body_gravity']


def test_absent_attitude_or_stamp_leaves_the_packet_untouched():
    original = packet()
    assert planar_gravity(original, None) == original
    no_stamp = packet(stamp_ms=None)
    assert planar_gravity(no_stamp, level_quaternion()) == no_stamp
    no_pose = packet(pose=None)
    assert planar_gravity(no_pose, level_quaternion()) == no_pose


def test_time_offset_moves_the_gravity_stamp_with_the_sample():
    out = planar_gravity(packet(time_offset_ns=7), level_quaternion())
    assert out['vendor']['body_gravity']['stamp_ns'] == 1_796_240_044_949 * 1_000_000 + 7


def test_input_packet_is_not_mutated():
    original = packet()
    snapshot = dict(original, vendor=dict(original['vendor']))
    planar_gravity(original, level_quaternion())
    assert original == snapshot
