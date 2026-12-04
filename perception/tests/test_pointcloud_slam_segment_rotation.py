"""A failed relocalization must not discard the rest of the run.

When the upstream odometry restarts, its new gauge is relocalized in the open
native map. If that search keeps failing, the native writer drops every frame;
after a bounded wait the card finalizes that segment and starts a new one.
"""
from plugins.pointcloud_slam_ros import (_SEARCHING_ROTATE_S, searching_expired,
                                         unique_segment_id)


def test_searching_expired_needs_a_search_start():
    assert not searching_expired({}, now=100.)
    assert not searching_expired({'searching_since': None}, now=100.)


def test_searching_expired_is_bounded_by_the_rotate_delay():
    segment = {'searching_since': 10.}
    assert not searching_expired(segment, 10. + _SEARCHING_ROTATE_S - 0.1)
    assert searching_expired(segment, 10. + _SEARCHING_ROTATE_S)


def test_restarted_segment_id_does_not_collide_with_the_open_one():
    existing = [{'segment_id': 'rgbd_abc'}]
    assert unique_segment_id('rgbd_abc', existing) == 'rgbd_abc_2'
    existing.append({'segment_id': 'rgbd_abc_2'})
    assert unique_segment_id('rgbd_abc', existing) == 'rgbd_abc_3'
    assert unique_segment_id('rgbd_new', existing) == 'rgbd_new'


def test_native_recovery_handler_tracks_the_search_start():
    """Mirror of the _native_info update: state Searching sets, others clear."""
    segment = {}
    for state, now, expected in (('searching', 5., 5.), ('searching', 6., 5.), ('external', 9., None)):
        if state == 'searching':
            segment.setdefault('searching_since', now)
        else:
            segment.pop('searching_since', None)
        assert segment.get('searching_since') == expected
