"""The browser-mapping viewer builds its cloud without ROS.

The ROS wiring is a thin adapter; everything that decides what the browser
shows is pure numpy here, so it can be tested on a laptop.
"""
import numpy as np

from tools.mapping_web import WebMap, encode, place, rigid, voxel_downsample


def test_encode_uses_a_16_byte_stride_with_colour():
    points = np.array([[1., 2., 3.], [4., 5., 6.]], np.float32)
    rgb = np.array([0xFF0000, 0x00FF00], np.uint32)
    blob = encode(points, rgb)
    assert len(blob) == 2 * 16
    floats = np.frombuffer(blob[:8], '<f4')
    assert list(floats) == [1., 2.]
    colours = np.frombuffer(blob, np.uint8).reshape(2, 16)[:, 12:16]
    assert colours[0].tolist() == [255, 0, 0, 255]
    assert colours[1].tolist() == [0, 255, 0, 255]


def test_voxel_downsample_keeps_one_point_per_voxel_and_bounds_the_count():
    points = np.array([[0.01, 0., 0.], [0.02, 0., 0.], [1., 0., 0.]], np.float32)
    rgb = np.array([1, 2, 3], np.uint32)
    pts, colours = voxel_downsample(points, rgb, .1, 10)
    assert len(pts) == 2 and len(colours) == 2
    pts, colours = voxel_downsample(points, rgb, .1, 1)
    assert len(pts) == 1 and len(colours) == 1


def test_place_applies_a_rigid_pose():
    points = np.array([[1., 0., 0.]], np.float32)
    pose = np.eye(4)
    pose[:3, 3] = [10., 20., 30.]
    assert place(points, pose)[0].tolist() == [11., 20., 30.]
    assert rigid(np.eye(4).tolist()).shape == (4, 4)


def _frames():
    import cv2
    h, w = 48, 64
    depth = np.full((h, w), 2000, np.uint16)       # a flat 2 m surface, 1 mm units
    image = np.zeros((h, w, 3), np.uint8)
    image[:, :] = (0, 0, 255)                      # BGR red
    ok, depth_png = cv2.imencode('.png', depth)
    assert ok
    import zlib
    # The viewer decompresses a bare zlib 16UC1 stream, exactly like the card.
    depth_zlib = zlib.compress(depth.tobytes())
    ok, colour_jpeg = cv2.imencode('.jpg', image)
    assert ok
    return colour_jpeg.tobytes(), depth_zlib


def test_a_node_becomes_a_coloured_cloud_at_its_optimised_pose():
    colour, depth = _frames()
    state = WebMap(voxel=.05, max_points=50_000, stride=4, max_range=6., log=lambda *_: None)
    state.set_camera(np.array([[60., 0., 32.], [0., 60., 24.], [0., 0., 1.]]), (48, 64), .001)
    stamp = 1_000_000_000
    state.remember('color', stamp, colour)
    state.remember('depth', stamp, depth)
    state.add_node('seg', 1, stamp)
    assert ('seg', 1) in state.node_clouds
    pose = np.eye(4)
    pose[:3, 3] = [1., 2., 0.]
    state.set_graph('seg', {1: pose})
    assert state.status['points'] > 0
    assert state.status['nodes'] == 1 and state.status['segments'] == 1
    assert len(state.blob) == state.status['points'] * 16


def test_a_node_seen_before_the_camera_is_known_is_retried():
    colour, depth = _frames()
    state = WebMap(voxel=.05, max_points=50_000, stride=4, max_range=6., log=lambda *_: None)
    stamp = 1_000_000_000
    state.remember('color', stamp, colour)
    state.remember('depth', stamp, depth)
    state.add_node('seg', 7, stamp)                # camera not set yet
    assert ('seg', 7) not in state.node_clouds
    state.set_camera(np.array([[60., 0., 32.], [0., 60., 24.], [0., 0., 1.]]), (48, 64), .001)
    state.retry_pending()
    assert ('seg', 7) in state.node_clouds


def test_frames_far_from_the_node_stamp_are_not_used():
    colour, depth = _frames()
    state = WebMap(voxel=.05, max_points=50_000, stride=4, max_range=6., log=lambda *_: None)
    state.set_camera(np.array([[60., 0., 32.], [0., 60., 24.], [0., 0., 1.]]), (48, 64), .001)
    state.remember('color', 1_000_000_000, colour)
    state.remember('depth', 1_000_000_000, depth)
    state.add_node('seg', 1, 2_000_000_000)        # one second later
    assert ('seg', 1) not in state.node_clouds
