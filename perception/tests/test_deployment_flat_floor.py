"""The shipped deployment turns the flat-floor assists on, and they reach the cards.

The Bumi test site is flat. `config.yaml` enables both switches; a slope,
stairs or multi-floor site must turn them off. These tests lock the shipped
defaults and prove each switch reaches the code that acts on it.
"""
import sys
from pathlib import Path

import pytest
import yaml

from plugins.pointcloud_slam_plugin import _DEFAULTS as SLAM_DEFAULTS
from plugins.pointcloud_slam_rtabmap import mapping_parameters
from plugins.rgbd_odometry import RgbdOdometryPlugin
from plugins.rgbd_odometry_contract import validate_start_inputs
from test_rgbd_odometry import Session
from test_rgbd_odometry_contract import declarations
from vision_stubs import _FakeExecutor


ROOT = Path(__file__).resolve().parents[1]


def shipped():
    return yaml.safe_load((ROOT / 'config.yaml').read_text())['plugins']


def test_shipped_config_enables_both_flat_floor_switches():
    cfg = shipped()
    assert cfg['rgbd_odometry']['planar_floor'] is True
    assert cfg['pointcloud_slam']['flat_floor'] is True


def test_mapping_parameters_constrain_registration_on_the_shipped_site(tmp_path):
    settings = {**SLAM_DEFAULTS, **shipped()['pointcloud_slam']}
    params = mapping_parameters(tmp_path / 'map.db', '/scope', settings)
    assert params['Reg/Force3DoF'] == 'true'


def test_planar_floor_reaches_the_session_calibration(monkeypatch):
    from plugins import rgbd_odometry as module

    class RecordingSession(Session):
        def __init__(self, calibration, executor, topic):
            super().__init__(calibration, executor, topic)
            self.calibration = calibration

    monkeypatch.setattr(module, 'RgbdSession', RecordingSession)
    monkeypatch.setattr(module, 'require_runtime', lambda: None)
    monkeypatch.setattr(sys.modules['rclpy.qos'], 'qos_profile_sensor_data', object(), raising=False)
    Session.created = []
    card = RgbdOdometryPlugin(shipped()['rgbd_odometry'], _FakeExecutor())
    try:
        result = card.dispatch('rgbd_odometry', dict(
            action='start', instance_id='one', input_topics=['/rgb', '/depth'],
            camera_info=declarations()))
        assert result['state'] == 'running', result
        assert Session.created[0].calibration['planar_floor'] is True
    finally:
        card.shutdown()


def test_the_external_stream_is_created_with_the_switch(monkeypatch):
    """Canvas sends color, depth, camera IMU and leg odometry in one start call."""
    from plugins import rgbd_odometry as module
    from plugins import rgbd_external_input as external

    class RecordingSession(Session):
        def __init__(self, calibration, executor, topic):
            super().__init__(calibration, executor, topic)
            self.calibration = calibration
            self.imu = object()

    seen = {}

    class RecordingStream:
        def __init__(self, topic, calibration, **kwargs):
            seen.update(kwargs, calibration=dict(calibration))

        def info(self):
            return {}

        def close(self):
            pass


    monkeypatch.setattr(module, 'RgbdSession', RecordingSession)
    monkeypatch.setattr(module, 'require_runtime', lambda: None)
    monkeypatch.setattr(external, 'ExternalOdometryInput', RecordingStream)
    monkeypatch.setattr(sys.modules['rclpy.qos'], 'qos_profile_sensor_data', object(), raising=False)
    Session.created = []
    card = RgbdOdometryPlugin(shipped()['rgbd_odometry'], _FakeExecutor())
    try:
        result = card.dispatch('rgbd_odometry', dict(
            action='start', instance_id='one',
            input_topics=['/rgb', '/depth', '/imu', '/leg'],
            input_bindings={'/imu': 'sensor/imu', '/leg': 'state/odom'},
            camera_info=declarations()))
        assert result['state'] == 'running', result
        assert seen['planar_floor'] is True
        assert seen['imu'] is not None
    finally:
        card.shutdown()


def test_the_switch_is_not_part_of_the_public_config_snapshot(monkeypatch):
    """Deployment switches must not grow the canvas config surface."""
    from plugins import rgbd_odometry as module
    monkeypatch.setattr(module, 'require_runtime', lambda: None)
    Session.created = []
    card = RgbdOdometryPlugin(shipped()['rgbd_odometry'], _FakeExecutor())
    try:
        tool = card.get_tools()[0]
        assert set(tool['configSchema']['properties']) == {'controller_rotation'}
    finally:
        card.shutdown()
