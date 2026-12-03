"""Touchdown detection and its effect on the inertial filter.

Synthetic streams only: a walk is a periodic vertical bounce on top of gravity,
a stand is the same stream with the bounce removed, and stairs are a step whose
stance drifts upward. The last two are the cases a naive detector gets wrong.
"""

import numpy as np
import pytest

from plugins.rgbd_fusion import InertialFilter, ShortTermFusion
from plugins.rgbd_gait_gate import GaitGate, Window
from test_rgbd_fusion import images, source

G = 9.80665
K = np.array([[500., 0, 319.5], [0, 500., 239.5], [0, 0, 1]])


def pose(x=0., z=0., quaternion=(0., 0., 0., 1.)):
    return dict(position=[x, 0., z], quaternion=list(quaternion),
                covariance=(np.eye(6)*.0001).ravel().tolist(),
                frame_id='run_odom', child_frame_id='optical')


def walk(period_ns=1_000_000_000, samples_per_period=100, amplitude=6., duty=.6):
    """Vertical specific force: a stance plateau, then a swing bump."""
    stamps, force, rate = [], [], []
    for index in range(samples_per_period*8):
        f = (index % samples_per_period)/samples_per_period
        if f < duty:
            vertical = 0.
        else:
            phase = (f-duty)/(1.-duty)
            vertical = amplitude*np.sin(np.pi*phase)
        stamps.append(1_000_000_000+index*period_ns//samples_per_period)
        force.append([0., 0., G+vertical])
        rate.append([0., 0., (1.5 if f >= duty else .02)])
    return stamps, force, rate


def feed(gate, stamps, force, rate):
    for stamp, f, w in zip(stamps, force, rate):
        gate.observe_imu(stamp, w, f, [0., 0., 1.])


def test_walk_separates_stance_from_swing_by_measured_amplitude():
    gate = GaitGate()
    stamps, force, rate = walk()
    feed(gate, stamps, force, rate)
    length = len(stamps)//8
    phases = [gate.window(stamp).phase for stamp in stamps[-length:]]
    # The last period repeats the same duty cycle, so both phases must appear.
    assert set(phases) <= {'stance', 'swing', 'impact'}
    assert 'swing' in phases and 'stance' in phases
    # Stance must be the quiet part of that last period.
    stance = [stamp for stamp in stamps[-length:] if gate.window(stamp).stance]
    span = stance[-1]-stance[0]
    assert span > 0


def test_standing_still_never_reports_a_touchdown():
    gate = GaitGate()
    stamps = [1_000_000_000+i*10_000_000 for i in range(120)]
    for stamp in stamps:
        gate.observe_imu(stamp, [0., 0., .01], [0., 0., G], [0., 0., 1.])
    assert all(gate.window(stamp).phase in ('stance', 'swing') for stamp in stamps)
    assert not gate.window(stamps[-1]).impact
    # A still robot is one continuous quiet run, never a burst of toy stances.
    assert gate.counts['stances'] <= 2


def test_stairs_are_not_flattened_into_a_false_stance():
    """A climb is a quiet stance whose level keeps rising, not a bounce."""
    gate = GaitGate()
    stamps, force, rate = walk()
    # Same quiet intervals, but each stance's vertical reading drifts upward:
    # this is what walking up a slope looks like to the accelerometer.
    shifted = []
    level = 0.
    for index, f in enumerate(force):
        if index % 100 == 0:
            level += .9
        shifted.append([0., 0., f[2]+level])
    feed(gate, stamps, shifted, rate)
    length = len(stamps)//8
    # Stance stays detectable, but no impact is claimed outside a real bounce.
    stamps_last = stamps[-length:]
    phases = [gate.window(stamp).phase for stamp in stamps_last]
    assert 'stance' in phases
    impacts = sum(1 for stamp in stamps_last if gate.window(stamp).impact)
    assert impacts < length*.5


def test_standing_still_never_offers_a_touchdown_to_the_filter():
    """No step has completed, so no vertical constraint may be claimed."""
    gate = GaitGate()
    for index in range(200):
        gate.observe_imu(1_000_000_000+index*5_000_000, [0., 0., .01], [0., 0., G], [0., 0., 1.])
    window = gate.window(1_000_000_000+199*5_000_000)
    assert window.phase == 'stance'
    assert not window.vertical_still


def test_a_completed_step_makes_the_next_stance_usable():
    gate = GaitGate()
    stamps, force, rate = walk()
    feed(gate, stamps, force, rate)
    assert gate.stance_span
    # Mid-stance of the last period, not the final (swing) sample.
    window = gate.window(stamps[-50])
    assert window.phase == 'stance' and window.vertical_still


def test_backwards_stamp_restarts_instead_of_bridging_epochs():
    gate = GaitGate()
    stamps, force, rate = walk()
    feed(gate, stamps, force, rate)
    before = gate.counts['continuity_resets']
    gate.observe_imu(1_000_000_000, [0., 0., 0.], [0., 0., G], [0., 0., 1.])
    assert gate.counts['continuity_resets'] == before+1
    assert not gate.stance_span


def test_window_never_extrapolates_past_measured_samples():
    gate = GaitGate()
    stamps, force, rate = walk()
    feed(gate, stamps, force, rate)
    assert gate.window(stamps[-1]+5_000_000_000) == Window('unknown', False, False, 0.)


def test_stance_windows_are_the_recorded_quiet_runs():
    gate = GaitGate()
    stamps, force, rate = walk()
    feed(gate, stamps, force, rate)
    found = gate.stance_windows(stamps[0], stamps[-1])
    assert found
    for start, end in found:
        assert end > start


# -- filter side -------------------------------------------------------------


def quiet_gate():
    """A gate whose every sample is stance, with the visual path disabled."""
    gate = GaitGate()
    for index in range(200):
        stamp = 1_000_000_000+index*5_000_000
        gate.observe_imu(stamp, [0., 0., .01], [0., 0., G], [0., 0., 1.])
    return gate


def test_vertical_zero_velocity_leaves_horizontal_motion_alone():
    f = InertialFilter(1_000_000_000, pose(), [.4, 0., .2], [0., 0., G], [0., 0., 0.], [0., 0., 0.])
    assert f.vertical_zero_velocity(.0025**2)
    # Horizontal motion survives; only the world-vertical axis is corrected,
    # and it moves toward zero rather than being forced to exactly zero.
    np.testing.assert_allclose(f.v[:2], [.4, 0.], atol=1e-12)
    assert abs(f.v[2]) < .01


def test_vertical_zero_velocity_rejects_invalid_variance():
    f = InertialFilter(1_000_000_000, pose(), [0., 0., 1.], [0., 0., G], [0., 0., 0.], [0., 0., 0.])
    assert not f.vertical_zero_velocity(0.)
    assert not f.vertical_zero_velocity(float('nan'))


def test_impact_noise_scale_widens_velocity_uncertainty_immediately():
    calm = InertialFilter(1_000_000_000, pose(), [0., 0., 0.], [0., 0., G], [0., 0., 0.], [0., 0., 0.])
    shocked = InertialFilter(1_000_000_000, pose(), [0., 0., 0.], [0., 0., G], [0., 0., 0.], [0., 0., 0.])
    shocked.acceleration_noise_scale = 8.
    for _ in range(10):
        calm.propagate(.005, [0., 0., 0.], [0., 0., G])
        shocked.propagate(.005, [0., 0., 0.], [0., 0., G])
    assert np.trace(shocked.P) > np.trace(calm.P)


def _corrected(**flags):
    f = InertialFilter(1_000_000_000, pose(), [0., 0., 0.], [0., 0., G], [0., 0., 0.], [0., 0., 0.])
    for _ in range(50):
        f.propagate(.005, [0., 0., 0.], [.05, 0., G])
    for name, value in flags.items():
        setattr(f, name, value)
    assert f.correct(pose(), np.eye(6)*.0001)
    return f


def test_enabled_bias_correction_is_identical_to_the_original_update():
    f = _corrected(acceleration_bias_correction=True)
    # A quiet frame must produce exactly the state the pre-change code did, so
    # the flag can only ever remove an update, never reshape one.
    assert f.ba is not None
    reference = InertialFilter(1_000_000_000, pose(), [0., 0., 0.], [0., 0., G], [0., 0., 0.], [0., 0., 0.])
    for _ in range(50):
        reference.propagate(.005, [0., 0., 0.], [.05, 0., G])
    reference.correct(pose(), np.eye(6)*.0001)
    np.testing.assert_allclose(f.ba, reference.ba, atol=1e-12)
    np.testing.assert_allclose(f.p, reference.p, atol=1e-12)


def test_frozen_bias_columns_leave_the_bias_estimate_untouched():
    """A touchdown reading is motion, not bias: the update must not move ba."""
    before = InertialFilter(1_000_000_000, pose(), [0., 0., 0.], [0., 0., G], [0., 0., 0.], [0., 0., 0.])
    for _ in range(50):
        before.propagate(.005, [0., 0., 0.], [.05, 0., G])
    bias = before.ba.copy()
    frozen = _corrected(acceleration_bias_correction=False)
    np.testing.assert_allclose(frozen.ba, bias, atol=1e-12)
    # Position is still corrected, so freezing the bias did not disable fusion.
    assert np.any(np.abs(np.array(frozen.camera_pose()['position'])) > 1e-9)


def test_gate_without_warmup_reports_unknown_and_changes_nothing():
    c = ShortTermFusion('run', 'optical', 'capture-clock', K)
    assert c.gait.window(1_000_000_000) == Window('unknown', False, False, 0.)
    assert c.gait.info(1_000_000_000)['status'] == 'warming_up'


def test_planted_samples_need_a_measured_stance():
    c = ShortTermFusion('run', 'optical', 'capture-clock', K)
    entries = [(1_000_000_000+i*5_000_000, np.zeros(3), np.array([0., 0., G]))
               for i in range(20)]
    assert c._planted(entries) is None  # no stance: the original average is kept


def test_planted_samples_are_taken_only_inside_a_recorded_stance():
    c = ShortTermFusion('run', 'optical', 'capture-clock', K)
    gate = quiet_gate()
    c.gait = gate
    entries = [(1_000_000_000+i*5_000_000, np.zeros(3), np.array([0., 0., G+.5*float(i)]))
               for i in range(200)]
    planted = c._planted(entries)
    assert planted is not None and len(planted) >= 5
    # Every returned reading came from a recorded stance span. Each entry's
    # accelerometer value encodes its own index, so no positional assumption.
    spans = gate.stance_windows(entries[0][0], entries[-1][0])
    inside = [row for stamp, _, row in entries if any(a <= stamp <= b for a, b in spans)]
    np.testing.assert_allclose(planted, np.array(inside), rtol=0., atol=0.)


# -- end to end --------------------------------------------------------------


def stand_stream(c, start, seconds):
    """Quiet standing: the only state in which this filter may initialize."""
    color, depth = images()
    step = 5_000_000
    sample = None
    for index in range(1, round(seconds/5e-3)+1):
        stamp = start+index*step
        c.observe_imu(source(stamp), stamp+1_000_000)
        if index % 20 == 0:
            sample = c.observe_frame(stamp, color, depth, pose(), stamp+1_000_000)
    return sample, start+round(seconds/5e-3)*step


def walk_stream(c, start, seconds, *, bounce=6.):
    """A step cycle: quiet stance, then a swing bump and body pitch."""
    color, depth = images()
    step = 5_000_000
    period = 100           # 0.5 s at 5 ms per sample, a realistic 2 Hz step cycle
    sample = None
    for index in range(1, round(seconds/5e-3)+1):
        stamp = start+index*step
        phase = (index % period)/period
        vertical = 0. if phase < .6 else bounce*np.sin(np.pi*(phase-.6)/.4)
        pitch_rate = .0 if phase < .6 else .35
        c.observe_imu(source(stamp, angular_velocity=[0., pitch_rate, 0.],
                             linear_acceleration=[0., 0., G+vertical]), stamp+1_000_000)
        if index % 10 == 0:
            # The camera rides the body, so the visual height wobbles too.
            wobble = .008*np.sin(2*np.pi*phase)
            sample = c.observe_frame(stamp, color, depth, pose(0., wobble), stamp+1_000_000)
    return sample, start+round(seconds/5e-3)*step


def test_walk_after_a_stand_keeps_tracking_and_uses_touchdowns():
    """The normal deployment order: the robot stands, initializes, then walks."""
    c = ShortTermFusion('run', 'optical', 'capture-clock', K)
    _, t = stand_stream(c, 1_000_000_000, 3.)
    assert c.status(t+1_000_000) == 'tracking'
    assert c.filter is not None
    before = c.gait_updates
    sample, t = walk_stream(c, t, 4.)
    assert c.status(t+1_000_000) == 'tracking'
    assert sample['pose'] is not None
    assert c.gait.counts['stances'] >= 3
    # Every step's stance must contribute a vertical constraint; without it the
    # bounce integrates freely between visual frames.
    assert c.gait_updates > before+3
    # The body's real height never moved, so neither may the estimate wander.
    assert abs(sample['pose']['position'][2]) < .05


def test_stream_shorter_than_warmup_changes_nothing():
    """Below the detector's warmup no window may be claimed, so no update is."""
    c = ShortTermFusion('run', 'optical', 'capture-clock', K)
    # 0.15 s at 5 ms is 30 samples, under the detector's 40-sample warmup.
    stand_stream(c, 1_000_000_000, .15)
    assert c.gait.info()['status'] == 'warming_up'
    assert c.gait_updates == 0
    assert c.gait.covering_span(1_000_000_000+30*5_000_000) is None
