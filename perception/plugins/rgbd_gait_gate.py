"""Touchdown windows for a legged camera target, measured from its own IMU.

A bipedal robot bounces the camera several centimetres every step and pitches
it by several degrees. The inertial filter cannot tell that bounce from real
motion, so the vertical channel integrates it and every visual frame has to
pull it back. Nothing here decides whether a pose is admitted: it only reports
where in the step cycle a capture falls, and the filter changes what it trusts.

Thresholds are derived from the observed signal, never assumed from a nominal
cadence: a detector tuned to a 2 Hz walk is wrong for a shuffle and wrong for a
run. The only fixed quantities are the robust statistics themselves (a median
and a MAD), the physical fact that a stance phase must contain a quiet interval,
and hard caps that keep a pathological stream from turning everything into a
window.

A quiet run only counts as a stance after the body has moved between runs, so
standing still can never masquerade as a step.
"""
from collections import deque
from dataclasses import dataclass

import numpy as np


# A stance needs at least this much quiet time to mean anything.
_STANCE_MIN_NS = 60_000_000
# An impact search looks back this far for the sample it classifies.
_IMPACT_LOOKBACK_NS = 250_000_000
# Hard bound on a recorded stance span so a still robot is not one giant stance
# and an unclassifiable stream cannot swallow the whole segment.
_SPAN_MAX_NS = 400_000_000
# Robust scale floors: below this the signal is quiet and nothing is claimed.
_VERTICAL_FLOOR_MPS2 = .35
_GYRO_FLOOR_RAD = .15
# A quiet sample is within this many robust deviations of the local median.
_QUIET_DEVIATIONS = 1.
# An impact must exceed the local median by this many robust deviations.
_IMPACT_DEVIATIONS = 3.5
# How much history the local robust statistics need before they may decide.
_WARMUP_SAMPLES = 40
_HISTORY_SAMPLES = 600


@dataclass(frozen=True)
class Window:
    """Where one capture falls in the step cycle. Never a pose claim."""
    phase: str           # 'unknown' | 'swing' | 'impact' | 'stance'
    stance: bool
    impact: bool
    confidence: float    # 0..1; the filter scales what it trusts by this
    # Relative trust for a vertical zero-velocity update at this stamp.
    vertical_still: bool = False

    def to_dict(self):
        return dict(phase=self.phase, stance=self.stance, impact=self.impact,
                    confidence=round(self.confidence, 3), vertical_still=self.vertical_still)


_UNKNOWN = Window('unknown', False, False, 0.)


def _median_mad(values):
    ordered = np.sort(np.asarray(values, dtype=float))
    size = ordered.size
    if not size:
        return 0., 0.
    center = .5*(ordered[size//2]+ordered[(size-1)//2])
    return float(center), float(np.median(np.abs(ordered-center)))


def _bounded_span(start, end):
    """Keep the most recent `_SPAN_MAX_NS` of a quiet run.

    A robot standing still is one enormous quiet run. Bounding it from the
    newest end keeps the samples that matter for 'is a foot planted now' and
    stops a long standing period from being discarded as one old span.
    """
    return (max(start, end-_SPAN_MAX_NS), end)


class GaitGate:
    """Report step-cycle position for capture stamps already flowing through.

    Statistics live in the sensor clock (`stamp_ns`), so a window is attached to
    the capture it was measured at, not to the wall time the advice is used.
    `observe_imu` maintains one incremental quiet run; `window` and
    `stance_windows` only read what was measured and never mutate.
    """

    def __init__(self, *, clock=None):
        self.clock = clock
        self.vertical = deque(maxlen=_HISTORY_SAMPLES)   # (stamp, signed vertical specific force)
        self.speed = deque(maxlen=_HISTORY_SAMPLES)      # (stamp, |angular velocity|)
        self.stance_span = deque(maxlen=64)              # (start, end) classified quiet runs
        self._run = None                                 # open quiet run (start, last)
        self._timeline = None                            # last stamp seen
        # A quiet run only counts as a stance once the body has moved between
        # runs. Standing still is one endless quiet run, and constraining the
        # vertical state there is the whole-body zero-velocity update's job.
        self._cycles = 0
        self.counts = dict(samples=0, impacts=0, stances=0, continuity_resets=0)
        self.reason = None

    # -- measurement ------------------------------------------------------

    def _restart(self, stamp_ns):
        """A backwards stamp means a new source epoch; never bridge across it."""
        self.vertical.clear()
        self.speed.clear()
        self.stance_span.clear()
        self._run = None
        self._timeline = stamp_ns
        self.counts['continuity_resets'] += 1

    def observe_imu(self, stamp_ns, angular_velocity, linear_acceleration, up):
        """One inertial sample in camera axes; `up` is the world-up unit vector."""
        if type(stamp_ns) is not int or stamp_ns <= 0:
            return None
        try:
            rate = np.asarray(angular_velocity, dtype=float)
            force = np.asarray(linear_acceleration, dtype=float)
            axis = np.asarray(up, dtype=float)
        except (TypeError, ValueError):
            return None
        if rate.shape != (3,) or force.shape != (3,) or axis.shape != (3,):
            return None
        if not (np.isfinite(rate).all() and np.isfinite(force).all() and np.isfinite(axis).all()):
            return None
        norm = float(np.linalg.norm(axis))
        if not .5 < norm < 1.5:
            return None
        axis = axis/norm
        # Specific force along world up minus gravity: a bounce is an excess, a
        # free-fall is a deficit. Both are departures from a stance reading.
        vertical = float(force@axis) - 9.80665
        if self._timeline is not None and stamp_ns <= self._timeline:
            self._restart(stamp_ns)
        self._timeline = stamp_ns
        self.vertical.append((stamp_ns, vertical))
        self.speed.append((stamp_ns, float(np.linalg.norm(rate))))
        self.counts['samples'] += 1
        self._advance_run(stamp_ns, vertical, vertical)
        return vertical

    def _advance_run(self, stamp_ns, vertical, rate):
        """Classify this sample against the current statistics and extend a run."""
        statistics = self._statistics()
        if statistics is None:
            self._run = None
            return
        center, scale, rate_center, rate_scale = statistics
        quiet = abs(vertical-center) <= _QUIET_DEVIATIONS*scale and abs(rate-rate_center) <= _QUIET_DEVIATIONS*rate_scale
        if quiet:
            self._run = (self._run[0], stamp_ns) if self._run is not None else (stamp_ns, stamp_ns)
            return
        if abs(vertical-center) > _IMPACT_DEVIATIONS*scale:
            self.counts['impacts'] += 1
        self._close_run()

    def _close_run(self):
        run, self._run = self._run, None
        if run is None:
            return
        start, end = run
        if end-start < _STANCE_MIN_NS:
            return
        span = _bounded_span(start, end)
        self.stance_span.append(span)
        self.counts['stances'] += 1
        # The body moved between two quiet runs: one step has completed.
        self._cycles += 1

    # -- decision ---------------------------------------------------------

    def _statistics(self):
        if len(self.vertical) < _WARMUP_SAMPLES:
            return None
        values = [v for _, v in self.vertical]
        rates = [r for _, r in self.speed]
        center, spread = _median_mad(values)
        rate_center, rate_spread = _median_mad(rates)
        return (center, max(1.4826*spread, _VERTICAL_FLOOR_MPS2),
                rate_center, max(1.4826*rate_spread, _GYRO_FLOOR_RAD))

    def window(self, stamp_ns):
        """The step-cycle position of one capture stamp. Read-only."""
        if type(stamp_ns) is not int or stamp_ns <= 0 or self._timeline is None:
            return _UNKNOWN
        statistics = self._statistics()
        if statistics is None:
            return _UNKNOWN
        if stamp_ns > self._timeline or (self.vertical and stamp_ns < self.vertical[0][0]):
            return _UNKNOWN  # never extrapolate a window past measured samples
        center, scale, rate_center, rate_scale = statistics
        sample = self._nearest(stamp_ns)
        if sample is None:
            return _UNKNOWN
        at, vertical = sample
        rate = self._rate_near(at)
        deviated = abs(vertical-center)/scale
        quiet_rate = rate is not None and abs(rate-rate_center) <= _QUIET_DEVIATIONS*rate_scale
        if deviated > _IMPACT_DEVIATIONS:
            return Window('impact', False, True, min(1., (deviated-_IMPACT_DEVIATIONS)/_IMPACT_DEVIATIONS))
        if deviated <= _QUIET_DEVIATIONS and quiet_rate:
            # Only after the body has actually moved can a quiet stretch be a
            # stance inside a step rather than simply standing still.
            return Window('stance', True, False, min(1., 1.-deviated/_IMPACT_DEVIATIONS),
                          vertical_still=self._cycles > 0)
        return Window('swing', False, False, min(1., deviated/_IMPACT_DEVIATIONS))

    def stance_windows(self, start_ns, end_ns):
        """Intersection of [start, end] with measured stance, or None.

        The inertial filter samples gravity and accelerometer bias only while a
        foot was actually planted, so a bounce cannot be mistaken for either.
        The run still open at the newest sample counts: at startup the robot is
        typically standing, and waiting for it to break would discard exactly
        the quiet interval initialization needs.
        """
        if type(start_ns) is not int or type(end_ns) is not int or end_ns <= start_ns:
            return None
        spans = list(self.stance_span)
        if self._run is not None and self._run[1]-self._run[0] >= _STANCE_MIN_NS:
            spans.append(_bounded_span(*self._run))
        covered = [(max(start_ns, a), min(end_ns, b)) for a, b in spans
                   if b > start_ns and a < end_ns]
        covered = [(a, b) for a, b in covered if b-a >= _STANCE_MIN_NS]
        return covered or None

    @property
    def ready(self):
        return self._statistics() is not None

    def covering_span(self, stamp_ns):
        """The measured stance span containing this capture, or None.

        Unlike `stance_windows`, this asks about one instant rather than an
        interval, so it is the right question for 'was a foot planted here'.
        """
        if type(stamp_ns) is not int:
            return None
        spans = list(self.stance_span)
        if self._run is not None and self._run[1]-self._run[0] >= _STANCE_MIN_NS:
            spans.append(_bounded_span(*self._run))
        for start, end in spans:
            if end-start >= _STANCE_MIN_NS and start <= stamp_ns <= end:
                return (start, end)
        return None

    def info(self, stamp_ns=None):
        statistics = self._statistics()
        return dict(enabled=True, status='measuring' if statistics is not None else 'warming_up',
                    **self.counts,
                    stance_spans=len(self.stance_span),
                    vertical_floor_mps2=_VERTICAL_FLOOR_MPS2,
                    window=(self.window(stamp_ns).to_dict() if stamp_ns is not None else None),
                    reason=self.reason)

    def clear(self, reason=None):
        self.vertical.clear()
        self.speed.clear()
        self.stance_span.clear()
        self._run = None
        self._timeline = None
        self.reason = reason

    # -- internals --------------------------------------------------------

    def _nearest(self, stamp_ns):
        # History is short and monotonic; a reverse scan beats an index here.
        for entry in reversed(self.vertical):
            if entry[0] <= stamp_ns:
                return entry if stamp_ns-entry[0] <= _IMPACT_LOOKBACK_NS else None
        return None

    def _rate_near(self, stamp_ns):
        for at, rate in reversed(self.speed):
            if at <= stamp_ns:
                return rate
        return None
