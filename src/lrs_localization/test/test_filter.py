# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
# AI assistance: EKF, Jacobian, timestamp and fault regression tests.
import math
import numpy as np
import pytest
from lrs_localization.filter import Filter, Fusion, Settings
from lrs_localization.protocol import Measurement, wrap


def test_prediction_elapsed_time_and_bias_covariance():
    f = Filter([1, 2, 3], 3.13, np.eye(3))
    f.x[3:6], f.x[7] = [2, -1, .5], .02
    old = f.P.copy()
    f.predict(.07, .32, .000016)
    assert np.allclose(f.x[:3], [1.14, 1.93, 3.035])
    assert f.x[6] == pytest.approx(wrap(3.13+.3*.07))
    assert f.P[6, 7] == pytest.approx(-.07*old[7, 7]-1e-8*.07**2/2)
    assert f.P[0, 0] > old[0, 0]
    with pytest.raises(ValueError):
        f.predict(-.01, 0, .1)


def test_nonlinear_vo_jacobian_by_finite_difference():
    x = np.array([1., 2., 3., .7, -.4, .2, 1.2, .02])
    _, H = Filter.vo_model(x)
    for j in range(8):
        step = np.eye(8)[j]*1e-6
        numerical = (Filter.vo_model(x+step)[0]-Filter.vo_model(x-step)[0])/2e-6
        assert np.allclose(H[:, j], numerical, atol=1e-8)
    assert Filter.vo_model(np.array([0, 0, 0, 0, 1, 0, math.pi/2, 0]))[0][0] == pytest.approx(1)


def test_gate_uses_covariance_and_rejection_does_not_change_state():
    f = Filter([0, 0, 0], 0, np.eye(3)*.01)
    x, p = f.x.copy(), f.P.copy()
    accepted, nis = f.gps(np.array([7., 0, 0]), np.eye(3)*.36)
    assert not accepted and nis > f.settings.gps_gate
    assert np.array_equal(x, f.x) and np.array_equal(p, f.P)
    # The same residual can be plausible with a genuinely uncertain prediction.
    f.P[:3, :3] = np.eye(3)*20
    assert f.gps(np.array([7., 0, 0]), np.eye(3)*.36)[0]


@pytest.mark.parametrize('bias', [-.025, .018])
def test_bias_observable_from_vo_and_yaw_wrap(bias):
    f = Filter([0, 0, 0], math.pi-.01, np.eye(3))
    for k in range(1, 3001):
        f.predict(.01, .1+bias, .000016)
        if k % 3 == 0:
            f.vo(np.array([0., 0, 0, wrap(math.pi-.01+.1*k*.01)]), np.eye(4)*.0001)
    assert abs(f.x[7]-bias) < .0003
    assert abs(wrap(f.x[6]-(math.pi-.01+3))) < .001
    assert np.linalg.eigvalsh(f.P).min() > 0


def sample(kind, t, value):
    return Measurement(kind, round(t*1e9), np.array(value, dtype=float),
                       np.eye({'imu': 1, 'vo': 4, 'gps': 3}[kind])*.01)


def test_asynchronous_order_duplicates_late_and_outages():
    settings = Settings(initial_gps_samples=2)
    fusion = Fusion(settings)
    fusion.add(sample('imu', 0, [.01]))
    fusion.add(sample('vo', 0, [0, 0, 0, 0]))
    fusion.add(sample('gps', 0, [1, 2, 0]))
    fusion.add(sample('gps', .2, [1, 2, 0]))
    fusion.add(sample('imu', .3, [.01]))
    assert fusion.filter is not None
    # VO delayed 20 ms remains admissible; equal stamp across sensors is valid.
    fusion.add(sample('vo', .28, [0, 0, 0, 0]))
    fusion.add(sample('imu', .3, [.01]))
    fusion.add(sample('gps', .01, [1, 2, 0]))
    assert fusion.counts['duplicate'] == 1 and fusion.counts['late'] == 1
    for k in range(31, 1801):
        fusion.add(sample('imu', k*.01, [.01]))
        if k % 3 == 0 and not 1000 <= k < 1300:  # three-second VO outage
            fusion.add(sample('vo', k*.01, [0, 0, 0, 0]))
    fusion.add(sample('gps', 18.01, [1, 2, 0]))  # GPS returns after >15 sec
    fusion.flush()
    assert fusion.counts['gps_accepted'] == 1
    assert np.all(np.isfinite(fusion.filter.P))
    assert np.linalg.eigvalsh(fusion.filter.P).min() > 0
    assert np.linalg.norm(fusion.filter.x[:3]-[1, 2, 0]) < .01


def test_bounded_arrival_jitter_produces_same_result_as_stamp_order():
    settings = Settings(initial_gps_samples=2)
    measurements = []
    for k in range(501):
        t = k*.01
        measurements.append(sample('imu', t, [.012]))
        if k % 3 == 0:
            measurements.append(sample('vo', t, [.2, 0, 0, 0]))
        if k % 20 == 0:
            measurements.append(sample('gps', t, [1+.2*t, 2, 0]))
    priority = {'imu': 0, 'vo': 1, 'gps': 2}
    ordered = sorted(measurements, key=lambda m: (m.stamp, priority[m.kind]))
    reference, jittered = Fusion(settings), Fusion(settings)
    rng = np.random.default_rng(2026)
    arrivals = sorted([(m.stamp+rng.uniform(0, 20_000_000), i, m) for i, m in enumerate(ordered)])
    for m in ordered:
        reference.add(m)
    for _, _, m in arrivals:
        jittered.add(m)
    reference.flush()
    jittered.flush()
    assert jittered.counts['late'] == 0
    assert np.allclose(jittered.filter.x, reference.filter.x, atol=1e-12)
    assert np.allclose(jittered.filter.P, reference.filter.P, atol=1e-12)
