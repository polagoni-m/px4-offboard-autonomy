"""Unit tests of the analyzer signal metrics on synthetic signals with known answers."""

import math

import numpy as np
import pytest
from telemetry_analyzer import checks

RATE = 50.0


def _t(seconds):
    return np.arange(0.0, seconds, 1.0 / RATE)


def test_tracking_error_known_offset():
    p = np.zeros((100, 3))
    r = np.zeros((100, 3))
    r[:, 0] = 0.3
    r[:, 2] = 0.4
    st = checks.tracking_error(p, r)
    assert st.rmse_m == pytest.approx(0.5)
    assert st.max_error_m == pytest.approx(0.5)
    assert st.rmse_xy_m == pytest.approx(0.3)
    assert st.rmse_z_m == pytest.approx(0.4)


def test_tracking_error_empty():
    st = checks.tracking_error(np.zeros((0, 3)), np.zeros((0, 3)))
    assert st.samples == 0 and math.isnan(st.rmse_m)


@pytest.mark.parametrize('delay_s', [0.0, 0.1, 0.3, 0.74])
def test_estimate_lag_recovers_known_delay(delay_s):
    rng = np.random.default_rng(1)
    t = _t(40.0)
    # Band-limited random velocity profile, delayed copy plus noise.
    base = np.convolve(rng.standard_normal(t.size + 200), np.ones(25) / 25, 'same')
    k = int(round(delay_s * RATE))
    cmd = base[200:]
    meas = base[200 - k:base.size - k] + 0.01 * rng.standard_normal(t.size)
    le = checks.estimate_lag(np.stack([cmd, 0.5 * cmd], 1), np.stack([meas, 0.5 * meas], 1),
                             RATE, 2.0)
    assert le.lag_s == pytest.approx(delay_s, abs=1.0 / RATE)
    assert le.peak_correlation > 0.9


def test_estimate_lag_negative_when_measured_leads():
    t = _t(30.0)
    cmd = np.sin(2 * np.pi * 0.2 * t) + np.sin(2 * np.pi * 0.53 * t)
    meas = np.sin(2 * np.pi * 0.2 * (t + 0.2)) + np.sin(2 * np.pi * 0.53 * (t + 0.2))
    assert checks.estimate_lag(cmd, meas, RATE, 1.0).lag_s == pytest.approx(-0.2, abs=0.02)


def test_estimate_lag_degenerate_inputs():
    assert math.isnan(checks.estimate_lag(np.zeros(100), np.zeros(100), RATE).lag_s)
    assert math.isnan(checks.estimate_lag(np.ones(3), np.ones(3), RATE).lag_s)


def test_oscillation_finds_injected_frequency():
    rng = np.random.default_rng(2)
    t = _t(30.0)
    slow = 0.3 * np.sin(2 * np.pi * 0.05 * t)                  # slow tracking error
    osc = 0.08 * np.sin(2 * np.pi * 1.25 * t)                   # the oscillation
    e = np.stack([slow + osc + 0.003 * rng.standard_normal(t.size),
                  0.003 * rng.standard_normal(t.size), np.zeros(t.size)], 1)
    o = checks.oscillation(e, RATE, (0.5, 10.0), 1.0, 0.25)
    assert o.peak_hz == pytest.approx(1.25, abs=0.25)
    assert o.peak_fraction > 0.8
    assert o.hp_rms_m > 0.04
    assert o.zero_crossing_hz == pytest.approx(1.25, abs=0.2)


def test_oscillation_quiet_on_noise_and_slow_error():
    rng = np.random.default_rng(3)
    t = _t(30.0)
    e = np.stack([0.5 * np.sin(2 * np.pi * 0.03 * t) + 0.002 * rng.standard_normal(t.size),
                  0.002 * rng.standard_normal(t.size), np.zeros(t.size)], 1)
    o = checks.oscillation(e, RATE, (0.5, 10.0), 1.0, 0.25)
    assert o.hp_rms_m < 0.01
    assert o.peak_fraction < 0.5


def test_oscillation_short_segment_is_nan():
    assert math.isnan(checks.oscillation(np.zeros(10), RATE).hp_rms_m)


def test_saturation_duty_thrust_and_motors():
    thrust = np.array([0.5, 0.75, 0.749, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6])
    motors = np.full((10, 4), 0.5)
    motors[5, 2] = 1.0
    motors[:, 3] = np.nan                       # unused output
    s = checks.saturation_duty(thrust, 0.75, motors, 0.99, 0.01)
    assert s.thrust_duty == pytest.approx(0.2)
    assert s.motor_duty == pytest.approx(0.1)
    assert s.duty == pytest.approx(0.3)
    assert checks.saturation_duty(np.array([]), 1.0).samples == 0


def test_dropouts_counts_gaps_inside_window():
    t = list(np.arange(0.0, 10.0, 0.02))
    t = [x for x in t if not (3.0 < x < 3.4) and not (7.0 < x < 7.03)]
    d = checks.dropouts(t, 50.0, 3.0)
    assert d.count == 1                          # the 40 ms gap is below 3 periods
    assert d.longest_s == pytest.approx(0.4, abs=0.021)
    assert d.total_s == pytest.approx(0.38, abs=0.03)
    # A stream that stops early counts at the window edge.
    d = checks.dropouts(np.arange(0.0, 5.0, 0.02), 50.0, 3.0, window=(0.0, 6.0))
    assert d.count == 1
    assert checks.dropouts([1.0], 50.0).count == 0


def test_resample_and_high_pass():
    t = np.array([0.0, 0.5, 0.5, 1.0, 2.0])
    x = np.array([0.0, 1.0, 1.0, 2.0, 4.0])
    g, y = checks.resample(t, x, 10.0)
    assert g[1] == pytest.approx(0.1) and y[5] == pytest.approx(1.0)
    hp = checks.high_pass(np.full(50, 3.0), RATE, 1.0)
    assert np.allclose(hp, 0.0)
    assert np.allclose(checks.moving_average(np.arange(5.0), 1), np.arange(5.0))


def test_lag_of_signal_with_nan_is_nan():
    t = np.arange(0.0, 20.0, 0.02)
    x = np.sin(t)
    y = np.roll(x, 5)
    y[100] = np.nan
    assert math.isnan(checks.estimate_lag(x, y, 50.0).lag_s)
