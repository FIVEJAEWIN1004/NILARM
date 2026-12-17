"""ZV input shaper (joint_trajectory) and the vibration measurement analysis."""

import math

import numpy as np
import pytest

from arm_control_pkg.pumpkin_harvest import joint_trajectory as jt
from arm_control_pkg.pumpkin_harvest.tools import arm_vibration_measure as meas


def test_zv_shaper_weights_and_delay():
    a1, a2, delay = jt.zv_shaper(5.0, 0.0)
    assert (a1, a2) == pytest.approx((0.5, 0.5))
    assert delay == pytest.approx(0.1)  # half of 1 / 5 Hz
    a1, a2, _ = jt.zv_shaper(5.0, 0.1)
    assert a1 + a2 == pytest.approx(1.0) and a1 > a2


def test_shaped_trapezoid_ends_exactly_and_never_speeds_up():
    q0, q1 = np.zeros(5), np.radians([60, 10, 0, 0, 0])
    hz = 100.0
    plain = list(jt.trapezoid_path(q0, q1, 300.0, 2000.0, hz))
    shaped = jt.zv_shape(q0, plain, hz, freq_hz=5.0, damping=0.05)
    assert len(shaped) == len(plain) + 10  # + half a 5 Hz period at 100 Hz
    np.testing.assert_array_equal(shaped[-1], q1)

    def peak(path, order):
        p = np.degrees(np.asarray([q0] + list(path)))
        for _ in range(order):
            p = np.diff(p, axis=0) * hz
        return float(np.max(np.abs(p)))

    assert peak(shaped, 1) <= peak(plain, 1) + 1e-6
    assert peak(shaped, 2) <= peak(plain, 2) + 1e-6


def test_shaper_off_leaves_the_path(monkeypatch):
    monkeypatch.setattr(jt, "SHAPER_FREQ_HZ", None)
    path = [np.ones(5), np.full(5, 2.0)]
    assert [list(p) for p in jt.zv_shape(np.zeros(5), path, 100.0)] == [list(p) for p in path]


def test_measured_shaper_is_on():
    assert jt.SHAPER_FREQ_HZ == pytest.approx(5.8)
    assert jt.zv_shaper(jt.SHAPER_FREQ_HZ, jt.SHAPER_DAMPING)[2] == pytest.approx(0.087, abs=0.002)


def test_shaping_cancels_a_simulated_tip_mode():
    """A 2nd-order 'tip' (5 Hz, 3 % damping) driven by the joint command:
    the shaped move leaves far less residual swing."""
    f, z, hz = 5.0, 0.03, 1000.0
    w = 2 * math.pi * f
    q0, q1 = np.zeros(5), np.radians([60, 0, 0, 0, 0])
    plain = [p[0] for p in jt.trapezoid_path(q0, q1, 300.0, 3000.0, hz)]
    shaped = [p[0] for p in jt.zv_shape(q0, [np.array([v, 0, 0, 0, 0]) for v in plain],
                                        hz, freq_hz=f, damping=z)]

    def residual(cmd):
        x = v = 0.0
        cmd = list(cmd) + [cmd[-1]] * int(hz)
        out = []
        for i, u in enumerate(cmd):
            a = w * w * (u - x) - 2 * z * w * v
            v += a / hz
            x += v / hz
            out.append(x - u)
        return float(np.ptp(out[-int(hz):]))

    assert residual(shaped) < 0.2 * residual(plain)


def test_dominant_mode_finds_frequency_and_damping():
    t = np.sort(np.random.default_rng(0).uniform(0, 1.5, 300))
    f, z = 6.0, 0.06
    wd = 2 * math.pi * f * math.sqrt(1 - z * z)
    x = 2.0 * np.exp(-z * 2 * math.pi * f * t) * np.cos(wd * t) + 0.3
    freq, damping, ptp = meas.dominant_mode(t, x)
    assert freq == pytest.approx(f * math.sqrt(1 - z * z), abs=0.3)
    assert damping == pytest.approx(z, abs=0.03)
    assert ptp > 2.0


def test_only_joint1_swings_are_shaped():
    # 2026-11-09: lift / descent / drop barely turn joint1: no ~0.09 s delay
    lift = np.radians([2.0, 10.0, -8.0, 5.0, 0.0])
    swing = np.radians([82.0, 10.0, -8.0, 5.0, 0.0])
    assert not jt.needs_shaping(np.zeros(5), lift)
    assert jt.needs_shaping(np.zeros(5), swing)
    assert jt.needs_shaping(swing, np.zeros(5))  # either direction
