from dataclasses import replace
from math import pi

import numpy as np
import pytest

from qddstop import Brake, Mode
from qddstop.brake import _Infeasible, _power_cap


def step(control, t=0.0, q=1.0, v=0.0, *, powered=True, stamp=None):
    return control.step([q], [v], now=t, sampled_at=t if stamp is None else stamp, powered=powered)


def control(scene, **kwargs):
    b = Brake(scene.robot, replace(scene.limits, **kwargs), dt=scene.dt)
    b.request("lost_policy")
    return b


@pytest.mark.parametrize(
    ("limits", "expected", "why"),
    [
        ({}, 10.0, "effort/hinge"),
        ({"absorption_w": 7.0}, 7.0, "absorption"),
        ({"acceleration": 10.0}, 4.905 + 3.4333, "acceleration/hinge"),
    ],
)
def test_pendulum_hand_calculation(pendulum, limits, expected, why):
    # Gravity is +4.905 Nm at horizontal. Negative velocity means falling.
    d = step(control(pendulum, **limits), q=pi / 2, v=-1.0)
    assert d.mode == Mode.BRAKE
    assert d.limiting == why
    assert d.tau[0] == pytest.approx(expected)
    assert d.acceleration[0] == pytest.approx((expected - 4.905) / 0.34333)
    assert d.kinetic_rate_w == pytest.approx(4.905 - expected)
    assert d.absorption_w == pytest.approx(expected)


def test_power_curve_has_interior_feasible_interval():
    # P(g) = [2-g]+ + [1.5g-1]+. Neither endpoint is feasible.
    assert _power_cap(
        0.0, 3.0, np.array([-2.0, 1.0]), np.array([1.0, -1.5]), 1.6
    ) == pytest.approx(1.2)


def test_power_cap_against_dense_independent_oracle():
    rng = np.random.default_rng(712405)
    feasible = failed = 0
    for n in (1, 2, 7, 14):
        for _ in range(40):
            base = rng.normal(size=n)
            slope = rng.normal(size=n)
            lo, hi = sorted(rng.uniform(0, 3, size=2))
            cap = rng.uniform(0.01, 2) * n
            grid = np.linspace(lo, hi, 2049)
            powers = np.maximum(0, -(base + grid[:, None] * slope)).sum(axis=1)
            samples = grid[powers <= cap]
            try:
                x = _power_cap(lo, hi, base, slope, cap)
            except _Infeasible:
                failed += 1
                assert not len(samples)
            else:
                feasible += 1
                assert lo <= x <= hi
                assert np.maximum(0, -(base + x * slope)).sum() <= cap + 1e-10
                if len(samples):
                    assert x + 1e-10 >= samples[-1]
                if x < hi - 1e-8:
                    assert np.maximum(0, -(base + (x + 1e-8) * slope)).sum() > cap
    assert feasible > 50 and failed > 5


def test_random_bimanual_brake_against_forward_dynamics(arm):
    """An accepted torque must deliver its reported acceleration under ABA."""
    rng = np.random.default_rng(273550)
    b = control(arm)
    accepted = faults = 0
    for _ in range(160):
        q = arm.q + rng.uniform(-0.15, 0.15, arm.robot.n)
        v = rng.uniform(-3.5, 3.5, arm.robot.n)
        d = b.step(q, v, now=0.0, sampled_at=0.0, powered=True)
        if d.mode == Mode.FAULT:
            faults += 1
            assert d.reason == "absorption_budget"
            assert d.tau is None
        else:
            accepted += 1
            a = arm.robot.acceleration(q, v, d.tau)
            np.testing.assert_allclose(a, d.acceleration, atol=1e-9)
            assert np.all(np.abs(a) <= b.acceleration + 1e-9)
            assert np.all(np.abs(d.tau) <= b.effort + 1e-10)
            assert np.sum(np.maximum(0, -d.tau * v)) <= b.absorption_w + 1e-9
            assert np.all((v + a * b.dt) * v >= -1e-9)
            assert np.all(np.abs(v + a * b.dt) <= np.abs(v) + 1e-9)
            assert d.kinetic_rate_w <= -2 * b.min_decay * d.kinetic_j + 1e-9
            # Compare the work identity with a directional derivative of K.
            h = 1e-6

            def energy(joints, velocity):
                m = arm.robot.dynamics(joints, velocity).mass
                return 0.5 * velocity @ m @ velocity

            numerical = (energy(q + h * v, v + h * a) - energy(q - h * v, v - h * a)) / (2 * h)
            assert numerical == pytest.approx(d.kinetic_rate_w, abs=1e-7)
        b = control(arm)
    assert accepted >= 90
    assert faults > 0


def test_idle_and_hold_are_explicitly_latched(pendulum):
    b = Brake(pendulum.robot, pendulum.limits, dt=0.002)
    assert step(b).mode == Mode.IDLE and step(b).tau is None
    b.request("stop")
    for i in range(8):
        assert step(b, t=i * 0.002).mode == Mode.BRAKE
    d = step(b, t=0.016)
    assert d.mode == Mode.HOLD
    assert d.tau[0] == pytest.approx(4.905 * np.sin(1.0))
    b.request("automatically_restarted_policy")
    d = step(b, t=0.018, q=1.005)
    assert d.mode == Mode.HOLD and d.reason == "stop"
    assert d.acceleration[0] < 0
    assert b.hold_position[0] == 1
    with pytest.raises(ValueError, match="still_moving"):
        b.reset([1.0], [0.5], now=0.02, sampled_at=0.02, powered=True)
    assert b.mode == Mode.HOLD
    b.reset([1.0], [0.0], now=0.022, sampled_at=0.022, powered=True)
    assert b.mode == Mode.IDLE and b.hold_position is None


def test_settling_time_is_consecutive(pendulum):
    b = control(pendulum, settle_s=0.004)
    step(b)
    step(b, t=0.002, v=0.4)
    assert step(b, t=0.004).mode == Mode.BRAKE
    assert step(b, t=0.006).mode == Mode.BRAKE
    assert step(b, t=0.008).mode == Mode.HOLD


@pytest.mark.parametrize(
    ("kwargs", "reason"),
    [
        ({"powered": False}, "power_or_drive_unavailable"),
        ({"q": float("nan")}, "invalid_input_or_model"),
        ({"v": float("inf")}, "invalid_input_or_model"),
        ({"t": 0.01, "stamp": 0.0}, "stale_or_future_state"),
        ({"stamp": 0.0001}, "stale_or_future_state"),
        ({"v": -8.1}, "joint_speed"),
        ({"q": -2.81}, "joint_position"),
        ({"q": 2.799, "v": 0.7}, "joint_room"),
        ({"q": -2.8, "v": -0.1}, "joint_room"),
    ],
)
def test_bad_measurements_and_unavailable_authority_remain_latched(pendulum, kwargs, reason):
    b = control(pendulum)
    d = step(b, **kwargs)
    assert d.mode == Mode.FAULT and d.tau is None
    assert d.reason.startswith(reason)
    b.request()
    assert step(b, t=0.02) == d
    b.reset([1.0], [0.0], now=0.025, sampled_at=0.025, powered=True)
    assert b.mode == Mode.IDLE


def test_old_feedback_cannot_clear_fault(pendulum):
    b = control(pendulum)
    assert step(b, t=0.02, powered=False).mode == Mode.FAULT
    with pytest.raises(ValueError, match="reset_requires_new_measurement"):
        b.reset([1.0], [0.0], now=0.021, sampled_at=0.02, powered=True)
    assert b.mode == Mode.FAULT


def test_reset_requires_feedback_after_all_fault_and_reset_attempts(pendulum):
    b = control(pendulum)
    fault = step(b, t=1, powered=False)
    assert step(b, t=2) == fault
    for now, stamp in [(1.1, 1.1), (2.001, 2.0), (2.002, 2.001)]:
        with pytest.raises(ValueError, match="reset_requires_new_measurement"):
            b.reset([1.0], [0.0], now=now, sampled_at=stamp, powered=True)
        assert b.mode == Mode.FAULT
    b.reset([1.0], [0.0], now=2.004, sampled_at=2.003, powered=True)
    assert b.mode == Mode.IDLE


@pytest.mark.parametrize("now, stamp", [(0.9, 0.9), (1.0, 1.0), (1.002, 1.0)])
def test_new_stop_rejects_observations_from_before_reset(pendulum, now, stamp):
    b = control(pendulum)
    assert step(b, t=0.5, powered=False).mode == Mode.FAULT
    b.reset([1.0], [0.0], now=1.0, sampled_at=0.999, powered=True)
    b.request()
    d = step(b, t=now, stamp=stamp)
    assert d.mode == Mode.FAULT and d.tau is None and d.reason == "nonmonotone_time"


def test_idle_time_does_not_count_as_a_missed_brake_tick(pendulum):
    b = control(pendulum)
    b.reset([1.0], [0.0], now=1.0, sampled_at=1.0, powered=True)
    b.request()
    assert step(b, t=100.0).mode == Mode.BRAKE


def test_clock_and_dropped_ticks(pendulum):
    b = control(pendulum)
    step(b)
    assert step(b, t=0.002, stamp=0.0).reason == "nonmonotone_time"
    b = control(pendulum)
    step(b)
    assert step(b, t=0.0031).reason == "missed_tick"


def test_hold_and_power_budget_faults(pendulum):
    assert (
        step(control(pendulum, hold_effort=3.0, settle_s=0.0)).reason == "insufficient_hold_effort"
    )
    assert (
        step(control(pendulum, absorption_w=4.0), q=pi / 2, v=-1.0).reason == "absorption_budget"
    )
    b = control(pendulum, settle_s=0.0)
    assert step(b).mode == Mode.HOLD
    d = step(b, t=0.002, q=1.12)
    assert d.reason == "hold_drift" and d.tau is None


@pytest.mark.parametrize(
    "kw",
    [
        {"acceleration": 0.0},
        {"absorption_w": -1.0},
        {"hold_effort": 11.0},
        {"effort": 12.1},
        {"hold_omega": 300.0},
        {"effort": [10.0, 11.0]},
        {"acceleration": np.nan},
        {"min_decay": 0.0},
    ],
)
def test_invalid_config_is_never_armed(pendulum, kw):
    with pytest.raises(ValueError):
        control(pendulum, **kw)


def test_capture_band_keeps_the_anchor_through_a_disturbance(pendulum):
    b = control(pendulum, capture_speed=0.04, settle_s=0.004)
    for i in range(2):
        assert step(b, t=i * 0.002, v=0.02).mode == Mode.BRAKE
    assert step(b, t=0.004, v=0.02).mode == Mode.CAPTURE
    assert step(b, t=0.006).mode == Mode.CAPTURE
    assert step(b, t=0.008).mode == Mode.CAPTURE
    assert step(b, t=0.010).mode == Mode.HOLD
    assert step(b, t=0.012, q=1.003, v=0.03).mode == Mode.CAPTURE
    assert b.hold_position[0] == 1
    assert step(b, t=0.014, q=1.003).acceleration[0] < 0


def test_never_settling_faults_if_timeout_configured(pendulum):
    b = control(pendulum, max_stop_s=0.02)
    for i in range(10):
        assert step(b, t=i * 0.002, v=0.1).mode == Mode.BRAKE
    d = step(b, t=0.020, v=0.1)
    assert d.reason == "settling_timeout" and d.tau is None


def test_hold_reversal_with_clear_endpoints_can_violate_joint_position(pendulum):
    b = control(pendulum, settle_s=0.0)
    assert step(b, q=2.79).mode == Mode.HOLD
    d = step(b, t=0.002, q=2.7999999, v=0.003)
    assert d.reason == "predicted_joint_position" and d.tau is None
