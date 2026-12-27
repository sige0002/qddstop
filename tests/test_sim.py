from dataclasses import replace

import numpy as np
import pytest

from qddstop import Probe, simulate, sweep


def test_analytic_gravity_free_rotor(pendulum):
    # Zero gravity, constant inertia. The acceleration cap binds for exactly 20 ticks.
    from pathlib import Path

    from qddstop import Robot

    bar = Path(__file__).resolve().parents[1] / "examples" / "pendulum.urdf"
    r = Robot.from_urdf(bar, gravity=(0, 0, 0))
    limits = replace(pendulum.limits, acceleration=10.0)
    t = simulate(r, limits, [0.3], [0.4], dt=0.002, duration=0.1, delay=0.01)
    assert t.fault is None
    assert t.settled_s == pytest.approx(0.05)
    assert t.hold_s == pytest.approx(0.066)
    assert t.q[-1, 0] == pytest.approx(0.3 + 0.4 * 0.01 + 0.4**2 / (2 * 10.0))
    assert t.summary()["absorbed_j"] == pytest.approx(0.5 * 0.33333 * 0.4**2)


def test_unpowered_frictionless_pendulum_conserves_mechanical_energy(pendulum):
    tr = replace(pendulum, delay=0.0, duration=0.25).run("off")
    total = tr.kinetic_j + 4.905 * (1 - np.cos(tr.q[:, 0]))
    np.testing.assert_allclose(total, total[0], rtol=1e-9)
    assert np.all(tr.tau == 0.0)
    assert tr.hold_s is None and tr.fault is None


def test_brake_delay_and_baselines(arm):
    t = arm.run()
    fixed = arm.run("fixed")
    off = arm.run("off")
    assert t.fault is None
    assert t.settled_s == pytest.approx(0.078)
    assert t.hold_s == pytest.approx(0.094)
    assert fixed.settled_s == pytest.approx(0.468)
    assert off.fault == "plant_joint_speed" and off.time[-1] == pytest.approx(0.198)
    assert t.summary()["probes"]["Left tip"]["peak_displacement_m"] == pytest.approx(
        0.05329, abs=1e-5
    )
    assert fixed.summary()["probes"]["Left tip"]["peak_displacement_m"] == pytest.approx(
        0.11550, abs=1e-5
    )
    assert t.summary()["peak_active_absorption_w"] == pytest.approx(50)
    assert fixed.summary()["peak_active_absorption_w"] < 50
    assert replace(arm, fixed_gain=12.0).run("fixed").summary()["peak_active_absorption_w"] > 50
    # The baselines receive exactly the same pre-brake state and effort.
    k = round(arm.delay / arm.dt)
    for alt in (fixed, off):
        np.testing.assert_array_equal(t.q[: k + 1], alt.q[: k + 1])
        np.testing.assert_array_equal(t.tau[:k], alt.tau[:k])
    assert np.all(off.tau[k:] == 0)
    assert t.summary()["absorbed_j"] > t.kinetic_j[0]
    assert np.max(np.abs(t.v[-1])) < 1e-6


def test_halving_rk4_step_has_small_effect(arm):
    coarse = arm.run()
    fine = replace(arm, substeps=2).run()
    np.testing.assert_allclose(coarse.q, fine.q, atol=1e-8)
    np.testing.assert_allclose(coarse.v, fine.v, atol=1e-7)
    assert coarse.hold_s == fine.hold_s


def test_delay_cost_and_nonviable_trial(arm):
    rows = sweep(arm, [0.0, 0.04], [1.0, 1.75])
    assert rows[0]["max_probe_displacement_m"] < rows[1]["max_probe_displacement_m"]
    assert rows[2]["fault"] == "absorption_budget" and not rows[2]["held"]
    assert rows[2]["settled_s"] is None and rows[2]["hold_s"] is None


def test_first_tick_failure_returns_state_without_effort(arm):
    tr = arm.run(speed_scale=2.0, delay=0.0)
    assert tr.fault == "absorption_budget" and tr.tau.shape == (0, 14)
    assert tr.q.shape == (1, 14)
    assert tr.summary()["limiting_ticks"] == {}


def test_mismatched_plant_is_explicit(arm, pendulum):
    with pytest.raises(ValueError, match="order"):
        arm.run(plant=pendulum.robot)


def test_matching_names_with_different_units_are_rejected(pendulum, tmp_path):
    from pathlib import Path

    from qddstop import Robot

    model = Path(__file__).resolve().parents[1] / "examples" / "pendulum.urdf"
    alternate = tmp_path / "translation.urdf"
    alternate.write_text(model.read_text().replace('type="revolute"', 'type="prismatic"'))
    with pytest.raises(ValueError, match="units"):
        pendulum.run(plant=Robot.from_urdf(alternate))


def test_held_command_can_exceed_limits_before_a_successful_brake(pendulum):
    trace = replace(pendulum, delay=pendulum.dt, previous_tau=[-11.0]).run()
    stats = trace.summary()
    assert trace.hold_s is not None
    assert stats["peak_delay_effort_fraction"] == pytest.approx(1.1)
    assert stats["peak_delay_interval_accel_fraction"] > 1.8
    assert stats["exceeded"] == ["delay_effort", "delay_interval_acceleration"]


def test_delay_absorption_detects_work_when_initial_power_is_zero(pendulum):
    trace = replace(
        pendulum,
        v=np.zeros(1),
        delay=pendulum.dt,
        previous_tau=[2.0],
        limits=replace(pendulum.limits, absorption_w=0.01),
    ).run()
    stats = trace.summary()
    assert trace.power[0] == 0.0
    assert stats["peak_delay_absorption_w"] == pytest.approx(0.016507, abs=1e-6)
    assert stats["exceeded"] == ["delay_absorption"]


@pytest.mark.parametrize(
    "kw",
    [
        {"substeps": 0},
        {"delay": 0.001},
        {"delay": 1.0},
        {"duration": 0.001},
        {"method": "unknown"},
        {"probes": (Probe("x", "bar"), Probe("x", "bar"))},
        {"previous_tau": [15.0]},
    ],
)
def test_bad_replays_rejected(pendulum, kw):
    kwargs = {"delay": 0.02, "duration": 0.1}
    kwargs.update(kw)
    with pytest.raises(ValueError):
        simulate(pendulum.robot, pendulum.limits, pendulum.q, pendulum.v, dt=0.002, **kwargs)


def test_payload_mismatch_can_creep_without_capture(arm, tmp_path):
    import json

    from qddstop import load_scene
    from qddstop.scene import copy_example

    path = copy_example(tmp_path)
    raw = json.loads(path.read_text())
    raw["payloads"][0]["mass"] = 0.60
    path.write_text(json.dumps(raw))
    plant = load_scene(path).robot
    with_capture = arm.run(plant=plant)
    weak = replace(arm, limits=replace(arm.limits, capture_speed=None))
    without_capture = weak.run(plant=plant)
    assert with_capture.hold_s == pytest.approx(0.318)
    assert without_capture.fault == "settling_timeout"


def test_command_feasibility_does_not_hide_acceleration_overrun(arm):
    tr = arm.run(speed_scale=1.75, delay=0.04)
    assert tr.hold_s is not None
    assert tr.summary()["exceeded"] == ["interval_acceleration"]
