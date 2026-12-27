import math
from pathlib import Path

import numpy as np
import pytest

from qddstop import Payload, Robot

ROOT = Path(__file__).resolve().parents[1]
BAR = ROOT / "examples/pendulum.urdf"
DUAL = ROOT / "src/qddstop/data/openarm_v2.urdf"


def variant(tmp_path, edits):
    xml = BAR.read_text()
    for before, after in edits:
        assert before in xml
        xml = xml.replace(before, after)
    p = tmp_path / "test.urdf"
    p.write_text(xml)
    return p


def test_known_gravity_payload_and_armature():
    robot = Robot.from_urdf(BAR, armature=0.023, payloads=[Payload("bar", 0.25, (0, 0, -1))])
    d = robot.dynamics([math.pi / 2], [0.5])
    assert d.mass[0, 0] == pytest.approx(0.08333 + 1 * 0.5**2 + 0.25 + 0.023)
    assert d.gravity[0] == pytest.approx(0.75 * 9.81)
    assert robot.point([math.pi / 2], "bar", (0, 0, -1)) == pytest.approx([-1, 0, 0], abs=1e-10)


def test_urdf_damping_applied_once(tmp_path):
    p = variant(
        tmp_path, [("<limit effort", '<dynamics damping="0.6" friction="0.0"/><limit effort')]
    )
    robot = Robot.from_urdf(p)
    d = robot.dynamics([0.0], [2.0])
    assert d.bias[0] == pytest.approx(1.2)
    assert d.drag[0] == pytest.approx(1.2)
    assert robot.acceleration([0.0], [2.0], [1.2])[0] == pytest.approx(0)
    assert Robot.from_urdf(p, viscous=0).dynamics([0.0], [2.0]).bias[0] == 0


def test_continuous_joint_uses_unwrapped_angle(tmp_path):
    p = variant(tmp_path, [('type="revolute"', 'type="continuous"')])
    r = Robot.from_urdf(p)
    assert r.upper[0] == math.inf and r.lower[0] == -math.inf
    assert r.dynamics([8.5 * math.pi], [0.3]).gravity[0] == pytest.approx(4.905)
    assert r.point([-0.5 * math.pi], "bar", (0, 0, -1))[0] == pytest.approx(1)


def test_prismatic_axis_and_nonstandard_gravity(tmp_path):
    p = variant(tmp_path, [('type="revolute"', 'type="prismatic"')])
    r = Robot.from_urdf(p, gravity=(0, -9.0, 0))
    assert r.prismatic == (True,)
    assert r.point([0.3], "bar") == pytest.approx([0, 0.3, 0])
    assert r.dynamics([0.3], [0.4]).gravity[0] == pytest.approx(9.0)


def test_bimanual_lock_maps_mimics():
    with pytest.raises(ValueError, match="mimic"):
        Robot.from_urdf(DUAL)
    locks = {"openarm_left_finger_joint1": 0.1, "openarm_right_finger_joint1": -0.1}
    r = Robot.from_urdf(DUAL, locked=locks)
    assert len(r.names) == 14 and r.names[7] == "openarm_right_joint1"
    assert r.parents[0] == r.parents[7] == -1
    assert r.link_parent("openarm_left_ee_link1") == 6
    with pytest.raises(ValueError, match="inconsistent"):
        Robot.from_urdf(DUAL, locked={**locks, "openarm_left_finger_joint2": 0.2})


@pytest.mark.parametrize(
    "kw",
    [
        {"locked": {"door": 0.0}},
        {"locked": {"hinge": -10.0}},
        {"locked": {"hinge": 0.0}},
        {"payloads": [Payload("wrong", 1.0)]},
        {"payloads": [Payload("base", 1.0)]},
        {"armature": [0.0, 1.0]},
        {"armature": -0.1},
        {"viscous": -0.2},
        {"gravity": [1.0, 2.0]},
    ],
)
def test_incompatible_urdf_setup(kw):
    with pytest.raises(ValueError):
        Robot.from_urdf(BAR, **kw)


def test_unsupported_joint_and_malformed_xml(tmp_path):
    p = variant(tmp_path, [('type="revolute"', 'type="floating"')])
    with pytest.raises(ValueError, match="unsupported"):
        Robot.from_urdf(p)
    p.write_text("<broken")
    with pytest.raises(ValueError, match="invalid URDF XML"):
        Robot.from_urdf(p)


def test_rotor_and_payload_pass_forward_dynamics_cross_check(arm):
    rng = np.random.default_rng(8421)
    for _ in range(70):
        q = rng.uniform(arm.robot.lower, arm.robot.upper)
        v = rng.uniform(-2, 2, size=14)
        tau = rng.uniform(-4, 4, size=14)
        terms = arm.robot.dynamics(q, v)
        a = arm.robot.acceleration(q, v, tau)
        np.testing.assert_allclose(terms.mass @ a + terms.bias, tau, atol=2e-10)
        np.testing.assert_allclose(terms.mass[:7, 7:], 0.0, atol=1e-12)
