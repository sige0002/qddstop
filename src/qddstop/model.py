"""Fixed-base rigid-body dynamics, independent of ROS and hardware drivers."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from numbers import Real
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pinocchio as pin
from numpy.typing import ArrayLike, NDArray

Vector = NDArray[np.float64]


def _number(x: float, label: str, *, allow_zero: bool = False) -> float:
    if (
        isinstance(x, bool)
        or not isinstance(x, Real)
        or not math.isfinite(x)
        or x < 0
        or (x == 0 and not allow_zero)
    ):
        kind = "nonnegative" if allow_zero else "positive"
        raise ValueError(f"{label} must be finite and {kind}")
    return float(x)


def _vector(x: ArrayLike, n: int, label: str, *, scalar: bool = False) -> Vector:
    a = np.asarray(x)
    if a.dtype.kind not in "iuf" or not np.isfinite(a).all():
        raise ValueError(f"{label} must contain finite numbers")
    if scalar and a.ndim == 0:
        return np.full(n, float(a))
    if a.shape != (n,):
        raise ValueError(f"{label} must have shape ({n},)")
    return np.asarray(a, dtype=float)


def _readonly(x: ArrayLike) -> Vector:
    a = np.array(x, dtype=float, copy=True)
    a.flags.writeable = False
    return a


@dataclass(frozen=True)
class Payload:
    """An additional point mass, with its center in the named link frame."""

    link: str
    mass: float
    center: ArrayLike = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Dynamics:
    """Terms of M a + bias = tau. Bias includes gravity and viscous drag."""

    mass: Vector
    bias: Vector
    gravity: Vector
    drag: Vector


def _lock_coordinates(xml: str, locks: Mapping[str, float]) -> dict[str, float]:
    if "<!DOCTYPE" in xml or "<!ENTITY" in xml:
        raise ValueError("supply a plain URDF without external entities")
    try:
        root = ET.fromstring(xml)
    except ET.ParseError as exc:
        raise ValueError(f"invalid URDF XML: {exc}") from exc
    fixed = dict(locks)
    for key, v in fixed.items():
        if (
            not isinstance(key, str)
            or isinstance(v, bool)
            or not isinstance(v, Real)
            or not math.isfinite(v)
        ):
            raise ValueError("locked coordinates require joint names and finite positions")
    mimic: dict[str, ET.Element] = {}
    seen = set()
    for joint in root.findall("joint"):
        kind, name = joint.get("type"), joint.get("name")
        if name is None or name in seen:
            raise ValueError("missing or duplicate URDF joint name")
        seen.add(name)
        if kind not in ("revolute", "continuous", "prismatic", "fixed"):
            raise ValueError(f"unsupported URDF joint {name} of type {kind}")
        child = joint.find("mimic")
        if child is not None:
            mimic[name] = child
    # Mimic joints are not extra actuators. Lock the driving joint explicitly.
    while mimic:
        found = False
        for name, child in list(mimic.items()):
            parent = child.get("joint")
            if parent not in fixed or parent in mimic:
                continue
            value = fixed[parent] * float(child.get("multiplier", "1")) + float(
                child.get("offset", "0")
            )
            if not math.isfinite(value) or (
                name in fixed and not math.isclose(fixed[name], value, abs_tol=1e-12)
            ):
                raise ValueError(f"inconsistent mimic lock for {name}")
            fixed[name] = value
            del mimic[name]
            found = True
        if not found:
            drivers = sorted(str(m.get("joint")) for m in mimic.values())
            raise ValueError(f"lock the drivers of mimic joints at fixed coordinates: {drivers}")
    return fixed


def _configuration(model: pin.Model, q: Vector) -> Vector:
    if model.nq == model.nv:
        return q
    out = np.empty(model.nq)
    for j in range(1, model.njoints):
        joint = model.joints[j]
        x = q[joint.idx_v]
        if joint.nq == 2:
            out[joint.idx_q : joint.idx_q + 2] = [math.cos(x), math.sin(x)]
        else:
            out[joint.idx_q] = x
    return out


def _axis_limits(model: pin.Model) -> tuple[Vector, Vector]:
    lower, upper = np.full(model.nv, -np.inf), np.full(model.nv, np.inf)
    for j in range(1, model.njoints):
        joint = model.joints[j]
        if joint.nv != 1 or joint.nq not in (1, 2):
            raise ValueError("only scalar revolute, continuous and prismatic joints are supported")
        if joint.nq == 1:
            lo = model.lowerPositionLimit[joint.idx_q]
            hi = model.upperPositionLimit[joint.idx_q]
            if not (math.isfinite(lo) and math.isfinite(hi) and lo <= hi):
                raise ValueError(f"invalid position limits for {model.names[j]}")
            lower[joint.idx_v], upper[joint.idx_v] = lo, hi
    return lower, upper


class Robot:
    """Fixed-base model. Use one instance per thread because Pinocchio reuses scratch data."""

    def __init__(self, model: pin.Model):
        if model.nv == 0:
            raise ValueError("the model has no active joints")
        self._model = model
        self._data = model.createData()
        self.names = tuple(model.names)[1:]
        self.n = model.nv
        self.lower, self.upper = map(_readonly, _axis_limits(model))
        self.effort = _readonly(model.effortLimit)
        self.speed = _readonly(model.velocityLimit)
        self.viscous = _readonly(model.damping)
        if not np.isfinite(self.viscous).all() or np.any(self.viscous < 0):
            raise ValueError("viscous coefficients must be finite and nonnegative")
        for k, limits in (("effort", self.effort), ("velocity", self.speed)):
            if not np.all(np.isfinite(limits) & (limits > 0) & (limits < 1e30)):
                raise ValueError(f"every active URDF joint needs a positive finite {k} limit")
        self.prismatic = tuple(
            model.joints[i].shortname().startswith("JointModelP") for i in range(1, model.njoints)
        )
        self.parents = tuple(int(i) - 1 for i in model.parents[1:])
        self.links = tuple(f.name for f in model.frames if f.type == pin.FrameType.BODY)

    @classmethod
    def from_urdf(
        cls,
        path: str | Path,
        *,
        locked: Mapping[str, float] | None = None,
        armature: ArrayLike = 0.0,
        viscous: ArrayLike | None = None,
        payloads: Sequence[Payload] = (),
        gravity: ArrayLike = (0.0, 0.0, -9.81),
    ) -> Robot:
        """Load a trusted expanded URDF, lock named joints and include optional point masses.

        Reflected inertia values use the reduced model's joint order. A continuous
        joint takes one unwrapped angle. Its cosine and sine are handled internally.
        """
        xml = Path(path).read_text(encoding="utf-8")
        locks = _lock_coordinates(xml, {} if locked is None else locked)
        model = pin.buildModelFromXML(xml)
        lo, hi = _axis_limits(model)
        if locks:
            q = np.zeros(model.nv)
            locked_ids = []
            for name, value in locks.items():
                if not model.existJointName(name) or name == "universe":
                    raise ValueError(f"not a movable URDF joint: {name!r}")
                idx = model.getJointId(name)
                i = model.joints[idx].idx_v
                if not lo[i] <= value <= hi[i]:
                    raise ValueError(f"{name} locked outside joint limits")
                q[i] = value
                locked_ids.append(idx)
            model = pin.buildReducedModel(model, sorted(locked_ids), _configuration(model, q))
        inertia = _vector(armature, model.nv, "armature", scalar=True)
        if np.any(inertia < 0):
            raise ValueError("reflected joint inertia must be nonnegative")
        model.armature = inertia
        if viscous is not None:
            model.damping = _vector(viscous, model.nv, "viscous", scalar=True)
        model.gravity.linear = _vector(gravity, 3, "gravity")
        for payload in payloads:
            idx = model.getFrameId(payload.link, pin.FrameType.BODY)
            if idx >= model.nframes:
                raise ValueError(f"unknown payload link {payload.link!r}")
            f = model.frames[idx]
            if f.parentJoint == 0:
                raise ValueError("payload must attach to a movable link")
            mass = pin.Inertia(
                _number(payload.mass, "payload mass"),
                _vector(payload.center, 3, "payload center"),
                np.zeros((3, 3)),
            )
            model.appendBodyToJoint(f.parentJoint, mass, f.placement)
        return cls(model)

    def _q(self, q: ArrayLike) -> Vector:
        return _configuration(self._model, _vector(q, self.n, "q"))

    def dynamics(self, q: ArrayLike, v: ArrayLike) -> Dynamics:
        """Inertia, full bias, gravitational and viscous terms."""
        x, w = self._q(q), _vector(v, self.n, "v")
        model, data = self._model, self._data
        upper = np.triu(pin.crba(model, data, x))
        m = upper + np.triu(upper, 1).T
        bias = np.asarray(pin.nonLinearEffects(model, data, x, w)).reshape(self.n).copy()
        g = np.asarray(pin.computeGeneralizedGravity(model, data, x)).reshape(self.n).copy()
        if not all(np.isfinite(term).all() for term in (m, bias, g)):
            raise ValueError("nonfinite dynamics")
        try:
            np.linalg.cholesky(m)
        except np.linalg.LinAlgError as exc:
            raise ValueError("mass matrix must be positive definite, check URDF inertias") from exc
        drag = self.viscous * w
        return Dynamics(m, bias + drag, g, drag)

    def acceleration(self, q: ArrayLike, v: ArrayLike, tau: ArrayLike) -> Vector:
        """Forward dynamics using the articulated body algorithm."""
        return self._aba(
            _vector(q, self.n, "q"), _vector(v, self.n, "v"), _vector(tau, self.n, "tau")
        )

    def _aba(self, q: Vector, v: Vector, tau: Vector) -> Vector:
        x = _configuration(self._model, q)
        return (
            np.asarray(pin.aba(self._model, self._data, x, v, tau - self.viscous * v))
            .reshape(self.n)
            .copy()
        )

    def point(self, q: ArrayLike, link: str, offset: ArrayLike = (0.0, 0.0, 0.0)) -> Vector:
        """World coordinates of a point fixed to a URDF link."""
        idx = self._model.getFrameId(link, pin.FrameType.BODY)
        if idx >= self._model.nframes:
            raise ValueError(f"unknown link {link!r}")
        pin.forwardKinematics(self._model, self._data, self._q(q))
        frame = pin.updateFramePlacement(self._model, self._data, idx)
        return frame.act(_vector(offset, 3, "offset"))

    def joint_origins(self, q: ArrayLike) -> Vector:
        """World coordinates of joint centers for diagnostics."""
        pin.forwardKinematics(self._model, self._data, self._q(q))
        return np.stack([self._data.oMi[i].translation.copy() for i in range(1, self.n + 1)])

    def link_parent(self, link: str) -> int:
        """Return the upstream active joint index, or -1 for a fixed base link."""
        idx = self._model.getFrameId(link, pin.FrameType.BODY)
        if idx >= self._model.nframes:
            raise ValueError(f"unknown link {link!r}")
        return int(self._model.frames[idx].parentJoint) - 1
