"""Model-based active braking and a latched gravity-supported hold."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

import numpy as np
from numpy.typing import ArrayLike

from .model import Dynamics, Robot, Vector, _number, _readonly, _vector


class Mode(str, Enum):
    IDLE = "idle"
    BRAKE = "brake"
    CAPTURE = "capture"
    HOLD = "hold"
    FAULT = "fault"


@dataclass(frozen=True)
class Limits:
    """Effort, acceleration, speed tolerance and hold error may be per-axis vectors.

    Use SI units. The power budget is gross absorbed mechanical power in watts
    at command instants. Holding effort is an independent sustained limit.
    """

    effort: ArrayLike
    hold_effort: ArrayLike
    acceleration: ArrayLike
    absorption_w: float
    speed_tolerance: ArrayLike = 0.01
    settle_s: float = 0.016
    hold_omega: float = 30.0
    hold_error: ArrayLike = 0.05
    min_decay: float = 1.0
    capture_speed: ArrayLike | None = None
    max_stop_s: float | None = None


@dataclass(frozen=True)
class Decision:
    """A fault or idle state never supplies a torque. Do not replace None with zeros."""

    mode: Mode
    reason: str
    tau: Vector | None = None
    acceleration: Vector | None = None
    kinetic_j: float | None = None
    kinetic_rate_w: float | None = None
    absorption_w: float | None = None
    gain: float | None = None
    limiting: str | None = None


class _Infeasible(Exception):
    pass


def _absorption(x: Vector) -> float:
    return float(np.maximum(0.0, -x).sum())


def _power_cap(lo: float, hi: float, base: Vector, slope: Vector, cap: float) -> float:
    """Largest gain with sum(max(0, -(base + gain*slope))) <= cap.

    Coupled inertia means some joints can motor while others absorb energy.
    Total absorption is convex, piecewise affine and need not be monotone.
    """
    if _absorption(base + hi * slope) <= cap:
        return hi
    nz = slope != 0
    with np.errstate(over="ignore"):
        corners = -base[nz] / slope[nz]
    interior = np.sort(corners[(corners > lo) & (corners < hi)])
    right, p_right = hi, _absorption(base + hi * slope)
    for point in np.append(interior[::-1], lo):
        left = float(point)
        p_left = _absorption(base + left * slope)
        if p_left <= cap:
            return left + (right - left) * ((cap - p_left) / (p_right - p_left))
        right, p_right = left, p_left
    raise _Infeasible("absorption_budget")


def _project(
    v: Vector,
    room: Vector,
    terms: Dynamics,
    effort: Vector,
    acceleration: Vector,
    cap: float,
    dt: float,
    min_decay: float,
    names: tuple[str, ...],
) -> tuple[float, str]:
    """Intersect scalar intervals under the acceleration law a = -gain*v."""
    momentum = terms.mass @ v
    speed = np.abs(v)
    moving = speed > 0
    gain = 1 / dt
    limiting = "one_tick"
    minimum = 0.0
    violation = "effort"
    if moving.any():
        twice_energy = float(v @ momentum)
        if not twice_energy > 0:
            raise _Infeasible("invalid_kinetic_energy")
        # Kdot = v.T (tau - g - drag). Require Kdot <= -2*min_decay*K.
        minimum = max(
            0.0, min_decay + float(v @ (terms.bias - terms.gravity - terms.drag)) / twice_energy
        )
        violation = "kinetic_decay"
        if np.any(moving & (room <= 0)):
            raise _Infeasible("joint_room")
        with np.errstate(over="ignore"):
            # Frozen constant deceleration would consume abs(v)/(2*gain).
            need = float(np.max(speed[moving] / (2 * room[moving])))
            caps = np.divide(acceleration, speed, out=np.full_like(v, np.inf), where=moving)
        if need > minimum:
            minimum, violation = need, "joint_room"
        i = int(caps.argmin())
        if caps[i] < gain:
            gain, limiting = float(caps[i]), "acceleration/" + names[i]
    # Intersect -effort <= bias - gain*momentum <= effort.
    zero = momentum == 0
    if np.any(zero & (np.abs(terms.bias) > effort)):
        raise _Infeasible("effort")
    idx = np.nonzero(~zero)[0]
    if len(idx):
        with np.errstate(over="ignore"):
            s = momentum[idx]
            left = (terms.bias[idx] - effort[idx]) / s
            right = (terms.bias[idx] + effort[idx]) / s
        lower = np.minimum(left, right)
        upper = np.maximum(left, right)
        if lower.max() > minimum:
            minimum, violation = float(lower.max()), "effort"
        k = int(upper.argmin())
        if upper[k] < gain:
            gain, limiting = float(upper[k]), "effort/" + names[idx[k]]
    if gain < minimum:
        if gain <= 0:
            raise _Infeasible("effort")
        raise _Infeasible(violation)
    limited = _power_cap(minimum, gain, terms.bias * v, -momentum * v, cap)
    if limited < gain:
        gain, limiting = limited, "absorption"
    if (not math.isfinite(gain) or gain <= 0 or gain < minimum - 1e-12) and moving.any():
        raise _Infeasible("no_braking_authority")
    return gain, limiting


class Brake:
    """One stop latch. A powered brake and hold require repeated fresh measurements.

    Call request() once or repeatedly to latch. Then call step() at nominal dt.
    reset() requires a fresh stationary state and externally coordinated handoff.
    This class does not manage drives, power or any persistent hardware state.
    """

    def __init__(
        self,
        robot: Robot,
        limits: Limits,
        *,
        dt: float,
        max_age: float | None = None,
        max_period: float | None = None,
    ):
        self.robot = robot
        self.dt = _number(dt, "dt")
        self.max_age = _number(2 * dt if max_age is None else max_age, "max_age", allow_zero=True)
        self.max_period = _number(1.5 * dt if max_period is None else max_period, "max_period")
        if self.max_period < dt:
            raise ValueError("max_period must be at least dt")
        self.absorption_w = _number(limits.absorption_w, "absorption_w", allow_zero=True)
        self.settle_s = _number(limits.settle_s, "settle_s", allow_zero=True)
        self.hold_omega = _number(limits.hold_omega, "hold_omega")
        self.min_decay = _number(limits.min_decay, "min_decay")
        self.max_stop_s = (
            None if limits.max_stop_s is None else _number(limits.max_stop_s, "max_stop_s")
        )
        if self.max_stop_s is not None and self.max_stop_s < self.settle_s:
            raise ValueError("max_stop_s must cover settle_s")
        if self.hold_omega * self.max_period > 0.5:
            raise ValueError("hold_omega times max_period must be <= 0.5")
        if self.min_decay * dt > 1:
            raise ValueError("min_decay times dt must be <= 1")

        def positive(value: ArrayLike, name: str) -> Vector:
            out = _vector(value, robot.n, name, scalar=True)
            if np.any(out <= 0):
                raise ValueError(f"{name} must be positive")
            return _readonly(out)

        self.effort = positive(limits.effort, "effort")
        self.hold_effort = positive(limits.hold_effort, "hold_effort")
        self.acceleration = positive(limits.acceleration, "acceleration")
        self.tolerance = positive(limits.speed_tolerance, "speed_tolerance")
        self.hold_error = positive(limits.hold_error, "hold_error")
        self.capture = (
            self.tolerance
            if limits.capture_speed is None
            else positive(limits.capture_speed, "capture_speed")
        )
        if np.any(self.capture < self.tolerance) or np.any(self.capture >= robot.speed):
            raise ValueError("require speed_tolerance <= capture_speed < URDF velocity")
        if np.any(self.hold_effort > self.effort) or np.any(self.effort > robot.effort):
            raise ValueError("require hold_effort <= effort <= URDF effort")
        self._observed_time = -math.inf
        self._reset_time = -math.inf
        self._clear()

    def _clear(self) -> None:
        self._mode = Mode.IDLE
        self._reason = ""
        self._anchor: Vector | None = None
        self._last: float | None = None
        self._stamp: float | None = None
        self._slow_since: float | None = None
        self._capture_since: float | None = None
        self._moving_since: float | None = None

    def _observe(self, now: float) -> float:
        """Keep clock history across faults, resets and subsequent requests."""
        prior = self._observed_time
        try:
            t = _number(now, "now", allow_zero=True)
        except (ValueError, TypeError, OverflowError):
            # Active ticks still validate this timestamp in _measurement.
            return prior
        self._observed_time = max(prior, t)
        return prior

    @property
    def mode(self) -> Mode:
        return self._mode

    @property
    def hold_position(self) -> Vector | None:
        return None if self._anchor is None else self._anchor.copy()

    def request(self, reason: str = "stop_requested") -> None:
        """Latch a stop. Repeated requests cannot change the reason or move the anchor."""
        if self._mode is Mode.IDLE:
            self._mode = Mode.BRAKE
            self._reason = reason

    def _measurement(
        self, q: ArrayLike, v: ArrayLike, now: float, sampled_at: float, powered: bool
    ) -> tuple[Vector, Vector]:
        if powered is not True:
            raise _Infeasible("power_or_drive_unavailable")
        t = _number(now, "now", allow_zero=True)
        stamp = _number(sampled_at, "sampled_at", allow_zero=True)
        if stamp > t or t - stamp > self.max_age + 1e-12:
            raise _Infeasible("stale_or_future_state")
        x, w = _vector(q, self.robot.n, "q"), _vector(v, self.robot.n, "v")
        if np.any(x < self.robot.lower) or np.any(x > self.robot.upper):
            raise _Infeasible("joint_position")
        if np.any(np.abs(w) > self.robot.speed):
            raise _Infeasible("joint_speed")
        return x, w

    def reset(
        self, q: ArrayLike, v: ArrayLike, *, now: float, sampled_at: float, powered: bool
    ) -> None:
        """Return to idle. Arrange another means of support before ending active hold."""
        prior = self._observe(now)
        try:
            x, w = self._measurement(q, v, now, sampled_at, powered)
            if now <= prior or sampled_at <= prior:
                raise _Infeasible("reset_requires_new_measurement")
            if np.any(np.abs(w) > self.tolerance):
                raise _Infeasible("still_moving")
            if np.any(np.abs(self.robot.dynamics(x, w).gravity) > self.hold_effort):
                raise _Infeasible("insufficient_hold_effort")
        except _Infeasible as exc:
            raise ValueError(str(exc)) from exc
        self._reset_time = float(now)
        self._clear()

    def step(
        self, q: ArrayLike, v: ArrayLike, *, now: float, sampled_at: float, powered: bool
    ) -> Decision:
        """Compute one torque proposal. The first fault persists until a valid reset."""
        prior = self._observe(now)
        if self._mode in (Mode.IDLE, Mode.FAULT):
            return Decision(self._mode, self._reason)
        try:
            x, w = self._measurement(q, v, now, sampled_at, powered)
            if now < prior or sampled_at <= self._reset_time:
                raise _Infeasible("nonmonotone_time")
            if self._last is not None and self._stamp is not None:
                if now <= self._last or sampled_at <= self._stamp:
                    raise _Infeasible("nonmonotone_time")
                if now - self._last > self.max_period + 1e-12:
                    raise _Infeasible("missed_tick")
            self._last, self._stamp = now, sampled_at
            with np.errstate(over="raise", divide="raise", invalid="raise"):
                return self._tick(x, w, now)
        except _Infeasible as exc:
            self._reason = str(exc)
        except (
            TypeError,
            ValueError,
            ArithmeticError,
            RuntimeError,
            np.linalg.LinAlgError,
        ) as exc:
            self._reason = f"invalid_input_or_model: {exc}"
        self._mode = Mode.FAULT
        return Decision(self._mode, self._reason)

    def _tick(self, q: Vector, v: Vector, now: float) -> Decision:
        terms = self.robot.dynamics(q, v)
        kinetic = float(v @ (terms.mass @ v)) * 0.5
        # A small gravity error can leave a velocity-only controller creeping.
        # Switch to a fixed position target inside a wider capture band, but
        # report HOLD only after the tighter band is sustained by feedback.
        if self._moving_since is None:
            self._moving_since = now
        if np.all(np.abs(v) <= self.tolerance):
            if self._slow_since is None:
                self._slow_since = now
        else:
            self._slow_since = None
        if self._anchor is None:
            if np.all(np.abs(v) <= self.capture):
                if self._capture_since is None:
                    self._capture_since = now
                if now - self._capture_since >= self.settle_s - 1e-12:
                    self._anchor = q.copy()
            else:
                self._capture_since = None
        if self._anchor is not None:
            if self._slow_since is not None and now - self._slow_since >= self.settle_s - 1e-12:
                self._mode = Mode.HOLD
                self._moving_since = None
            else:
                self._mode = Mode.CAPTURE
        if (
            self.max_stop_s is not None
            and self._moving_since is not None
            and now - self._moving_since >= self.max_stop_s - 1e-12
        ):
            raise _Infeasible("settling_timeout")
        if self._mode is Mode.BRAKE:
            room = np.where(v > 0, self.robot.upper - q, q - self.robot.lower)
            gain, limiting = _project(
                v,
                room,
                terms,
                self.effort,
                self.acceleration,
                self.absorption_w,
                self.dt,
                self.min_decay,
                self.robot.names,
            )
            a = -gain * v
            effort = self.effort
        else:
            if self._anchor is None:
                raise _Infeasible("missing_hold_anchor")
            error = self._anchor - q
            if np.any(np.abs(error) > self.hold_error):
                raise _Infeasible("hold_drift")
            if np.any(np.abs(terms.gravity) > self.hold_effort):
                raise _Infeasible("insufficient_hold_effort")
            a = self.hold_omega**2 * error - 2 * self.hold_omega * v
            effort = self.hold_effort
            gain, limiting = None, None

        tau = terms.bias + terms.mass @ a
        absorbed = _absorption(tau * v)
        rate = float(v @ (tau - terms.gravity - terms.drag))
        # Re-evaluate at the selected torque. Never clip an infeasible result.
        if not np.isfinite(tau).all() or not np.isfinite(a).all():
            raise _Infeasible("nonfinite_command")
        if np.any(np.abs(tau) > effort * (1 + 1e-12)):
            raise _Infeasible("effort")
        if np.any(np.abs(a) > self.acceleration * (1 + 1e-12)):
            raise _Infeasible("acceleration")
        if absorbed > self.absorption_w + 1e-10:
            raise _Infeasible("absorption_budget")
        if self._mode is Mode.BRAKE and rate > -2 * self.min_decay * kinetic + 1e-10:
            raise _Infeasible("kinetic_decay")
        v_next = v + self.dt * a
        if np.any(np.abs(v_next) > self.robot.speed):
            raise _Infeasible("predicted_joint_speed")
        after = q + self.dt * (v + 0.5 * self.dt * a)
        if np.any(after < self.robot.lower) or np.any(after > self.robot.upper):
            raise _Infeasible("predicted_joint_position")
        # During hold a velocity reversal can exceed a joint limit between samples.
        turns = v * v_next < 0
        if turns.any():
            extreme = q[turns] - v[turns] ** 2 / (2 * a[turns])
            if np.any(extreme < self.robot.lower[turns]) or np.any(
                extreme > self.robot.upper[turns]
            ):
                raise _Infeasible("predicted_joint_position")
        return Decision(self._mode, self._reason, tau, a, kinetic, rate, absorbed, gain, limiting)
