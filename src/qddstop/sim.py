"""Deterministic zero-order-hold replay with independent forward dynamics."""

from __future__ import annotations

import csv
from collections import Counter
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import ArrayLike

from .brake import Brake, Limits, Mode
from .model import Robot, Vector, _number, _vector


@dataclass(frozen=True)
class Probe:
    """Point to observe in world coordinates, with offset in the URDF link frame."""

    name: str
    link: str
    offset: ArrayLike = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Trace:
    """States at every tick and applied commands on each following interval.

    There is one more state than command. The last state has no applied torque.
    A plant limit fault between ticks ends the last interval early. In that
    case fault_substep gives the one-based subdivision within that interval.
    """

    method: str
    names: tuple[str, ...]
    dt: float
    delay: float
    time: Vector
    q: Vector
    v: Vector
    kinetic_j: Vector
    tau: Vector
    mode: tuple[str, ...]
    limiting: tuple[str, ...]
    paths: dict[str, Vector]
    fault: str | None
    tolerance: Vector
    settle_s: float
    effort: Vector
    hold_effort: Vector
    absorption_w: float
    acceleration: Vector
    substeps: int = 1
    fault_substep: int | None = None

    @property
    def power(self) -> Vector:
        """Gross mechanical absorption at the start of each interval, in W."""
        return np.maximum(-self.tau * self.v[:-1], 0).sum(axis=1)

    @property
    def hold_s(self) -> float | None:
        if not self.mode or self.mode[-1] != "hold" or self.fault or self.settled_s is None:
            return None
        i = len(self.mode) - 1
        while i and self.mode[i - 1] == "hold":
            i -= 1
        return i * self.dt

    @property
    def settled_s(self) -> float | None:
        """Time when speed last entered tolerance and stayed until the horizon."""
        if self.fault is not None:
            return None
        outside = np.nonzero((np.abs(self.v) > self.tolerance).any(axis=1))[0]
        idx = int(outside[-1]) + 1 if len(outside) else 0
        if idx >= len(self.time) or self.time[-1] - self.time[idx] < self.settle_s - 1e-12:
            return None
        return float(self.time[idx])

    def summary(self) -> dict:
        """All distances consider the delay. Include failed trials explicitly."""
        active = np.asarray([m != "delay" for m in self.mode], dtype=bool)
        on_hold = np.asarray([m in ("capture", "hold") for m in self.mode], dtype=bool)
        limits = np.where(on_hold[:, None], self.hold_effort, self.effort)
        ratios = np.abs(self.tau) / limits
        intervals = np.full(len(self.tau), self.dt, dtype=float)
        if self.fault_substep is not None:
            intervals[-1] = self.dt * self.fault_substep / self.substeps
        avg_accel = np.abs(np.diff(self.v, axis=0)) / intervals[:, None]
        # Compare the actual simulated change in motion against configured
        # budgets, independently of controller acceptance. This catches model
        # mismatch and drift between command instants.
        work = np.maximum(-self.tau * np.diff(self.q, axis=0), 0.0).sum(axis=1)
        interval_power = work / intervals
        peak_interval_w = float(interval_power[active].max(initial=0.0))
        peak_sample_w = float(self.power[active].max(initial=0.0))
        peak_accel = float((avg_accel[active] / self.acceleration).max(initial=0.0))
        peak_effort = float(ratios[active].max(initial=0.0))
        # The held command can already breach a budget before the brake
        # receives control. Report this separately from an active overrun.
        delay_power = max(
            float(self.power[~active].max(initial=0.0)),
            float(interval_power[~active].max(initial=0.0)),
        )
        delay_accel = float((avg_accel[~active] / self.acceleration).max(initial=0.0))
        delay_effort = float(ratios[~active].max(initial=0.0))
        exceeded = []
        if peak_effort > 1 + 1e-9:
            exceeded.append("effort")
        if peak_accel > 1 + 1e-9:
            exceeded.append("interval_acceleration")
        if max(peak_sample_w, peak_interval_w) > self.absorption_w + 1e-9:
            exceeded.append("absorption")
        if delay_effort > 1 + 1e-9:
            exceeded.append("delay_effort")
        if delay_accel > 1 + 1e-9:
            exceeded.append("delay_interval_acceleration")
        if delay_power > self.absorption_w + 1e-9:
            exceeded.append("delay_absorption")
        kinetic = self.kinetic_j
        return {
            "method": self.method,
            "fault": self.fault,
            "end_s": float(self.time[-1]),
            "substeps": self.substeps,
            "fault_substep": self.fault_substep,
            "settled_s": self.settled_s,
            "hold_s": self.hold_s,
            "initial_kinetic_j": float(kinetic[0]),
            "final_kinetic_j": float(kinetic[-1]),
            "peak_kinetic_j": float(kinetic.max()),
            "peak_absorption_w": float(self.power.max(initial=0.0)),
            "peak_active_absorption_w": peak_sample_w,
            "peak_interval_absorption_w": peak_interval_w,
            "peak_delay_absorption_w": delay_power,
            "peak_delay_effort_fraction": delay_effort,
            "peak_delay_interval_accel_fraction": delay_accel,
            "exceeded": exceeded,
            "absorption_budget_w": self.absorption_w,
            "absorbed_j": float(work.sum()),
            "peak_active_effort_fraction": peak_effort,
            "peak_active_interval_accel_fraction": peak_accel,
            "peak_effort": np.abs(self.tau).max(axis=0, initial=0.0).tolist(),
            "max_excursion": np.abs(self.q - self.q[0]).max(axis=0).tolist(),
            "final_q": self.q[-1].tolist(),
            "limiting_ticks": dict(Counter(x for x in self.limiting if x)),
            "probes": {
                name: {
                    "peak_displacement_m": float(np.linalg.norm(p - p[0], axis=1).max()),
                    "drop_m": float(np.max(p[0, 2] - p[:, 2])),
                    "travel_m": float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()),
                }
                for name, p in self.paths.items()
            },
        }

    def write_csv(self, path: str | Path) -> None:
        """Write states and interval commands. Final command fields are empty."""
        with Path(path).open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            header = ["time", "mode", "limiting", "kinetic_j", "absorption_w"]
            header.extend(f"{k}.{n}" for k in ("q", "v", "tau") for n in self.names)
            header.extend(f"{n}.{axis}" for n in self.paths for axis in "xyz")
            writer.writerow(header)
            power = self.power
            for i, t in enumerate(self.time):
                if i < len(self.tau):
                    mode, limiting, p, tau = self.mode[i], self.limiting[i], power[i], self.tau[i]
                else:
                    mode, limiting, p, tau = (
                        ("fault" if self.fault else "end"),
                        self.fault or "",
                        "",
                        [""] * len(self.names),
                    )
                writer.writerow(
                    [
                        t,
                        mode,
                        limiting,
                        self.kinetic_j[i],
                        p,
                        *self.q[i],
                        *self.v[i],
                        *tau,
                        *(x for path in self.paths.values() for x in path[i]),
                    ]
                )


def _ticks(seconds: float, dt: float, name: str) -> int:
    count = _number(seconds, name, allow_zero=True) / dt
    if not np.isfinite(count) or count > 100_000 or abs(count - round(count)) > 1e-8:
        raise ValueError(f"{name} must be a multiple of dt, at most 100000 ticks")
    return round(count)


def _integrate(robot: Robot, q: Vector, v: Vector, tau: Vector, h: float) -> tuple[Vector, Vector]:
    """Fourth-order Runge–Kutta with effort held fixed over the whole interval."""
    a1 = robot._aba(q, v, tau)
    v2 = v + 0.5 * h * a1
    a2 = robot._aba(q + 0.5 * h * v, v2, tau)
    v3 = v + 0.5 * h * a2
    a3 = robot._aba(q + 0.5 * h * v2, v3, tau)
    v4 = v + h * a3
    a4 = robot._aba(q + h * v3, v4, tau)
    return q + (h / 6) * (v + 2 * v2 + 2 * v3 + v4), v + (h / 6) * (a1 + 2 * a2 + 2 * a3 + a4)


def _plant_fault(plant: Robot, q: Vector, v: Vector) -> str | None:
    if not np.isfinite(q).all() or not np.isfinite(v).all():
        raise ValueError("nonfinite simulated state, check inertias and integration step")
    if np.any(q < plant.lower) or np.any(q > plant.upper):
        return "plant_joint_position"
    if np.any(np.abs(v) > plant.speed):
        return "plant_joint_speed"
    return None


def simulate(
    robot: Robot,
    limits: Limits,
    q: ArrayLike,
    v: ArrayLike,
    *,
    dt: float,
    duration: float,
    delay: float = 0.0,
    previous_tau: ArrayLike | None = None,
    probes: Sequence[Probe] = (),
    method: str = "brake",
    fixed_gain: float = 6.0,
    plant: Robot | None = None,
    substeps: int = 1,
) -> Trace:
    """Replay one stop request with a constant previous command during reaction delay.

    Methods are 'brake', 'fixed' (effort-limited inverse dynamics with constant
    damping gain) and 'off' (zero torque). The controller sees exact current
    state each tick once reaction delay expires. Optionally supply a different
    plant with the same joint order to test modeling error.
    """
    if method not in ("brake", "fixed", "off"):
        raise ValueError("method must be brake, fixed or off")
    plant = robot if plant is None else plant
    if robot.names != plant.names:
        raise ValueError("the controller and plant must share joint order")
    if robot.prismatic != plant.prismatic:
        raise ValueError("the controller and plant must share joint units")
    if len(set(p.name for p in probes)) != len(probes):
        raise ValueError("probe names must be unique")
    if not isinstance(substeps, int) or isinstance(substeps, bool) or not 1 <= substeps <= 64:
        raise ValueError("choose 1..64 integration substeps")
    fixed_gain = _number(fixed_gain, "fixed_gain")
    brake = Brake(robot, limits, dt=dt)
    count = _ticks(duration, dt, "duration")
    latency = _ticks(delay, dt, "delay")
    if latency >= count:
        raise ValueError("duration must exceed delay")
    x, y = _vector(q, robot.n, "q").copy(), _vector(v, robot.n, "v").copy()
    previous = (
        robot.dynamics(x, y).bias
        if previous_tau is None
        else _vector(previous_tau, robot.n, "previous_tau")
    )
    if latency and np.any(np.abs(previous) > plant.effort):
        raise ValueError("previous_tau exceeds plant URDF effort during delay")

    brake.request()
    qs, vs, energies, torques = [], [], [], []
    modes, bindings = [], []
    fault = _plant_fault(plant, x, y)
    fault_substep = None
    for i in range(count + 1):
        t = i * dt
        terms = plant.dynamics(x, y)
        qs.append(x)
        vs.append(y)
        energies.append(0.5 * float(y @ (terms.mass @ y)))
        # Record the terminal observation before leaving, even for a partial tick.
        if fault or i == count:
            break
        binding = ""
        if i < latency:
            mode, tau = "delay", previous
        elif method == "off":
            mode, tau = "off", np.zeros(robot.n)
        elif method == "fixed":
            model = terms if robot is plant else robot.dynamics(x, y)
            cmd = model.bias - fixed_gain * (model.mass @ y)
            mode, tau = "fixed", np.clip(cmd, -brake.effort, brake.effort)
        else:
            decision = brake.step(x, y, now=t, sampled_at=t, powered=True)
            if decision.mode == Mode.FAULT or decision.tau is None:
                fault = decision.reason
                break
            mode, tau = decision.mode.value, decision.tau
            binding = decision.limiting or ""
        if np.any(np.abs(tau) > plant.effort * (1 + 1e-12)):
            fault = "plant_effort"
            break
        modes.append(mode)
        bindings.append(binding)
        torques.append(tau)
        for step in range(1, substeps + 1):
            x, y = _integrate(plant, x, y, tau, dt / substeps)
            fault = _plant_fault(plant, x, y)
            if fault:
                if step < substeps:
                    fault_substep = step
                break
    time = np.arange(len(qs), dtype=np.float64) * dt
    if fault_substep is not None:
        time[-1] = time[-2] + dt * fault_substep / substeps
    paths = {p.name: np.stack([plant.point(xi, p.link, p.offset) for xi in qs]) for p in probes}
    return Trace(
        method,
        robot.names,
        dt,
        delay,
        time,
        np.stack(qs),
        np.stack(vs),
        np.array(energies),
        np.array(torques).reshape((-1, robot.n)),
        tuple(modes),
        tuple(bindings),
        paths,
        fault,
        brake.tolerance,
        brake.settle_s,
        brake.effort,
        brake.hold_effort,
        brake.absorption_w,
        brake.acceleration,
        substeps,
        fault_substep,
    )
