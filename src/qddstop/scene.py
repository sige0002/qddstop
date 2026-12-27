"""Portable stop scenarios, including a bundled 14-axis OpenArm V2 example."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

from numpy.typing import ArrayLike

from .brake import Limits
from .model import Payload, Robot, Vector, _number, _vector
from .sim import Probe, Trace, simulate

_DATA = Path(__file__).parent / "data"


@dataclass(frozen=True)
class Scenario:
    title: str
    robot: Robot
    limits: Limits
    q: Vector
    v: Vector
    dt: float
    duration: float
    delay: float
    probes: tuple[Probe, ...]
    previous_tau: ArrayLike | None = None
    fixed_gain: float = 6.0
    substeps: int = 1

    def run(
        self,
        method: str = "brake",
        *,
        delay: float | None = None,
        speed_scale: float = 1.0,
        plant: Robot | None = None,
    ) -> Trace:
        """Run with optionally perturbed speed, dead time or actual plant."""
        return simulate(
            self.robot,
            self.limits,
            self.q,
            self.v * _number(speed_scale, "speed_scale", allow_zero=True),
            dt=self.dt,
            duration=self.duration,
            delay=self.delay if delay is None else delay,
            previous_tau=self.previous_tau,
            probes=self.probes,
            method=method,
            fixed_gain=self.fixed_gain,
            plant=plant,
            substeps=self.substeps,
        )


def _unique(pairs: list[tuple[str, object]]) -> dict:
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def load_scene(path: str | Path | None = None) -> Scenario:
    """Read JSON with paths relative to the scene, or use the bundled example."""
    path = _DATA / "openarm.json" if path is None else Path(path)
    data = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=_unique)
    if not isinstance(data, dict):
        raise ValueError("expected a JSON object")
    title = data.pop("title", path.stem)
    if not isinstance(title, str):
        raise ValueError("title must be a string")
    try:
        robot = Robot.from_urdf(
            path.parent / data.pop("urdf"),
            locked=data.pop("locked", {}),
            armature=data.pop("armature", 0.0),
            viscous=data.pop("viscous", None),
            payloads=[Payload(**p) for p in data.pop("payloads", [])],
            gravity=data.pop("gravity", [0.0, 0.0, -9.81]),
        )
        if list(robot.names) != data.pop("joint_order"):
            raise ValueError(f"joint_order differs from the model: {list(robot.names)}")
        limits = Limits(**data.pop("limits"))
        probes = tuple(Probe(**p) for p in data.pop("probes", []))
        if not all(isinstance(p.name, str) and p.name and isinstance(p.link, str) for p in probes):
            raise ValueError("probe names and links must be strings")
        q = _vector(data.pop("q"), robot.n, "q")
        v = _vector(data.pop("v"), robot.n, "v")
        dt = _number(data.pop("dt"), "dt")
        duration = _number(data.pop("duration"), "duration")
        delay = _number(data.pop("delay", 0.0), "delay", allow_zero=True)
        fixed = _number(data.pop("fixed_gain", 6.0), "fixed_gain")
        previous = data.pop("previous_tau", None)
        substeps = data.pop("substeps", 1)
    except (KeyError, TypeError) as exc:
        raise ValueError(f"invalid scene field: {exc}") from exc
    if data:
        raise ValueError(f"unknown scene fields: {', '.join(data)}")
    return Scenario(
        title, robot, limits, q, v, dt, duration, delay, probes, previous, fixed, substeps
    )


def copy_example(folder: Path) -> Path:
    """Export the URDF and editable JSON. Refuse to overwrite edits."""
    folder.mkdir(parents=True, exist_ok=True)
    for filename in ("openarm.json", "openarm_v2.urdf"):
        dest = folder / filename
        data = (_DATA / filename).read_bytes()
        if dest.exists() and data != dest.read_bytes():
            raise ValueError(f"{dest} already exists with changes, choose another output folder")
        dest.write_bytes(data)
    return folder / "openarm.json"


def _metrics(trace: Trace) -> dict:
    stats = trace.summary()
    peak = max((v["peak_displacement_m"] for v in stats["probes"].values()), default=None)
    result = {
        "fault": trace.fault,
        "end_s": stats["end_s"],
        "substeps": trace.substeps,
        "fault_substep": trace.fault_substep,
        "held": trace.hold_s is not None,
        "hold_s": trace.hold_s,
        "settled_s": trace.settled_s,
        "max_probe_displacement_m": peak,
        "exceeded": ",".join(stats["exceeded"]),
    }
    for key in (
        "peak_absorption_w",
        "peak_active_absorption_w",
        "peak_interval_absorption_w",
        "peak_delay_absorption_w",
        "peak_delay_effort_fraction",
        "peak_delay_interval_accel_fraction",
        "peak_active_effort_fraction",
        "peak_active_interval_accel_fraction",
    ):
        result[key] = stats[key]
    return result


def sweep(scene: Scenario, delays: list[float], speeds: list[float]) -> list[dict]:
    """Replay the brake over a grid. Expose faults alongside successful trials."""
    if not delays or not speeds or len(delays) * len(speeds) > 1024:
        raise ValueError("choose between 1 and 1024 speed/delay trials")
    rows = []
    for speed in speeds:
        for delay in delays:
            trace = scene.run(delay=delay, speed_scale=speed)
            rows.append({"speed_scale": speed, "delay_s": delay, **_metrics(trace)})
    return rows
