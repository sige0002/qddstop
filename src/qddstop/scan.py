"""Replay counterfactual stops at named, measured positions and velocities."""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from .scene import Scenario, _metrics
from .sim import Trace


@dataclass(frozen=True)
class Scan:
    """One row per simulated intervention and a representative worst-case replay."""

    rows: list[dict]
    flagged: int
    selected: int
    trace: Trace


def scan(scene: Scenario, path: str | Path, *, stride: int = 1, use_tau: bool = False) -> Scan:
    """Replay one stop from each selected row in a measured state CSV.

    Require time, q.<joint>, v.<joint> in SI units. With use_tau, also read
    tau.<joint> for the effort to sustain throughout the reaction delay. Other
    columns are ignored. No velocities are reconstructed from positions.
    """
    if not isinstance(stride, int) or isinstance(stride, bool) or stride < 1:
        raise ValueError("stride must be a positive integer")
    names = scene.robot.names
    prefixes = ["q", "v", "tau"] if use_tau else ["q", "v"]
    columns = [f"{p}.{j}" for p in prefixes for j in names]
    previous = -math.inf
    terminal = False
    rows = []
    flagged = 0
    best = None
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        fields = reader.fieldnames or []
        if len(fields) != len(set(fields)):
            raise ValueError("duplicate log column names")
        missing = [v for v in ["time", *columns] if v not in fields]
        if missing:
            raise ValueError(f"missing log columns: {', '.join(missing)}")
        for i, row in enumerate(reader):
            if terminal:
                raise ValueError("terminal log record must be last")
            if None in row or None in row.values():
                raise ValueError(f"malformed log row {i}")
            # An exported trace has a last observation with no following
            # interval. There is no applied effort to replay at that sample.
            terminal = (
                use_tau
                and row.get("mode") in ("end", "fault")
                and all(row[f"tau.{n}"] == "" for n in names)
            )
            signals = columns[: -len(names)] if terminal else columns
            try:
                stamp = float(row["time"])
                values = np.array([float(row[k]) for k in signals])
            except ValueError as exc:
                raise ValueError(f"non-numeric log row {i}") from exc
            if not math.isfinite(stamp) or not np.isfinite(values).all() or stamp <= previous:
                raise ValueError(f"log row {i} needs finite signals and strictly increasing time")
            previous = stamp
            if terminal or i % stride:
                continue
            vectors = values.reshape(len(prefixes), len(names))
            candidate = replace(
                scene,
                q=vectors[0],
                v=vectors[1],
                previous_tau=vectors[2] if use_tau else scene.previous_tau,
            )
            trace = candidate.run()
            metrics = _metrics(trace)
            rows.append({"index": i, "time": stamp, **metrics})
            priority = (
                3 if trace.fault else 2 if not metrics["held"] else 1 if metrics["exceeded"] else 0
            )
            flagged += int(priority > 0)
            # For faults retain the earliest example. Otherwise prefer the largest
            # observed motion, falling back to the time to hold if no probe is set.
            score = 0 if priority == 3 else metrics["max_probe_displacement_m"]
            if score is None:
                score = trace.hold_s or 0.0
            key = (priority, score)
            if best is None or key > best[0]:
                best = (key, i, trace)
    if best is None:
        raise ValueError("no measured states in log")
    return Scan(rows, flagged, best[1], best[2])
