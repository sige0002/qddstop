"""Self-contained offline diagnostics generated from simulated data."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

from .scene import Scenario
from .sim import Trace


def _frames(scene: Scenario, trace: Trace) -> list[dict]:
    # Limit the browser view. CSV output retains every tick.
    frames = []
    n = len(trace.time)
    changes = {i for i in range(1, len(trace.mode)) if trace.mode[i] != trace.mode[i - 1]}
    rows = sorted(set(np.linspace(0, n - 1, min(n, 360), dtype=int)) | changes)
    power = trace.power
    for row in rows:
        i = int(row)
        positions = scene.robot.joint_origins(trace.q[i])
        if trace.paths:
            positions = np.vstack([positions, *(path[i] for path in trace.paths.values())])
        mode = trace.mode[i] if i < n - 1 else ("fault" if trace.fault else "end")
        frames.append(
            {
                "t": float(trace.time[i]),
                "mode": mode,
                "xyz": positions.round(6).tolist(),
                "power": round(float(power[i]), 5) if i < n - 1 else None,
                "energy": round(float(trace.kinetic_j[i]), 7),
                "speed": round(float(np.max(np.abs(trace.v[i]) / trace.tolerance)), 5),
                "tau": trace.tau[i].round(5).tolist() if i < n - 1 else None,
                "limiting": trace.limiting[i] if i < n - 1 else "",
            }
        )
    return frames


def _write_report(scene: Scenario, traces: list[Trace], rows: list[dict], path: Path) -> None:
    robot = scene.robot
    data = {
        "title": scene.title,
        "names": robot.names,
        "dt": scene.dt,
        "duration": scene.duration,
        "delay": scene.delay,
        "fixed_gain": scene.fixed_gain,
        "budget": scene.limits.absorption_w,
        "parents": [*robot.parents, *(robot.link_parent(p.link) for p in scene.probes)],
        "probes": [p.name for p in scene.probes],
        "traces": [{"stats": tr.summary(), "frames": _frames(scene, tr)} for tr in traces],
        "sweep": rows,
    }
    # No executable text or markup from the scenario. Labels use textContent.
    raw = json.dumps(data, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    template = (Path(__file__).parent / "data" / "report.html").read_text(encoding="utf-8")
    path.write_text(template.replace("/*REPLAY_DATA*/", raw), encoding="utf-8")


def write_results(folder: Path, scene: Scenario, traces: list[Trace], rows: list[dict]) -> None:
    """Write full-resolution CSV, summary JSON and an offline interactive report."""
    folder.mkdir(parents=True, exist_ok=True)
    for trace in traces:
        trace.write_csv(folder / f"{trace.method}.csv")
    active = traces[0]
    with (folder / "positions.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time", *active.names])
        writer.writerows(np.column_stack([active.time, active.q]))
    summary = {
        "title": scene.title,
        "joints": scene.robot.names,
        "dt": scene.dt,
        "delay_s": scene.delay,
        "duration_s": scene.duration,
        "fixed_gain": scene.fixed_gain,
        "methods": {t.method: t.summary() for t in traces},
        "sweep": rows,
    }
    (folder / "summary.json").write_text(
        json.dumps(summary, allow_nan=False, indent=2) + "\n", encoding="utf-8"
    )
    if rows:
        with (folder / "sweep.csv").open("w", encoding="utf-8", newline="") as stream:
            dict_writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            dict_writer.writeheader()
            dict_writer.writerows(rows)
    _write_report(scene, traces, rows, folder / "report.html")
