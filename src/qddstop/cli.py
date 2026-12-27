"""Offline command line interface. This module has no hardware transport."""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from dataclasses import replace
from pathlib import Path

from .model import Robot, _number
from .report import write_results
from .scan import scan
from .scene import copy_example, load_scene, sweep


def _inspect(args: argparse.Namespace) -> None:
    locked = {}
    for spec in args.lock:
        name, value = spec.rsplit("=", 1)
        if name in locked:
            raise ValueError(f"duplicate lock for {name}")
        locked[name] = float(value)
    robot = Robot.from_urdf(args.urdf, locked=locked)

    def finite(x):
        return [i if math.isfinite(i) else None for i in x.tolist()]

    print(
        json.dumps(
            {
                "joint_order": robot.names,
                "unit": ["m" if p else "rad" for p in robot.prismatic],
                "lower": finite(robot.lower),
                "upper": finite(robot.upper),
                "urdf_effort": robot.effort.tolist(),
                "urdf_velocity": robot.speed.tolist(),
                "urdf_damping": robot.viscous.tolist(),
                "links": robot.links,
            },
            indent=2,
            allow_nan=False,
        )
    )


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="qddstop",
        description="Replay a controlled stop from URDF. Simulation only. No drives are connected.",
    )
    sub = parser.add_subparsers(dest="task", required=True)
    inspect = sub.add_parser("inspect", help="print joint order and limits as JSON")
    inspect.add_argument("urdf", type=Path)
    inspect.add_argument(
        "--lock",
        action="append",
        default=[],
        metavar="JOINT=POSITION",
        help="lock one coordinate, repeat for each gripper driver",
    )
    batch = sub.add_parser("scan", help="replay one stop per selected row of a measured log")
    batch.add_argument("scene", type=Path)
    batch.add_argument("log", type=Path, help="CSV with time, q.NAME, v.NAME")
    batch.add_argument("--out", type=Path, default=Path("scan"))
    batch.add_argument(
        "--stride", type=int, default=1, help="simulate every Nth row, starting at zero"
    )
    batch.add_argument(
        "--use-tau", action="store_true", help="sustain logged tau.NAME through the delay"
    )
    for name, desc in (
        ("demo", "export the OpenArm demo and replay all three methods"),
        ("run", "simulate a local JSON scene"),
    ):
        cmd = sub.add_parser(name, help=desc)
        if name == "run":
            cmd.add_argument("scene", type=Path)
        cmd.add_argument("--out", type=Path, default=Path("run"), help="results directory")
        cmd.add_argument(
            "--compare",
            action=argparse.BooleanOptionalAction,
            default=name == "demo",
            help="also replay fixed damping and zero torque",
        )
        cmd.add_argument(
            "--sweep",
            action=argparse.BooleanOptionalAction,
            default=name == "demo",
            help="also sweep reaction delay and initial velocity",
        )
        cmd.add_argument("--delay-ms", type=float, help="override reaction delay in milliseconds")
        cmd.add_argument(
            "--speed-scale", type=float, default=1.0, help="multiply initial joint speeds"
        )
    return parser


def _check_outputs(args: argparse.Namespace) -> None:
    """A scan of a previous brake.csv must never replace its own input."""
    outputs = ["brake.csv", "positions.csv", "report.html", "summary.json"]
    sources = [args.scene]
    if args.task == "scan":
        sources.append(args.log)
        outputs.append("scan.csv")
    else:
        if args.compare:
            outputs.extend(["fixed.csv", "off.csv"])
        if args.sweep:
            outputs.append("sweep.csv")
    for filename in outputs:
        dest = args.out / filename
        if dest.exists() and any(source.exists() and source.samefile(dest) for source in sources):
            raise ValueError(f"{dest} would overwrite an input, choose a different --out")


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        if args.task == "inspect":
            _inspect(args)
            return 0
        if args.task in ("run", "scan"):
            _check_outputs(args)
        if args.task == "scan":
            source_scene = load_scene(args.scene)
            result = scan(source_scene, args.log, stride=args.stride, use_tau=args.use_tau)
            view = replace(source_scene, title=f"{source_scene.title} · log row {result.selected}")
            write_results(args.out, view, [result.trace], [])
            with (args.out / "scan.csv").open("w", encoding="utf-8", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=list(result.rows[0]))
                writer.writeheader()
                writer.writerows(result.rows)
            print(
                f"{len(result.rows)} stops | {result.flagged} flagged | replay row {result.selected}"
            )
            print(args.out / "report.html")
            return int(result.flagged > 0)
        source = copy_example(args.out) if args.task == "demo" else args.scene
        s = load_scene(source)
        s = replace(
            s,
            v=s.v * _number(args.speed_scale, "speed_scale", allow_zero=True),
            delay=s.delay if args.delay_ms is None else args.delay_ms / 1000,
        )
        traces = [s.run()]
        if args.compare:
            traces.extend(s.run(m) for m in ("fixed", "off"))
        rows = []
        if args.sweep:
            grid = [0.0, 0.010, 0.020, 0.040, 0.060, 0.080, 0.100, s.delay]
            delays = sorted(
                {
                    round(x / s.dt) * s.dt
                    for x in grid
                    if round(x / s.dt) < round(s.duration / s.dt)
                }
            )
            rows = sweep(s, delays, [0.5, 0.75, 1.0, 1.25, 1.5, 1.75])
        write_results(args.out, s, traces, rows)
        print(f"{s.title} | {s.robot.n} axes | {1 / s.dt:g} Hz | delay {1000 * s.delay:g} ms")
        for trace in traces:
            if trace.fault_substep is not None:
                status = (
                    f"{trace.fault} at {trace.time[-1] * 1e3:.9g} ms "
                    f"(substep {trace.fault_substep}/{trace.substeps})"
                )
            elif trace.fault:
                status = f"{trace.fault} at {trace.time[-1] * 1e3:.1f} ms"
            elif trace.settled_s is None:
                status = "unsettled"
            else:
                status = f"settled {trace.settled_s * 1e3:.1f} ms"
            if trace.hold_s is not None:
                status += f", hold {trace.hold_s * 1e3:.1f} ms"
            stats = trace.summary()
            if stats["exceeded"]:
                status += " | over budget: " + ", ".join(stats["exceeded"])
            detail = "".join(
                f" | {name} {x['peak_displacement_m'] * 1e3:.1f} mm"
                for name, x in stats["probes"].items()
            )
            print(f"{trace.method:<6} | {status}{detail}")
        print(args.out / "report.html")
        ok = traces[0].hold_s is not None and not traces[0].summary()["exceeded"]
        return 0 if ok else 1
    except (ValueError, TypeError, RuntimeError, OSError, ArithmeticError) as exc:
        print(f"qddstop: {exc}", file=sys.stderr)
        return 2
