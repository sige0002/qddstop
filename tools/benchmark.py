"""Reproduce the comparison and stress the left payload estimate."""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path

from qddstop import Payload, Robot, load_scene

DATA = Path(__file__).resolve().parents[1] / "src" / "qddstop" / "data"


def trial(trace):
    s = trace.summary()
    return {
        "fault": s["fault"],
        "settled_s": s["settled_s"],
        "hold_s": s["hold_s"],
        "peak_left_mm": round(s["probes"]["Left tip"]["peak_displacement_m"] * 1000, 3),
        "peak_w": round(s["peak_active_absorption_w"], 5),
        "peak_effort_fraction": round(s["peak_active_effort_fraction"], 5),
        "peak_interval_accel_fraction": round(s["peak_active_interval_accel_fraction"], 5),
    }


def run():
    scene = load_scene(DATA / "openarm.json")
    fixed = {}
    for gain in range(1, 25):
        row = trial(replace(scene, fixed_gain=gain).run("fixed"))
        fixed[gain] = row
    feasible = [
        gain
        for gain, x in fixed.items()
        if x["fault"] is None
        and x["peak_w"] <= scene.limits.absorption_w
        and x["peak_effort_fraction"] <= 1
        and x["peak_interval_accel_fraction"] <= 1
        and x["settled_s"] is not None
    ]
    source = json.loads((DATA / "openarm.json").read_text(encoding="utf-8"))
    mismatch = {}
    for grams in (150, 300, 400, 450, 500, 600, 900):
        payload = Payload(**{**source["payloads"][0], "mass": grams / 1000})
        plant = Robot.from_urdf(
            DATA / source["urdf"],
            locked=source["locked"],
            armature=source["armature"],
            viscous=source["viscous"],
            payloads=[payload],
        )
        mismatch[grams] = trial(scene.run(plant=plant))
    return {
        "brake": trial(scene.run()),
        "off": trial(scene.run("off")),
        "largest_passing_fixed_gain": max(feasible),
        "fixed_by_gain": fixed,
        "actual_payload_grams": mismatch,
    }


if __name__ == "__main__":
    print(json.dumps(run(), indent=2, allow_nan=False))
